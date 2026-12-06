/************************************************
 * 为移植后的 SimpleFOC 封装 AS5600 磁编码器接口。
 *
 * PB6/PB7 使用 AS5600/as5600.c 中带恢复重试的硬件 I2C1 驱动，
 * 保持 FOC 角度和速度读取接口一致。
 ************************************************/

#include "MagneticSensor.h"
#include "KalmanFilter.h"
#include "foc_utils.h"
#include "as5600.h"
#include <math.h>

/******************************************************************************/
long cpr;
float full_rotation_offset;
long angle_data, angle_data_prev;
unsigned long velocity_calc_timestamp;
float angle_prev;
/******************************************************************************/
#define AS5600_CPR 4096

/* 参考项目的上报角度参数；每次有效更新加入一次 Q，最快每 1 ms 更新。
 * 增大 R 或减小 Q 会增强平滑，同时增加上报角度滞后。
 */
#define REPORT_ANGLE_KALMAN_Q 0.0005f
#define REPORT_ANGLE_KALMAN_R 0.1f
#define REPORT_ANGLE_PERIOD_MS 1U

volatile float encoder_angle_unfiltered_rad = 0.0f;
volatile float encoder_angle_report_rad = 0.0f;
static KalmanFilter report_angle_filter;
static uint32_t report_angle_tick = 0U;
static uint8_t report_angle_initialized = 0U;

/* α-β 速度观测器，以下增益按约 1 ms 更新选取，先偏向平滑。
 * alpha 修正角度，beta 修正速度；增大 beta 响应更快，但静止抖动也更大。
 * 输入使用原始连续角度，不叠加上报角度卡尔曼或原来的速度低通。
 */
#define VELOCITY_OBSERVER_ALPHA 0.40f
#define VELOCITY_OBSERVER_BETA  0.050f

static float   angle_cont = 0.0f;
/* 相邻有效速度采样点的连续角度差分，不经过观测器或低通。 */
volatile float motor_velocity_raw_rad_s = 0.0f;
static float velocity_raw_angle_prev = 0.0f;
static float   velocity_est = 0.0f;
static float   angle_est = 0.0f;
static uint32_t vel_tick_prev = 0U;
static uint8_t  vel_init = 0U;

/* 传感器方向由 FOC.c 中的 alignSensor() 校准。
   速度乘以该方向系数后，与机械轴（FOC）的正方向一致。 */
extern long sensor_direction;

void MagneticSensor_Init(void)
{
  cpr = AS5600_CPR;

  if (AS5600_Init(&hi2c1) != 0U) return;

  /* Init 已读取有效角度，不再额外读取并掩盖初始化后的通信错误。 */
  angle_data = (long)as5600_raw_angle;
  angle_data_prev = angle_data;
  full_rotation_offset = 0.0f;
  velocity_calc_timestamp = 0;
  angle_prev = 0.0f;

  angle_cont = 0.0f;
  motor_velocity_raw_rad_s = 0.0f;
  velocity_raw_angle_prev = 0.0f;
  velocity_est = 0.0f;
  angle_est = 0.0f;
  vel_init = 0U;
  encoder_angle_unfiltered_rad = 0.0f;
  encoder_angle_report_rad = 0.0f;
  report_angle_tick = 0U;
  report_angle_initialized = 0U;
}

/* 主循环读取编码器并计算 shaft_angle 后调用，不在中断中访问 I2C。
 * 输入已完成跨圈展开、方向及机械零位处理；不回写控制用角度。
 */
void MagneticSensor_UpdateReportAngle(float mechanical_angle)
{
  uint32_t now;

  /* 通信失败不把沿用的旧角度当作新测量，保持滤波状态。 */
  if (as5600_error != 0U) return;

  encoder_angle_unfiltered_rad = mechanical_angle;
  now = HAL_GetTick();
  if (report_angle_initialized == 0U)
  {
    KalmanFilter_Init(&report_angle_filter, REPORT_ANGLE_KALMAN_Q,
                      REPORT_ANGLE_KALMAN_R, mechanical_angle);
    encoder_angle_report_rad = mechanical_angle;
    report_angle_tick = now;
    report_angle_initialized = 1U;
    return;
  }

  if ((now - report_angle_tick) >= REPORT_ANGLE_PERIOD_MS)
  {
    report_angle_tick = now;
    encoder_angle_report_rad = KalmanFilter_Update(&report_angle_filter, mechanical_angle);
  }
}

/*
 * 返回连续的机械角度，单位 rad；通过跟踪传感器的整圈转数，
 * 使角度范围不再局限于 0 到 2*pi。
 */
float getAngle(void)
{
  uint16_t raw;
  long d_angle;

  /* 调用共用驱动更新函数，同时更新 as5600_* 调试变量 */
  if (AS5600_Update() != 0)
  {
    /* I2C 读取失败时沿用上一次角度，避免引入错误角度 */
    raw = (uint16_t)angle_data_prev;
  }
  else
  {
    raw = as5600_raw_angle;
  }

  angle_data = (long)(raw & 0x0FFFU);
  d_angle = angle_data - angle_data_prev;

  /* 检测 0 与 4095 之间的跨圈跳变，并补偿一整圈角度 */
  if (fabsf((float)d_angle) > 0.8f * (float)cpr)
  {
    full_rotation_offset += (d_angle > 0) ? -_2PI : _2PI;
  }

  angle_data_prev = angle_data;

  angle_cont = full_rotation_offset +
               ((float)angle_data * _2PI / (float)cpr);
  return angle_cont;
}

/*
 * 机械轴速度，单位 rad/s，正方向与 FOC 机械轴方向一致。
 * 需要估算速度时，应先更新角度，再按较稳定的周期调用。
 */
float getVelocity(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t dt_ms;
  float dt;
  float angle_predict;
  float error;

  /* 读取失败时不把沿用的旧角度当作新测量，也不推进观测器时间。 */
  if (as5600_error != 0U) return velocity_est * (float)sensor_direction;

  if (vel_init == 0U)
  {
    angle_est = angle_cont;
    velocity_raw_angle_prev = angle_cont;
    motor_velocity_raw_rad_s = 0.0f;
    vel_tick_prev = now;
    vel_init = 1U;
    return 0.0f;
  }

  dt_ms = now - vel_tick_prev;
  if (dt_ms == 0U)
  {
    return velocity_est * (float)sensor_direction;
  }

  dt = (float)dt_ms * 0.001f;
  motor_velocity_raw_rad_s = ((angle_cont - velocity_raw_angle_prev) / dt)
                            * (float)sensor_direction;
  velocity_raw_angle_prev = angle_cont;
  /* 先按恒速预测角度，再用实测角度偏差修正角度与速度。
   * 内部使用编码器方向，输出时统一转换为机械轴正方向。
   */
  angle_predict = angle_est + velocity_est * dt;
  error = angle_cont - angle_predict;
  angle_est = angle_predict + VELOCITY_OBSERVER_ALPHA * error;
  velocity_est += (VELOCITY_OBSERVER_BETA / dt) * error;
  vel_tick_prev = now;

  return velocity_est * (float)sensor_direction;
}
