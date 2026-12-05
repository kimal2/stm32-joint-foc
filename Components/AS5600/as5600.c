/**
 * @file as5600.c
 * @brief AS5600 硬件 I2C1 驱动，读取失败后恢复总线并有限重试。
 */
#include "as5600.h"

#define AS5600_I2C_ADDR       ((uint16_t)(AS5600_ADDR7 << 1))
#define AS5600_CPR            4096U
#define AS5600_TWO_PI         6.28318530718f
#define AS5600_I2C_TIMEOUT    5U
#define AS5600_READ_ATTEMPTS  3U  /* 首次读取 + 最多两次恢复重试。 */
#define AS5600_SCL            GPIO_PIN_6
#define AS5600_SDA            GPIO_PIN_7
#define BUS_HALF_US          5U
#define BUS_TIMEOUT_US       1000U

volatile uint16_t as5600_raw_angle = 0;
volatile float as5600_angle_rad = 0.0f;
volatile float as5600_angle_deg = 0.0f;
volatile uint8_t as5600_status = 0;
volatile uint8_t as5600_error = 1;
/* 保留最近一次失败的 HAL 错误码，恢复成功后也不清除，便于定位偶发故障。 */
volatile uint32_t as5600_i2c_error = HAL_I2C_ERROR_NONE;
volatile uint32_t as5600_i2c_retry_count = 0U;
volatile uint32_t as5600_i2c_failure_count = 0U;

static I2C_HandleTypeDef *s_hi2c;
static uint32_t cycles_per_us;

/* 恢复过程不关闭中断，也不清零 CYCCNT，电流环可正常抢占。 */
static void BusDelay(void)
{
  uint32_t start = DWT->CYCCNT;
  while ((uint32_t)(DWT->CYCCNT - start) < cycles_per_us * BUS_HALF_US)
  {
  }
}

static uint8_t BusReleaseSCL(void)
{
  uint32_t start = DWT->CYCCNT;
  HAL_GPIO_WritePin(GPIOB, AS5600_SCL, GPIO_PIN_SET);
  while (HAL_GPIO_ReadPin(GPIOB, AS5600_SCL) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - start) >= cycles_per_us * BUS_TIMEOUT_US)
      return 1U;
  }
  return 0U;
}

/* 仅在读取报错后执行：禁用 I2C1，最多补发 9 个时钟和 STOP，
 * 再复位外设并恢复复用开漏配置。正常数据传输始终由硬件 I2C1 完成。
 */
static HAL_StatusTypeDef AS5600_RecoverBus(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t bus_error = 0U;
  if (HAL_I2C_DeInit(s_hi2c) != HAL_OK) return HAL_ERROR;

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, AS5600_SCL | AS5600_SDA, GPIO_PIN_SET);
  gpio.Pin = AS5600_SCL | AS5600_SDA;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
  BusDelay();

  for (uint8_t pulse = 0U; pulse < 9U; ++pulse)
  {
    if (BusReleaseSCL() != 0U)
    {
      bus_error = 1U;
      break;
    }
    BusDelay();
    if (HAL_GPIO_ReadPin(GPIOB, AS5600_SDA) == GPIO_PIN_SET) break;
    HAL_GPIO_WritePin(GPIOB, AS5600_SCL, GPIO_PIN_RESET);
    BusDelay();
  }

  if (bus_error == 0U)
  {
    HAL_GPIO_WritePin(GPIOB, AS5600_SCL, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, AS5600_SDA, GPIO_PIN_RESET);
    BusDelay();
    bus_error = BusReleaseSCL();
    BusDelay();
  }
  HAL_GPIO_WritePin(GPIOB, AS5600_SDA, GPIO_PIN_SET);
  BusDelay();
  if (HAL_GPIO_ReadPin(GPIOB, AS5600_SDA) == GPIO_PIN_RESET) bus_error = 1U;

  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();
  /* DeInit 将 State 设为 RESET，Init 会重新执行 MspInit，恢复 PB6/PB7。 */
  HAL_StatusTypeDef status = HAL_I2C_Init(s_hi2c);
  if (status != HAL_OK) return status;
  return (bus_error == 0U) ? HAL_OK : HAL_TIMEOUT;
}

/* 仅供主循环使用，不可重入；不在 ISR 内调用阻塞 HAL 或执行恢复。
 * 短暂错误恢复成功不置 as5600_error，耗尽重试后由调用方报告失败。
 */
static HAL_StatusTypeDef AS5600_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t size)
{
  if (s_hi2c == NULL) return HAL_ERROR;

  HAL_StatusTypeDef status = HAL_ERROR;
  for (uint8_t attempt = 0U; attempt < AS5600_READ_ATTEMPTS; ++attempt)
  {
    status = HAL_I2C_Mem_Read(s_hi2c, AS5600_I2C_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, data, size, AS5600_I2C_TIMEOUT);
    if (status == HAL_OK) return HAL_OK;

    as5600_i2c_error = HAL_I2C_GetError(s_hi2c);
    as5600_i2c_failure_count++;
    if ((attempt + 1U) >= AS5600_READ_ATTEMPTS) break;
    if (AS5600_RecoverBus() != HAL_OK) break;
    as5600_i2c_retry_count++;
  }
  return status;
}

/* 读取一对大端寄存器组成的 16 位数据，失败时返回 0xFFFF。 */
static uint16_t AS5600_ReadTwoBytes(uint8_t reg)
{
  uint8_t buf[2];
  if (AS5600_ReadRegisters(reg, buf, sizeof(buf)) != HAL_OK) return 0xFFFFU;
  return (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
}

uint16_t AS5600_ReadRawAngle(void)
{
  uint16_t value = AS5600_ReadTwoBytes(AS5600_REG_RAW_ANGLE_H);
  return (value == 0xFFFFU) ? 0xFFFFU : (value & 0x0FFFU);
}

uint16_t AS5600_ReadAngle(void)
{
  uint16_t value = AS5600_ReadTwoBytes(AS5600_REG_ANGLE_H);
  return (value == 0xFFFFU) ? 0xFFFFU : (value & 0x0FFFU);
}

uint8_t AS5600_ReadStatus(void)
{
  uint8_t status;
  if (AS5600_ReadRegisters(AS5600_REG_STATUS, &status, 1U) != HAL_OK) return 0xFFU;
  return status;
}

uint8_t AS5600_Init(I2C_HandleTypeDef *hi2c)
{
  as5600_error = 1U;
  s_hi2c = NULL;
  /* 总线恢复使用 PB6/PB7，限定为本板的 I2C1。 */
  if ((hi2c == NULL) || (hi2c->Instance != I2C1)) return 1U;
  s_hi2c = hi2c;
  as5600_i2c_error = HAL_I2C_ERROR_NONE;
  as5600_i2c_retry_count = 0U;
  as5600_i2c_failure_count = 0U;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
  cycles_per_us = SystemCoreClock / 1000000U;

  as5600_status = AS5600_ReadStatus();
  if (as5600_status == 0xFFU) return 1U;
  return AS5600_Update();
}

uint8_t AS5600_Update(void)
{
  uint16_t raw = AS5600_ReadRawAngle();
  if (raw == 0xFFFFU)
  {
    as5600_error = 1U;
    return 1U;
  }

  as5600_raw_angle = raw;
  as5600_angle_rad = ((float)raw * AS5600_TWO_PI) / (float)AS5600_CPR;
  as5600_angle_deg = ((float)raw * 360.0f) / (float)AS5600_CPR;
  as5600_error = 0U;
  return 0U;
}
