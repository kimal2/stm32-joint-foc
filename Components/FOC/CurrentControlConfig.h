#ifndef CURRENT_CONTROL_CONFIG_H
#define CURRENT_CONTROL_CONFIG_H

/* IQmath 电流环参数，常量在编译时转换为 Q20。 */
/* 2804 商家工程图的相参数，用于生成电流 PI 初始增益，需实机验证。 */
#define MOTOR_R_OHM         2.55f
#define MOTOR_L_H           0.00086f
#define CURRENT_BW_HZ       200.0f
#define CURRENT_ADC_DECIMATION 2U       /* 20 kHz ADC 采样二分频，电流环约 10 kHz */
#define CURRENT_TS          0.0001f     /* 电流环周期 100 微秒，用于 PI 和低通滤波 */
#define CURRENT_ULIMIT      9.0f        /* 24 V 母线下的电压矢量幅值上限，单位 V */
#define CURRENT_LIMIT       1.5f        /* 2804 初次调试的 q 轴目标电流上限，单位 A */
#define CURRENT_LPF_TF      0.0001592f
/* TIM2：72 MHz、ARR=1799。最大相 CCR 为 1296，ADC 在 1728 触发。
 * 最晚开关沿到触发留 6 us，供驱动和采样放大器稳定。
 * 两通道 ADC 完整转换约 3.33 us；触发到下一开关沿约 7.97 us。
 * 三相 PWM 优先共同平移，跨度超限时整体缩小，为低侧采样保留窗口。
 */
#define CURRENT_PWM_MAX_CCR       1296U
#define CURRENT_ADC_TRIGGER_CCR   1728U
#define CURRENT_LPF_K       (CURRENT_TS / (CURRENT_LPF_TF + CURRENT_TS))
#define CURRENT_KP          (MOTOR_L_H * 6.2831853f * CURRENT_BW_HZ)
#define CURRENT_KI          (MOTOR_R_OHM * 6.2831853f * CURRENT_BW_HZ)

#endif
