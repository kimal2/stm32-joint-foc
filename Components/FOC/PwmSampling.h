#ifndef PWM_SAMPLING_H
#define PWM_SAMPLING_H

#include "CurrentControlConfig.h"
#include "tim.h"

/* 为低侧采样保留窗口。优先只减去共同偏置，不改变相间电压。
 * 若三相跨度超出可用范围，则等比例缩小；禁止逐相硬截断。
 * 电流环和初始化对齐共用此入口，CCR 预装载在更新事件统一生效。
 */
static inline void PwmSampling_Write(uint32_t a, uint32_t b, uint32_t c)
{
  uint32_t min = (a < b) ? a : b;
  uint32_t max = (a > b) ? a : b;
  if (c < min) min = c;
  if (c > max) max = c;

  if (max > CURRENT_PWM_MAX_CCR)
  {
    uint32_t span = max - min;
    if (span > CURRENT_PWM_MAX_CCR)
    {
      a = (a - min) * CURRENT_PWM_MAX_CCR / span;
      b = (b - min) * CURRENT_PWM_MAX_CCR / span;
      c = (c - min) * CURRENT_PWM_MAX_CCR / span;
    }
    else
    {
      uint32_t shift = max - CURRENT_PWM_MAX_CCR;
      a -= shift;
      b -= shift;
      c -= shift;
    }
  }

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, a);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, b);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, c);
}

#endif
