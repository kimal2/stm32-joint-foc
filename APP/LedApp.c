#include "LedApp.h"
#include "main.h"

static uint32_t group_start_tick;

void LedApp_Init(void)
{
  group_start_tick = HAL_GetTick();
  /* PC13 开漏输出：低电平点亮，高电平熄灭。 */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

void LedApp_UpdateMotorID(uint8_t id)
{
  /* 每次亮 200 ms、灭 200 ms；一组闪 ID 次后额外熄灭 1500 ms。 */
  uint32_t blink_duration = (uint32_t)id * 400U;
  uint32_t group_duration = blink_duration + 1500U;
  uint32_t elapsed = (uint32_t)(HAL_GetTick() - group_start_tick);
  if (elapsed >= group_duration)
  {
    group_start_tick += (elapsed / group_duration) * group_duration;
    elapsed %= group_duration;
  }
  uint8_t on = (elapsed < blink_duration) && ((elapsed % 400U) < 200U);
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
