#ifndef LED_APP_H
#define LED_APP_H

#include <stdint.h>

void LedApp_Init(void);
/* 主循环调用：按实际 ID 分组闪烁，不阻塞等待。 */
void LedApp_UpdateMotorID(uint8_t id);

#endif
