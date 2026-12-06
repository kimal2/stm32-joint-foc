/**
  ******************************************************************************
  * @file    as5600.c
  * @brief   AS5600 磁旋转编码器驱动（PB6/PB7 软件 I2C）
  ******************************************************************************
  * 读取 12 位原始角度寄存器（0x0C/0x0D，0..4095 对应 0..360 度），
  * 并将结果保存在全局变量中，方便调试器实时观察。
  ******************************************************************************
  */

#include "as5600.h"

#define AS5600_I2C_ADDR       ((uint8_t)(AS5600_ADDR7 << 1))   /* 0x6C */
#define AS5600_CPR            4096U
#define AS5600_TWO_PI         6.28318530718f
#define AS5600_READ_RETRIES   3U
#define SOFT_I2C_SCL          GPIO_PIN_6
#define SOFT_I2C_SDA          GPIO_PIN_7
#define SOFT_I2C_HALF_US      5U    /* 时钟不超过约 100 kHz，中断可延长周期。 */
#define SOFT_I2C_TIMEOUT_US   1000U /* SCL 被拉低时限时等待，避免主循环卡死。 */

/* 全局变量，可在调试器中观察 */
volatile uint16_t as5600_raw_angle = 0;
volatile float    as5600_angle_rad = 0.0f;
volatile float    as5600_angle_deg = 0.0f;
volatile uint8_t  as5600_status = 0;
volatile uint8_t  as5600_error = 1;
volatile AS5600_I2C_Error as5600_i2c_error = AS5600_I2C_NOT_INITIALIZED;
volatile uint32_t as5600_i2c_retry_count = 0U;
volatile uint32_t as5600_i2c_failure_count = 0U;
static AS5600_I2C_Error transaction_error;

static uint32_t cycles_per_us;
static uint8_t bus_initialized;

/* DWT 微秒延时不依赖 SysTick；不清零 CYCCNT，不影响电流环耗时测量。
 * 全程不关闭中断：ADC 电流环可抢占，只会延长 I2C 的高/低电平。
 */
static void SoftI2C_Delay(void)
{
  uint32_t start = DWT->CYCCNT;
  while ((uint32_t)(DWT->CYCCNT - start) < cycles_per_us * SOFT_I2C_HALF_US)
  {
  }
}

static void SoftI2C_SetError(AS5600_I2C_Error error)
{
  if (transaction_error == AS5600_I2C_OK) transaction_error = error;
}

static void SoftI2C_SDA(uint8_t high)
{
  /* 开漏写 1 是释放总线，由外部上拉电阻拉高。 */
  HAL_GPIO_WritePin(GPIOB, SOFT_I2C_SDA, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SoftI2C_SCLLow(void)
{
  HAL_GPIO_WritePin(GPIOB, SOFT_I2C_SCL, GPIO_PIN_RESET);
}

static uint8_t SoftI2C_SCLHigh(void)
{
  uint32_t start = DWT->CYCCNT;
  HAL_GPIO_WritePin(GPIOB, SOFT_I2C_SCL, GPIO_PIN_SET);
  while (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SCL) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - start) >= cycles_per_us * SOFT_I2C_TIMEOUT_US)
    {
      SoftI2C_SetError(AS5600_I2C_SCL_TIMEOUT);
      return 1U;
    }
  }
  return 0U;
}

static uint8_t SoftI2C_Stop(void)
{
  SoftI2C_SCLLow();
  SoftI2C_SDA(0U);
  SoftI2C_Delay();
  if (SoftI2C_SCLHigh() != 0U)
  {
    SoftI2C_SDA(1U);
    return 1U;
  }
  SoftI2C_Delay();
  SoftI2C_SDA(1U);
  SoftI2C_Delay();
  if (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SDA) == GPIO_PIN_RESET)
  {
    SoftI2C_SetError(AS5600_I2C_BUS_BUSY);
    return 1U;
  }
  return 0U;
}

static uint8_t SoftI2C_Start(void)
{
  SoftI2C_SDA(1U);
  SoftI2C_Delay();
  if (SoftI2C_SCLHigh() != 0U) return 1U;
  SoftI2C_Delay();
  if (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SDA) == GPIO_PIN_RESET)
  {
    SoftI2C_SetError(AS5600_I2C_BUS_BUSY);
    return 1U;
  }
  SoftI2C_SDA(0U);
  SoftI2C_Delay();
  SoftI2C_SCLLow();
  return 0U;
}

static uint8_t SoftI2C_WriteByte(uint8_t value)
{
  for (uint8_t bit = 0U; bit < 8U; ++bit)
  {
    SoftI2C_SDA((value & 0x80U) != 0U);
    SoftI2C_Delay();
    if (SoftI2C_SCLHigh() != 0U) return 1U;
    SoftI2C_Delay();
    SoftI2C_SCLLow();
    value <<= 1;
  }

  SoftI2C_SDA(1U);
  SoftI2C_Delay();
  if (SoftI2C_SCLHigh() != 0U) return 1U;
  SoftI2C_Delay();
  uint8_t nack = (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SDA) == GPIO_PIN_SET);
  SoftI2C_SCLLow();
  if (nack != 0U) SoftI2C_SetError(AS5600_I2C_NACK);
  return nack;
}

static uint8_t SoftI2C_ReadByte(uint8_t *value, uint8_t nack)
{
  uint8_t data = 0U;
  SoftI2C_SDA(1U);
  for (uint8_t bit = 0U; bit < 8U; ++bit)
  {
    SoftI2C_Delay();
    if (SoftI2C_SCLHigh() != 0U) return 1U;
    SoftI2C_Delay();
    data = (uint8_t)((data << 1) |
        (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SDA) == GPIO_PIN_SET));
    SoftI2C_SCLLow();
  }

  /* 除最后一个字节外发送 ACK，最后一个字节发送 NACK。 */
  SoftI2C_SDA(nack);
  SoftI2C_Delay();
  if (SoftI2C_SCLHigh() != 0U) return 1U;
  SoftI2C_Delay();
  SoftI2C_SCLLow();
  SoftI2C_SDA(1U);
  *value = data;
  return 0U;
}

/* 上电时最多补发 9 个时钟，让未完成发送的从机释放 SDA，再生成 STOP。 */
static uint8_t SoftI2C_Recover(void)
{
  SoftI2C_SDA(1U);
  for (uint8_t pulse = 0U; pulse < 9U; ++pulse)
  {
    if (SoftI2C_SCLHigh() != 0U) return 1U;
    SoftI2C_Delay();
    if (HAL_GPIO_ReadPin(GPIOB, SOFT_I2C_SDA) == GPIO_PIN_SET) break;
    SoftI2C_SCLLow();
    SoftI2C_Delay();
  }
  return SoftI2C_Stop();
}

/* 仅供主循环使用，事务不可重入。失败后仍尝试 STOP，保留首个错误。 */
static uint8_t AS5600_ReadTransaction(uint8_t reg, uint8_t *data, uint8_t size)
{
  if (bus_initialized == 0U)
  {
    as5600_i2c_error = AS5600_I2C_NOT_INITIALIZED;
    return 1U;
  }
  transaction_error = AS5600_I2C_OK;
  if ((SoftI2C_Start() != 0U) ||
      (SoftI2C_WriteByte(AS5600_I2C_ADDR) != 0U) ||
      (SoftI2C_WriteByte(reg) != 0U) ||
      (SoftI2C_Start() != 0U) ||
      (SoftI2C_WriteByte(AS5600_I2C_ADDR | 1U) != 0U)) goto failed;

  for (uint8_t i = 0U; i < size; ++i)
  {
    if (SoftI2C_ReadByte(&data[i], i == (size - 1U)) != 0U) goto failed;
  }
  return SoftI2C_Stop();

failed:
  (void)SoftI2C_Stop();
  return 1U;
}

/* Retry in the main loop only; retain the last failure for debugging. */
static uint8_t AS5600_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t size)
{
  if (bus_initialized == 0U)
  {
    as5600_i2c_error = AS5600_I2C_NOT_INITIALIZED;
    return 1U;
  }
  for (uint8_t attempt = 0U; attempt < AS5600_READ_RETRIES; ++attempt)
  {
    if (attempt != 0U) as5600_i2c_retry_count++;
    if (AS5600_ReadTransaction(reg, data, size) == 0U) return 0U;
    as5600_i2c_error = transaction_error;
    as5600_i2c_failure_count++;
    if ((attempt + 1U) >= AS5600_READ_RETRIES) break;
    transaction_error = AS5600_I2C_OK;
    if (SoftI2C_Recover() != 0U)
    {
      as5600_i2c_error = transaction_error;
      break;
    }
  }
  return 1U;
}

/* 读取一对大端寄存器组成的 16 位数据，失败时返回 0xFFFF。 */
static uint16_t AS5600_ReadTwoBytes(uint8_t reg)
{
  uint8_t buf[2];
  if (AS5600_ReadRegisters(reg, buf, sizeof(buf)) != 0U)
  {
    return 0xFFFFU;
  }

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
  uint8_t status = 0;

  if (AS5600_ReadRegisters(AS5600_REG_STATUS, &status, 1U) != 0U)
  {
    return 0xFFU;
  }

  return status;
}

uint8_t AS5600_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  as5600_error = 1;
  bus_initialized = 0U;

  /* 禁用硬件 I2C1，PB6/PB7 改为普通开漏输出，使用板上外部上拉。 */
  __HAL_RCC_I2C1_FORCE_RESET();
  __HAL_RCC_I2C1_RELEASE_RESET();
  __HAL_RCC_I2C1_CLK_DISABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, SOFT_I2C_SCL | SOFT_I2C_SDA, GPIO_PIN_SET);
  gpio.Pin = SOFT_I2C_SCL | SOFT_I2C_SDA;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
  cycles_per_us = SystemCoreClock / 1000000U;

  as5600_i2c_retry_count = 0U;
  as5600_i2c_failure_count = 0U;
  as5600_i2c_error = AS5600_I2C_OK;
  transaction_error = AS5600_I2C_OK;
  if (SoftI2C_Recover() != 0U)
  {
    as5600_i2c_error = transaction_error;
    return 1U;
  }
  bus_initialized = 1U;
  as5600_status = AS5600_ReadStatus();
  if (as5600_status == 0xFFU) return 1U;
  return AS5600_Update();
}

uint8_t AS5600_Update(void)
{
  uint16_t raw = AS5600_ReadRawAngle();

  if (raw == 0xFFFFU)
  {
    as5600_error = 1;
    return 1;
  }

  as5600_raw_angle = raw;
  as5600_angle_rad = ((float)raw * AS5600_TWO_PI) / (float)AS5600_CPR;
  as5600_angle_deg = ((float)raw * 360.0f) / (float)AS5600_CPR;
  as5600_error = 0;

  return 0;
}
