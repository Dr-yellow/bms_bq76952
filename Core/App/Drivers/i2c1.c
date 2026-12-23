#include "i2c1.h"
#include "usart.h"

#include "Com_debug.h"
#include "delay.h"
#include "math.h"
#include "string.h"
#include <stdio.h>

/**
 * @file   I2C1_Configuration
 * @brief  I2C1???????
 * @param  ??
 * @retval ??
 */

void I2C1_Configuration(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* PB8->I2C1_SCL?PB9->I2C1_SDA????? I2C ?????? */
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = I2C1_SCL_PIN | I2C1_SDA_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  SCL1_H;
  SDA1_H;
}

/**
 * @file   I2C_delay
 * @brief  Э?Э?ЭЭ
 * @param  ЭЭ
 * @retval ЭЭ
 */
static void I2C_delay(void) {
  uint16_t i = 1500;
  while (i) {
    i--;
  }
}

/**
 * @file   I2C_Start
 * @brief  ЭЭ?Э?Э
 * @param  ЭЭ
 * @retval ЭЭ
 */

static FunctionalState I2C1_Start(void) {
  SDA1_H;
  SCL1_H;
  I2C_delay();

  // ????????
  if (!SDA1_read || !SCL1_read)
    return DISABLE;

  // START?SCL ????? SDA ??
  SDA1_L;
  I2C_delay();

  if (SDA1_read)
    return DISABLE;

  SCL1_L;
  I2C_delay();

  return ENABLE;
}

/**
 * @file   I2C_Stop
 * @brief  ??Э?Э
 * @param  ЭЭ
 * @retval ЭЭ
 */
static void I2C1_Stop(void) {
  SCL1_L;
  I2C_delay();
  SDA1_L;
  I2C_delay();
  SCL1_H;
  I2C_delay();
  SDA1_H;
  I2C_delay();
}

/**
 * @file   I2C_Ack
 * @brief  ?ЭЭЭ?Э
 * @param  ЭЭ
 * @retval ЭЭ
 */
static void I2C1_Ack(void) {
  SCL1_L;
  I2C_delay();
  SDA1_L;
  I2C_delay();
  SCL1_H;
  I2C_delay();
  SCL1_L;
  I2C_delay();
}

/**
 * @file   I2C_NoAck
 * @brief  ЭЭ?ЭЭЭ?Э
 * @param  ЭЭ
 * @retval ЭЭ
 */
static void I2C1_NoAck(void) {
  SCL1_L;
  I2C_delay();
  SDA1_H;
  I2C_delay();
  SCL1_H;
  I2C_delay();
  SCL1_L;
  I2C_delay();
}

static FunctionalState I2C1_WaitAck(void) {
  uint16_t timeout = 1000;

  // ?? SCL ?????
  SCL1_L;
  I2C_delay();

  // ?? SDA
  SDA1_H;
  I2C_delay();

  // ?? SCL
  SCL1_H;
  I2C_delay();

  // ?? SCL ??????
  if (!SCL1_read) {
    debug_printf("SCL stuck LOW!\r\n");
    return DISABLE;
  }

  // ?? ACK
  while (SDA1_read) {
    if (--timeout == 0) {
      debug_printf("ACK TIMEOUT! SDA=%d SCL=%d\r\n", SDA1_read, SCL1_read);

      SCL1_L;
      return DISABLE;
    }

    I2C_delay();
  }

  SCL1_L;
  I2C_delay();

  return ENABLE;
}
static uint8_t I2C1_LogAck(const char *stage) {
  FunctionalState ack = I2C1_WaitAck();

  debug_printf("[I2C] %s ACK = %d (%s)\r\n", stage, ack,
               ack == ENABLE ? "SUCCESS" : "FAILED");

  return ack;
}

static void I2C1_SendByteRaw(uint8_t SendByte) {
  uint8_t i;
  uint8_t data = SendByte;

  for (i = 0; i < 8; i++) {
    SCL1_L;
    I2C_delay();

    if (data & 0x80)
      SDA1_H;
    else
      SDA1_L;

    data <<= 1;

    I2C_delay();

    SCL1_H;
    I2C_delay();
  }

  SCL1_L;
}

static void I2C1_SendByte(uint8_t SendByte) {
  debug_printf("TX = 0x%02X\r\n", SendByte);
  I2C1_SendByteRaw(SendByte);
}

/**
 * @file   I2C_ReceiveByte
 * @brief  ЭЭЭ??Э?ЭЭЭЭ?
 * @param  ЭЭ
 * @retval I2CЭЭЭ?ЭЭ?ЭЭЭЭЭ
 */
static uint8_t I2C1_ReceiveByte(void) {
  uint8_t i = 8;
  uint8_t ReceiveByte = 0;

  SDA1_H;
  while (i--) {
    ReceiveByte <<= 1;
    SCL1_L;
    I2C_delay();
    SCL1_H;
    I2C_delay();
    if (SDA1_read) {
      ReceiveByte |= 0x01;
    }
  }
  SCL1_L;
  return ReceiveByte;
}

u32 IIC1_read_len_byte(u16 ReadAddr, u8 Len) {
  u8 t;
  u32 temp = 0;
  for (t = 0; t < Len; t++) {
    temp <<= 8;
    temp += IIC1_read_one_byte(ReadAddr + Len - t - 1);
  }
  return temp;
}

void IIC1_write_one_byte(u16 WriteAddr, u8 DataToWrite) {

  I2C1_Start();
  //	I2C1_SendByte(0X10); //ЭЭЭЭ?ЭЭЭЭ
  //	I2C1_WaitAck();
  //    I2C1_SendByte(WriteAddr>>8);//ЭЭЭ??Э?
  I2C1_SendByte(0X10 + ((WriteAddr / 256) << 1)); // ЭЭЭЭЭЭЭЭЭЭ?0XA0,?ЭЭЭЭ
  I2C1_WaitAck();
  //  	printf("c=%d\r\n",I2C1_WaitAck());

  I2C1_SendByte(WriteAddr % 256); // ЭЭЭ??Э?

  I2C1_WaitAck();
  //  	printf("c1=%d\r\n",I2C1_WaitAck());

  I2C1_SendByte(DataToWrite); // ЭЭЭЭЭ?Э

  I2C1_WaitAck();
  //  	printf("c2=%d\r\n",I2C1_WaitAck());

  I2C1_Stop(); // ЭЭЭЭ?ЭЭ??ЭЭЭЭ
  Delay_ms(10);
}

u8 IIC1_write_n_bytes(u16 WriteAddr, u8 *pData, u8 Len) {
  u8 t;

  I2C1_Start();

  // 1. 发送从机写地址：BQ76952 7 位地址 0x08，左移后写地址为 0x10
  I2C1_SendByte(0x10);

  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    debug_printf("Device Address NACK!\r\n");
    return 1;
  }

  // 2. ???????
  I2C1_SendByte(WriteAddr & 0xFF);

  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    debug_printf("Register Address NACK!\r\n");
    return 2;
  }

  // 3. ????
  for (t = 0; t < Len; t++) {
    I2C1_SendByte(pData[t]);

    if (!I2C1_WaitAck()) {
      I2C1_Stop();
      debug_printf("Data NACK! index=%d\r\n", t);
      return 3;
    }
  }

  I2C1_Stop();

  Delay_us(50);

  return 0;
}
u8 IIC1_write_n_bytes22(u16 WriteAddr, u8 *pData, u8 Len) {
  u8 t;
  I2C1_Start();
  I2C1_SendByte(0x10);
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return 1;
  }
  I2C1_SendByte(WriteAddr & 0xFF);
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return 2;
  }
  for (t = 0; t < Len; t++) {
    I2C1_SendByte(pData[t]);
    if (!I2C1_WaitAck()) {
      I2C1_Stop();
      return 3;
    }
  }
  I2C1_Stop();
  Delay_us(50);
  return 0;
}

/*
 * Read consecutive BQ76952 command/register bytes.
 * Return 0 on success; non-zero values identify the failed bus phase.
 */
u8 IIC1_read_n_bytes(u16 ReadAddr, u8 *pData, u8 Len) {
  u8 i;

  if ((pData == NULL) || (Len == 0U)) {
    return 1U;
  }

  if (!I2C1_Start()) {
    I2C1_Stop();
    return 2U;
  }

  /* BQ76952 7-bit address 0x08: write byte 0x10. */
  I2C1_SendByte(0x10U);
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return 3U;
  }

  I2C1_SendByte((u8)(ReadAddr & 0xFFU));
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return 4U;
  }

  /* Repeated START followed by read address 0x11. */
  if (!I2C1_Start()) {
    I2C1_Stop();
    return 5U;
  }

  I2C1_SendByte(0x11U);
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return 6U;
  }

  for (i = 0U; i < Len; i++) {
    pData[i] = I2C1_ReceiveByte();
    if (i < (u8)(Len - 1U)) {
      I2C1_Ack();
    } else {
      I2C1_NoAck();
    }
  }

  I2C1_Stop();
  return 0U;
}

/* Legacy API; use IIC1_read_n_bytes() when status is required. */
u8 IIC1_read_one_byte(u16 ReadAddr) {
  u8 value = 0U;
  (void)IIC1_read_n_bytes(ReadAddr, &value, 1U);
  return value;
}

/**
 * @file   I2C_WriteByte
 * @brief  ??Э?ЭЭЭЭЭ
 * @param
 *          - SendByte: ЭЭ?ЭЭЭЭЭЭ
 *          - WriteAddress: ЭЭ?ЭЭЭ?
 *          - DeviceAddress: ЭЭЭЭЭЭЭЭ(24c16ЭЭSD2403)
 * @retval ЭЭЭЭ?:=1Э?Э?ЭЭ,=0?ЭЭ
 */
FunctionalState I2C1_WriteByte(uint8_t SendByte, uint16_t WriteAddress,
                               uint8_t DeviceAddress) {
  if (!I2C1_Start())
    return DISABLE;
  I2C1_SendByte((((WriteAddress & 0x0700) >> 7) | DeviceAddress) &
                0xFFFE); /*ЭЭЭ°ЭЭЭ?ЭЭ?+ЭЭЭЭЭЭ? */
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return DISABLE;
  }
  I2C1_SendByte((uint8_t)(WriteAddress & 0x00FF)); /* ЭЭЭїЭЭЭ?ЭЭ? */
  I2C1_WaitAck();
  I2C1_SendByte(SendByte);
  I2C1_WaitAck();
  I2C1_Stop();
  return ENABLE;
}

/**
 * @file   I2C_ReadByte
 * @brief  ЭЭ??ЭЭЭЭЭЭ
 * @param
 *					- pBuffer: ЭЭ?ЭЭЭЭЭЭЭ
 *     	  - length: ЭЭЭЭЭЭЭЭЭЭ
 *         - ReadAddress: ЭЭЭЭЭЭЭЭ?
 *         - DeviceAddress: ЭЭЭЭЭЭЭЭ(24c16ЭЭSD2403)
 * @retval ЭЭЭЭ?:=1Э?ЭЭЭЭЭ,=0?ЭЭ
 */
FunctionalState I2C1_ReadByte(uint8_t *pBuffer, uint16_t length,
                              uint16_t ReadAddress, uint8_t DeviceAddress) {
  if ((pBuffer == NULL) || (length == 0U)) {
    return DISABLE;
  }

  if (!I2C1_Start()) {
    I2C1_Stop();
    return DISABLE;
  }

  I2C1_SendByte((uint8_t)((((ReadAddress & 0x0700U) >> 7) |
                           DeviceAddress) & 0xFEU));
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return DISABLE;
  }

  I2C1_SendByte((uint8_t)(ReadAddress & 0x00FFU));
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return DISABLE;
  }

  if (!I2C1_Start()) {
    I2C1_Stop();
    return DISABLE;
  }

  I2C1_SendByte((uint8_t)(((ReadAddress & 0x0700U) >> 7) |
                          DeviceAddress | 0x01U));
  if (!I2C1_WaitAck()) {
    I2C1_Stop();
    return DISABLE;
  }

  while (length > 0U) {
    *pBuffer++ = I2C1_ReceiveByte();
    if (length == 1U) {
      I2C1_NoAck();
    } else {
      I2C1_Ack();
    }
    length--;
  }

  I2C1_Stop();
  return ENABLE;
}

static uint8_t I2C1_ProbeAddr(uint8_t addr8) {
  uint8_t ack;

  if (!I2C1_Start()) {
    I2C1_Stop();
    return 0;
  }

  I2C1_SendByteRaw(addr8);

  SCL1_L;
  I2C_delay();
  SDA1_H;
  I2C_delay();
  SCL1_H;
  I2C_delay();

  ack = (SDA1_read == GPIO_PIN_RESET) ? 1 : 0;

  SCL1_L;
  I2C_delay();
  I2C1_Stop();

  return ack;
}

void I2C1_ScanBus(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  uint8_t addr;
  uint8_t found = 0;

  /* 用内部下拉检测外部上拉：有外部上拉时引脚仍为高电平 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  I2C_delay();
  debug_printf("I2C pullup check (pulldown): SCL=%d SDA=%d\r\n", SCL1_read,
               SDA1_read);

  /* 恢复开漏输出 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  I2C_delay();
  debug_printf("I2C idle (open-drain): SCL=%d SDA=%d\r\n", SCL1_read,
               SDA1_read);

  for (addr = 0x08; addr <= 0x77; addr++) {
    if (I2C1_ProbeAddr((uint8_t)(addr << 1))) {
      debug_printf("I2C device found: 7bit=0x%02X write=0x%02X\r\n", addr,
                   (uint8_t)(addr << 1));
      found++;
    }
  }

  debug_printf("I2C scan done, found=%d\r\n", found);
}
/*********************************************************************************************************
      END FILE
*********************************************************************************************************/
