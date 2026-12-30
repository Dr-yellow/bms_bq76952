#include "bq76952_i2c.h"

/* Software I2C: PB8=SCL, PB9=SDA. Both pins are open-drain. */
#define BQ_I2C_GPIO_PORT GPIOB
#define BQ_I2C_SCL_PIN GPIO_PIN_8
#define BQ_I2C_SDA_PIN GPIO_PIN_9

#define BQ_I2C_DELAY_US 5
#define BQ_I2C_SCL_TIMEOUT_US 5000U

#define SCL_LOW()                                                              \
  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN, GPIO_PIN_RESET)
#define SCL_RELEASE()                                                          \
  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN, GPIO_PIN_SET)
#define SDA_LOW()                                                              \
  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN, GPIO_PIN_RESET)
#define SDA_RELEASE()                                                          \
  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN, GPIO_PIN_SET)
#define SCL_READ() HAL_GPIO_ReadPin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN)
#define SDA_READ() HAL_GPIO_ReadPin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN)

static BQ_I2C_Status_t BQ_I2C_WaitSCLHigh(void) {
  uint32_t elapsed = 0U;

  while (SCL_READ() == GPIO_PIN_RESET) {
    if (elapsed >= BQ_I2C_SCL_TIMEOUT_US) {
      return BQ_I2C_ERR_TIMEOUT;
    }
    Delay_us(1);
    elapsed++;
  }
  return BQ_I2C_OK;
}

void BQ_I2C_Init(void) {
  /* GPIO mode is configured in CubeMX: output open-drain, external pull-ups. */
  SCL_RELEASE();
  SDA_RELEASE();

  Delay_us(100);
}

void BQ_I2C_RecoverBus(void) {
  uint8_t i;

  SCL_RELEASE();
  SDA_RELEASE();
  Delay_us(BQ_I2C_DELAY_US);

  /* SDA 被拉低说明从机卡在发送中途, 最多打 9 个 SCL 脉冲让它发完并释放 SDA。 */
  for (i = 0U; i < 9U; i++) {
    if (SDA_READ() != GPIO_PIN_RESET) {
      break;
    }
    SCL_LOW();
    Delay_us(BQ_I2C_DELAY_US);
    SCL_RELEASE();
    (void)BQ_I2C_WaitSCLHigh();
    Delay_us(BQ_I2C_DELAY_US);
  }

  /* 发一个 STOP, 让总线回到空闲态。 */
  SCL_LOW();
  Delay_us(BQ_I2C_DELAY_US);
  SDA_LOW();
  Delay_us(BQ_I2C_DELAY_US);
  SCL_RELEASE();
  (void)BQ_I2C_WaitSCLHigh();
  Delay_us(BQ_I2C_DELAY_US);
  SDA_RELEASE();
  Delay_us(BQ_I2C_DELAY_US);
}

BQ_I2C_Status_t BQ_I2C_Start(void) {
  SDA_RELEASE();
  SCL_RELEASE();

  if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
    return BQ_I2C_ERR_TIMEOUT;
  }

  Delay_us(BQ_I2C_DELAY_US);

  if (SDA_READ() == GPIO_PIN_RESET) {
    return BQ_I2C_ERR_BUS_BUSY;
  }

  SDA_LOW();
  Delay_us(BQ_I2C_DELAY_US);
  SCL_LOW();
  return BQ_I2C_OK;
}

void BQ_I2C_Stop(void) {
  SCL_LOW();
  SDA_LOW();
  Delay_us(BQ_I2C_DELAY_US);

  SCL_RELEASE();
  (void)BQ_I2C_WaitSCLHigh();
  Delay_us(BQ_I2C_DELAY_US);

  SDA_RELEASE();
  Delay_us(BQ_I2C_DELAY_US);
}

BQ_I2C_Status_t BQ_I2C_WriteByte(uint8_t data) {
  uint8_t bit;

  for (bit = 0U; bit < 8U; bit++) {
    SCL_LOW();

    if ((data & 0x80U) != 0U) {
      SDA_RELEASE();
    } else {
      SDA_LOW();
    }

    Delay_us(BQ_I2C_DELAY_US);
    SCL_RELEASE();

    if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
      SCL_LOW();
      SDA_RELEASE();
      return BQ_I2C_ERR_TIMEOUT;
    }

    Delay_us(BQ_I2C_DELAY_US);
    SCL_LOW();
    data <<= 1;
  }

  /* Slave ACK bit: master releases SDA and samples it while SCL is high. */
  SDA_RELEASE();
  Delay_us(BQ_I2C_DELAY_US);
  SCL_RELEASE();

  if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
    SCL_LOW();
    return BQ_I2C_ERR_TIMEOUT;
  }

  Delay_us(BQ_I2C_DELAY_US);
  if (SDA_READ() != GPIO_PIN_RESET) {
    SCL_LOW();
    return BQ_I2C_ERR_NACK;
  }

  SCL_LOW();
  return BQ_I2C_OK;
}

BQ_I2C_Status_t BQ_I2C_ReadByte(uint8_t *data, uint8_t master_ack) {
  uint8_t bit;
  uint8_t value = 0U;

  if (data == NULL) {
    return BQ_I2C_ERR_PARAM;
  }

  SDA_RELEASE();

  for (bit = 0U; bit < 8U; bit++) {
    SCL_LOW();
    Delay_us(BQ_I2C_DELAY_US);
    SCL_RELEASE();

    if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
      SCL_LOW();
      return BQ_I2C_ERR_TIMEOUT;
    }

    Delay_us(BQ_I2C_DELAY_US);
    value = (uint8_t)(value << 1);
    if (SDA_READ() == GPIO_PIN_SET) {
      value |= 1U;
    }
  }

  SCL_LOW();

  /* master_ack=1: drive ACK low; master_ack=0: send NACK by releasing SDA. */
  if (master_ack != 0U) {
    SDA_LOW();
  } else {
    SDA_RELEASE();
  }

  Delay_us(BQ_I2C_DELAY_US);
  SCL_RELEASE();

  if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
    SCL_LOW();
    SDA_RELEASE();
    return BQ_I2C_ERR_TIMEOUT;
  }

  Delay_us(BQ_I2C_DELAY_US);
  SCL_LOW();
  SDA_RELEASE();

  *data = value;
  return BQ_I2C_OK;
}

static BQ_I2C_Stage_t read_stage = BQ_I2C_STAGE_NONE;
static BQ_I2C_Status_t read_error = BQ_I2C_OK;

BQ_I2C_Status_t BQ_I2C_GetReadError(BQ_I2C_Stage_t *stage) {
  if (stage != NULL) {
    *stage = read_stage;
  }
  return read_error;
}

FunctionalState I2C1_ReadByte(uint8_t *pBuffer, uint16_t length,
                              uint16_t ReadAddress, uint8_t DeviceAddress) {
  const uint8_t address =
      (uint8_t)((DeviceAddress & 0xFEU) | ((ReadAddress & 0x0700U) >> 7));
  if (pBuffer == NULL || length == 0U) {
    read_stage = BQ_I2C_STAGE_NONE;
    read_error = BQ_I2C_ERR_PARAM;
    return DISABLE;
  }

  read_stage = BQ_I2C_STAGE_START;
  read_error = BQ_I2C_Start();
  if (read_error != BQ_I2C_OK)
    return DISABLE;

  /* WriteByte checks the slave ACK on each transmitted byte. */
  read_stage = BQ_I2C_STAGE_DEVICE_WRITE;
  read_error = BQ_I2C_WriteByte(address);
  if (read_error != BQ_I2C_OK)
    goto stop;

  read_stage = BQ_I2C_STAGE_COMMAND;
  read_error = BQ_I2C_WriteByte((uint8_t)ReadAddress);
  if (read_error != BQ_I2C_OK)
    goto stop;

  read_stage = BQ_I2C_STAGE_REPEATED_START;
  read_error = BQ_I2C_Start();
  if (read_error != BQ_I2C_OK)
    goto stop;

  read_stage = BQ_I2C_STAGE_DEVICE_READ;
  read_error = BQ_I2C_WriteByte(address | 1U);
  if (read_error != BQ_I2C_OK)
    goto stop;

  for (uint16_t i = 0U; i < length; ++i) {
    read_stage = i == 0U ? BQ_I2C_STAGE_READ_LOW : BQ_I2C_STAGE_READ_HIGH;
    read_error = BQ_I2C_ReadByte(&pBuffer[i], i + 1U < length);
    if (read_error != BQ_I2C_OK)
      goto stop;
  }
  read_stage = BQ_I2C_STAGE_NONE;

stop:
  BQ_I2C_Stop();
  return read_error == BQ_I2C_OK ? ENABLE : DISABLE;
}

/**
 * @file   I2C_ReceiveByte
 * @brief  数据从高位到低位
 * @param  无
 * @retval I2C总线返回的数据
 */
static uint8_t I2C1_ReceiveByte(void) {
  uint8_t i = 8;
  uint8_t ReceiveByte = 0;

  SDA_RELEASE();
  while (i--) {
    ReceiveByte <<= 1;
    SCL_LOW();
    Delay_us(BQ_I2C_DELAY_US);

    SCL_RELEASE();
    Delay_us(BQ_I2C_DELAY_US);

    if (SDA_READ()) {
      ReceiveByte |= 0x01;
    }
  }
  SCL_LOW();
  return ReceiveByte;
}
uint8_t IIC1_read_one_byte(uint16_t ReadAddr)
 {
  uint8_t temp = 0;
  BQ_I2C_Start();
  BQ_I2C_WriteByte(0x08 << 1); // 发送器件地址0XA0,写数据

  (void)BQ_I2C_WaitSCLHigh();

  BQ_I2C_WriteByte(ReadAddr); // 发送低地址

  (void)BQ_I2C_WaitSCLHigh();

  BQ_I2C_Start();
  BQ_I2C_WriteByte(0X11); // 进入接收模式

  (void)BQ_I2C_WaitSCLHigh();

  temp = I2C1_ReceiveByte();
  // I2C1_Stop(); // 产生一个停止条件
  BQ_I2C_Stop();

  return temp;
}