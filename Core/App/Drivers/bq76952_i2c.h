#ifndef BQ76952_I2C_H
#define BQ76952_I2C_H

#include "stm32f1xx_hal.h"
#include "delay.h"

typedef enum {
    BQ_I2C_OK = 0,
    BQ_I2C_ERR_PARAM,
    BQ_I2C_ERR_BUS_BUSY,
    BQ_I2C_ERR_TIMEOUT,
    BQ_I2C_ERR_NACK
} BQ_I2C_Status_t;

typedef enum {
    BQ_I2C_STAGE_NONE = 0,
    BQ_I2C_STAGE_START,
    BQ_I2C_STAGE_DEVICE_WRITE,
    BQ_I2C_STAGE_COMMAND,
    BQ_I2C_STAGE_REPEATED_START,
    BQ_I2C_STAGE_DEVICE_READ,
    BQ_I2C_STAGE_READ_LOW,
    BQ_I2C_STAGE_READ_HIGH,
    BQ_I2C_STAGE_WRITE_LOW,
    BQ_I2C_STAGE_WRITE_HIGH,
    BQ_I2C_STAGE_WRITE_DATA
} BQ_I2C_Stage_t;

/* DeviceAddress is the wire address. For BQ76952 use 0x10 and an 8-bit command. */
FunctionalState I2C1_ReadByte(uint8_t *pBuffer, uint16_t length,
                              uint16_t ReadAddress, uint8_t DeviceAddress);
BQ_I2C_Status_t BQ_I2C_GetReadError(BQ_I2C_Stage_t *stage);

void BQ_I2C_Init(void);
BQ_I2C_Status_t BQ_I2C_Start(void);
void BQ_I2C_Stop(void);
BQ_I2C_Status_t BQ_I2C_WriteByte(uint8_t data);
BQ_I2C_Status_t BQ_I2C_ReadByte(uint8_t *data, uint8_t master_ack);
/* SDA 被从机拉低不放(复位/NACK 中途)时, 打时钟脉冲让从机释放 SDA, 再发 STOP。
 * 事务失败重试前调用, 避免总线一直卡死导致后续全部 NACK/START 失败。 */
void BQ_I2C_RecoverBus(void);

#endif
