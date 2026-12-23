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

void BQ_I2C_Init(void);
BQ_I2C_Status_t BQ_I2C_Start(void);
void BQ_I2C_Stop(void);
BQ_I2C_Status_t BQ_I2C_WriteByte(uint8_t data);
BQ_I2C_Status_t BQ_I2C_ReadByte(uint8_t *data, uint8_t master_ack);

#endif
