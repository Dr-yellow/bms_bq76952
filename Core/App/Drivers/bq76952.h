#ifndef BQ76952_H
#define BQ76952_H

#include "stm32f1xx_hal.h"
#include "bq76952_i2c.h"

typedef enum {
    BQ_STATUS_OK = 0,
    BQ_STATUS_ERR_PARAM,
    BQ_STATUS_ERR_I2C,
    BQ_STATUS_SLEEP,
    BQ_STATUS_INIT_PENDING
} BQ_Status_t;

typedef struct {
    uint16_t battery_status;
    uint16_t alarm_raw_status;
    uint8_t is_awake;
    uint8_t init_complete;
    uint8_t wake_flag;
} BQ_State_t;

/* BQ76952 7-bit address is 0x08; wire address bytes are 0x10/0x11. */
BQ_Status_t BQ76952_ReadWord(uint8_t command, uint16_t *value);
BQ_Status_t BQ76952_GetState(BQ_State_t *state);
const char *BQ76952_I2CStatusString(BQ_I2C_Status_t status);

#endif
