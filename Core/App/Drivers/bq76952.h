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
    BQ_I2C_STAGE_WRITE_HIGH
} BQ_I2C_Stage_t;

typedef struct {
    uint16_t battery_status;
    uint16_t alarm_raw_status;
    uint8_t is_awake;
    uint8_t init_complete;
    uint8_t wake_flag;
} BQ_State_t;

/* BQ76952 7-bit address is 0x08; wire address bytes are 0x10/0x11. */
BQ_Status_t BQ76952_ReadWord(uint8_t command, uint16_t *value);
/* Write two bytes, low byte first, without CRC. Use a writable word address.
 * OK means all bytes were acknowledged. No readback is performed. */
BQ_Status_t BQ76952_WriteWord(uint8_t command, uint16_t value);
BQ_Status_t BQ76952_GetState(BQ_State_t *state);
BQ_I2C_Stage_t BQ76952_GetLastI2CStage(void);
BQ_I2C_Status_t BQ76952_GetLastI2CError(void);
const char *BQ76952_I2CStageString(BQ_I2C_Stage_t stage);
const char *BQ76952_I2CStatusString(BQ_I2C_Status_t status);

#endif
