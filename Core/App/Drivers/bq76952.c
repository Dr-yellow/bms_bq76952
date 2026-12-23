#include "bq76952.h"

/* Direct command addresses from the BQ76952 technical reference manual. */
#define BQ76952_I2C_WRITE_ADDR  0x10U
#define BQ76952_I2C_READ_ADDR   0x11U
#define BQ76952_CMD_BATTERY_STATUS 0x12U
#define BQ76952_CMD_ALARM_RAW_STATUS 0x64U

#define BQ76952_BATTERY_STATUS_SLEEP_MASK (1U << 15)
#define BQ76952_ALARM_INITCOMP_MASK      (1U << 9)
#define BQ76952_ALARM_WAKE_MASK          (1U << 0)

static BQ_Status_t BQ76952_ReadWordInternal(uint8_t command, uint16_t *value)
{
    uint8_t low = 0U;
    uint8_t high = 0U;
    BQ_I2C_Status_t i2c_status;

    if (value == NULL) {
        return BQ_STATUS_ERR_PARAM;
    }

    i2c_status = BQ_I2C_Start();
    if (i2c_status != BQ_I2C_OK) {
        return BQ_STATUS_ERR_I2C;
    }

    i2c_status = BQ_I2C_WriteByte(BQ76952_I2C_WRITE_ADDR);
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    i2c_status = BQ_I2C_WriteByte(command);
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    /* Repeated START: command read transaction. */
    i2c_status = BQ_I2C_Start();
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    i2c_status = BQ_I2C_WriteByte(BQ76952_I2C_READ_ADDR);
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    i2c_status = BQ_I2C_ReadByte(&low, 1U);
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    i2c_status = BQ_I2C_ReadByte(&high, 0U);
    if (i2c_status != BQ_I2C_OK) {
        BQ_I2C_Stop();
        return BQ_STATUS_ERR_I2C;
    }

    BQ_I2C_Stop();
    *value = (uint16_t)(((uint16_t)high << 8) | low);
    return BQ_STATUS_OK;
}

BQ_Status_t BQ76952_ReadWord(uint8_t command, uint16_t *value)
{
    return BQ76952_ReadWordInternal(command, value);
}

BQ_Status_t BQ76952_GetState(BQ_State_t *state)
{
    BQ_Status_t status;

    if (state == NULL) {
        return BQ_STATUS_ERR_PARAM;
    }

    state->battery_status = 0U;
    state->alarm_raw_status = 0U;
    state->is_awake = 0U;
    state->init_complete = 0U;
    state->wake_flag = 0U;

    status = BQ76952_ReadWordInternal(BQ76952_CMD_BATTERY_STATUS,
                                      &state->battery_status);
    if (status != BQ_STATUS_OK) {
        return status;
    }

    state->is_awake =
        ((state->battery_status & BQ76952_BATTERY_STATUS_SLEEP_MASK) == 0U)
        ? 1U : 0U;

    if (state->is_awake == 0U) {
        return BQ_STATUS_SLEEP;
    }

    status = BQ76952_ReadWordInternal(BQ76952_CMD_ALARM_RAW_STATUS,
                                      &state->alarm_raw_status);
    if (status != BQ_STATUS_OK) {
        return status;
    }

    state->init_complete =
        ((state->alarm_raw_status & BQ76952_ALARM_INITCOMP_MASK) != 0U)
        ? 1U : 0U;

    state->wake_flag =
        ((state->alarm_raw_status & BQ76952_ALARM_WAKE_MASK) != 0U)
        ? 1U : 0U;

    if (state->init_complete == 0U) {
        return BQ_STATUS_INIT_PENDING;
    }

    return BQ_STATUS_OK;
}

const char *BQ76952_I2CStatusString(BQ_I2C_Status_t status)
{
    switch (status) {
    case BQ_I2C_OK: return "OK";
    case BQ_I2C_ERR_PARAM: return "PARAM";
    case BQ_I2C_ERR_BUS_BUSY: return "BUS_BUSY";
    case BQ_I2C_ERR_TIMEOUT: return "TIMEOUT";
    case BQ_I2C_ERR_NACK: return "NACK";
    default: return "UNKNOWN";
    }
}
