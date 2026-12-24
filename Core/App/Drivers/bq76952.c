#include "bq76952.h"
#include "Com_debug.h"

/* Direct command addresses from the BQ76952 technical reference manual. */
#define BQ76952_I2C_WRITE_ADDR  0x10U
#define BQ76952_I2C_READ_ADDR   0x11U
#define BQ76952_CMD_BATTERY_STATUS 0x12U
#define BQ76952_CMD_ALARM_RAW_STATUS 0x64U

#define BQ76952_BATTERY_STATUS_SLEEP_MASK (1U << 15)
#define BQ76952_ALARM_INITCOMP_MASK      (1U << 9)
#define BQ76952_ALARM_WAKE_MASK          (1U << 0)

static BQ_I2C_Stage_t s_last_i2c_stage = BQ_I2C_STAGE_NONE;
static BQ_I2C_Status_t s_last_i2c_error = BQ_I2C_OK;

BQ_I2C_Stage_t BQ76952_GetLastI2CStage(void) { return s_last_i2c_stage; }
BQ_I2C_Status_t BQ76952_GetLastI2CError(void) { return s_last_i2c_error; }

const char *BQ76952_I2CStageString(BQ_I2C_Stage_t stage)
{
    switch (stage) {
    case BQ_I2C_STAGE_START: return "START";
    case BQ_I2C_STAGE_DEVICE_WRITE: return "DEVICE_WRITE_0x10";
    case BQ_I2C_STAGE_COMMAND: return "COMMAND";
    case BQ_I2C_STAGE_REPEATED_START: return "REPEATED_START";
    case BQ_I2C_STAGE_DEVICE_READ: return "DEVICE_READ_0x11";
    case BQ_I2C_STAGE_READ_LOW: return "READ_LOW";
    case BQ_I2C_STAGE_READ_HIGH: return "READ_HIGH";
    case BQ_I2C_STAGE_WRITE_LOW: return "WRITE_LOW";
    case BQ_I2C_STAGE_WRITE_HIGH: return "WRITE_HIGH";
    case BQ_I2C_STAGE_WRITE_DATA: return "WRITE_DATA";
    default: return "NONE";
    }
}

/* On success the caller owns the transaction and must send STOP. */
static BQ_Status_t BQ76952_BeginCommand(uint8_t command)
{
    BQ_I2C_Status_t io;

    s_last_i2c_error = BQ_I2C_OK;
    s_last_i2c_stage = BQ_I2C_STAGE_START;
    io = BQ_I2C_Start();
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; return BQ_STATUS_ERR_I2C; }

    s_last_i2c_stage = BQ_I2C_STAGE_DEVICE_WRITE;
    io = BQ_I2C_WriteByte(BQ76952_I2C_WRITE_ADDR);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    s_last_i2c_stage = BQ_I2C_STAGE_COMMAND;
    io = BQ_I2C_WriteByte(command);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    return BQ_STATUS_OK;
}

uint8_t IIC1_write_n_bytes(uint16_t WriteAddr, const uint8_t *pData, uint8_t Len)
{
    if (pData == NULL || Len == 0U) {
        s_last_i2c_stage = BQ_I2C_STAGE_NONE;
        s_last_i2c_error = BQ_I2C_ERR_PARAM;
        return 4U;
    }

    /* BeginCommand checks both ACKs and stops on address errors. */
    if (BQ76952_BeginCommand((uint8_t)(WriteAddr & 0xFFU)) != BQ_STATUS_OK) {
        if (s_last_i2c_stage == BQ_I2C_STAGE_START) {
            debug_printf("START failed! %s\r\n", BQ76952_I2CStatusString(s_last_i2c_error));
            return 5U;
        }
        debug_printf("%s Address %s!\r\n",
                     s_last_i2c_stage == BQ_I2C_STAGE_DEVICE_WRITE ? "Device" : "Register",
                     BQ76952_I2CStatusString(s_last_i2c_error));
        return s_last_i2c_stage == BQ_I2C_STAGE_DEVICE_WRITE ? 1U : 2U;
    }

    for (uint8_t t = 0U; t < Len; ++t) {
        s_last_i2c_stage = BQ_I2C_STAGE_WRITE_DATA;
        if (Len == 2U) {
            s_last_i2c_stage = t == 0U ? BQ_I2C_STAGE_WRITE_LOW : BQ_I2C_STAGE_WRITE_HIGH;
        }
        s_last_i2c_error = BQ_I2C_WriteByte(pData[t]);
        if (s_last_i2c_error != BQ_I2C_OK) {
            BQ_I2C_Stop();
            debug_printf("Data %s! index=%u\r\n",
                         BQ76952_I2CStatusString(s_last_i2c_error), (unsigned)t);
            return 3U;
        }
    }

    BQ_I2C_Stop();
    Delay_us(50U);
    s_last_i2c_stage = BQ_I2C_STAGE_NONE;
    return 0U;
}

BQ_Status_t BQ76952_WriteWord(uint8_t command, uint16_t value)
{
    const uint8_t data[2] = { (uint8_t)value, (uint8_t)(value >> 8) };
    return IIC1_write_n_bytes(command, data, 2U) == 0U ? BQ_STATUS_OK : BQ_STATUS_ERR_I2C;
}

BQ_Status_t BQ76952_ReadWord(uint8_t command, uint16_t *value)
{
    uint8_t low = 0U, high = 0U;
    BQ_I2C_Status_t io;
    BQ_Status_t status;

    if (value == NULL) {
        s_last_i2c_stage = BQ_I2C_STAGE_NONE;
        s_last_i2c_error = BQ_I2C_ERR_PARAM;
        return BQ_STATUS_ERR_PARAM;
    }

    status = BQ76952_BeginCommand(command);
    if (status != BQ_STATUS_OK) { return status; }

    s_last_i2c_stage = BQ_I2C_STAGE_REPEATED_START;
    io = BQ_I2C_Start();
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    s_last_i2c_stage = BQ_I2C_STAGE_DEVICE_READ;
    io = BQ_I2C_WriteByte(BQ76952_I2C_READ_ADDR);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    s_last_i2c_stage = BQ_I2C_STAGE_READ_LOW;
    io = BQ_I2C_ReadByte(&low, 1U);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    s_last_i2c_stage = BQ_I2C_STAGE_READ_HIGH;
    io = BQ_I2C_ReadByte(&high, 0U);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return BQ_STATUS_ERR_I2C; }

    BQ_I2C_Stop();
    *value = (uint16_t)(((uint16_t)high << 8) | low);
    s_last_i2c_stage = BQ_I2C_STAGE_NONE;
    return BQ_STATUS_OK;
}

#define BQ76952_CMD_DM_ADDR 0x3EU /* 写 RAM 寄存器地址到这里 */
#define BQ76952_CMD_DM_READ 0x40U /* 从这里读 RAM 数据缓冲区 */

uint32_t BQ769x2_ReadRegister(uint16_t reg_addr, uint8_t datalen) {
    uint8_t addr[2] = {(uint8_t)(reg_addr & 0xFFU),
                       (uint8_t)((reg_addr >> 8) & 0xFFU)};
    uint8_t buf[4] = {0U, 0U, 0U, 0U};
    BQ_I2C_Status_t io;
    uint8_t i;
    uint32_t value = 0U;

    if (datalen == 0U || datalen > 4U) {
        return 0xFFFFFFFFU;
    }

    /* 第 1 段: 把 RAM 地址写到命令 0x3E (独立事务)。 */
    if (IIC1_write_n_bytes(BQ76952_CMD_DM_ADDR, addr, 2U) != 0U) {
        return 0xFFFFFFFFU;
    }

    /* 第 2 段: repeated start 从命令 0x40 读 datalen 字节。 */
    s_last_i2c_error = BQ_I2C_OK;
    s_last_i2c_stage = BQ_I2C_STAGE_START;
    io = BQ_I2C_Start();
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; return 0xFFFFFFFFU; }

    s_last_i2c_stage = BQ_I2C_STAGE_DEVICE_WRITE;
    io = BQ_I2C_WriteByte(BQ76952_I2C_WRITE_ADDR);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return 0xFFFFFFFFU; }

    s_last_i2c_stage = BQ_I2C_STAGE_COMMAND;
    io = BQ_I2C_WriteByte(BQ76952_CMD_DM_READ);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return 0xFFFFFFFFU; }

    s_last_i2c_stage = BQ_I2C_STAGE_REPEATED_START;
    io = BQ_I2C_Start();
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return 0xFFFFFFFFU; }

    s_last_i2c_stage = BQ_I2C_STAGE_DEVICE_READ;
    io = BQ_I2C_WriteByte(BQ76952_I2C_READ_ADDR);
    if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return 0xFFFFFFFFU; }

    for (i = 0U; i < datalen; i++) {
        io = BQ_I2C_ReadByte(&buf[i], (i < (datalen - 1U)) ? 1U : 0U);
        if (io != BQ_I2C_OK) { s_last_i2c_error = io; BQ_I2C_Stop(); return 0xFFFFFFFFU; }
    }

    BQ_I2C_Stop();
    s_last_i2c_stage = BQ_I2C_STAGE_NONE;

    for (i = 0U; i < datalen; i++) {
        value |= ((uint32_t)buf[i]) << (8U * i);
    }
    return value;
}

BQ_Status_t BQ76952_GetState(BQ_State_t *state) {
    BQ_Status_t status;

    if (state == NULL) {
        return BQ_STATUS_ERR_PARAM;
    }

    state->battery_status = 0U;
    state->alarm_raw_status = 0U;
    state->is_awake = 0U;
    state->init_complete = 0U;
    state->wake_flag = 0U;

    status = BQ76952_ReadWord(BQ76952_CMD_BATTERY_STATUS,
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

    status = BQ76952_ReadWord(BQ76952_CMD_ALARM_RAW_STATUS,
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
