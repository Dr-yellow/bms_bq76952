/* STM32F103C8T6 + BQ76952. Bare-metal, software I2C, no CRC.
 * PB8 = SCL, PB9 = SDA. Default: wake using board's K2 button.
 * Optional PB5 only through a verified voltage-compatible wake interface.
 * Direct measurement and status reads only. No data writes, reset or FET commands.
 */
#include "bq76952_diag.h"
#include "stm32f1xx_hal.h"

#ifndef BQ_DIAG_GPIO_WAKE
#define BQ_DIAG_GPIO_WAKE 0
#endif
#define WAKE GPIO_PIN_5
#if BQ_DIAG_GPIO_WAKE
#define DIAG_GPIO_PINS (WAKE | SCL | SDA)
#else
#define DIAG_GPIO_PINS (SCL | SDA)
#endif
#define SCL  GPIO_PIN_8
#define SDA  GPIO_PIN_9
#define BUS  GPIOB

static uint32_t half_ticks;

static void low(uint16_t pins) { HAL_GPIO_WritePin(BUS, pins, GPIO_PIN_RESET); }
static void release(uint16_t pins) { HAL_GPIO_WritePin(BUS, pins, GPIO_PIN_SET); }
static int high(uint16_t pin) { return HAL_GPIO_ReadPin(BUS, pin) == GPIO_PIN_SET; }

static void pause_i2c(void)
{
    uint32_t t = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - t) < half_ticks) {}
}

static BQ_DiagStatus clock_high(void)
{
    release(SCL);
    for (unsigned i = 0; i < 100u; ++i) {
        if (high(SCL)) {
            pause_i2c();
            return BQ_DIAG_OK;
        }
        pause_i2c();
    }
    return BQ_DIAG_ERR_SCL_LOW;
}

/* Also used for a repeated START. SDA is released while SCL is low. */
static BQ_DiagStatus start(void)
{
    release(SDA);
    pause_i2c();
    BQ_DiagStatus s = clock_high();
    if (s != BQ_DIAG_OK) return s;
    if (!high(SDA)) return BQ_DIAG_ERR_SDA_LOW;
    low(SDA);
    pause_i2c();
    low(SCL);
    return BQ_DIAG_OK;
}

static BQ_DiagStatus stop(void)
{
    low(SCL | SDA);
    pause_i2c();
    BQ_DiagStatus s = clock_high();
    release(SDA);
    pause_i2c();
    if (s != BQ_DIAG_OK) return s;
    return high(SDA) ? BQ_DIAG_OK : BQ_DIAG_ERR_SDA_LOW;
}

static BQ_DiagStatus send_byte(uint8_t data, BQ_DiagStatus nack)
{
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1) {
        if ((data & mask) != 0u) release(SDA); else low(SDA);
        pause_i2c();
        BQ_DiagStatus s = clock_high();
        if (s != BQ_DIAG_OK) return s;
        low(SCL);
    }
    release(SDA);
    pause_i2c();
    BQ_DiagStatus s = clock_high();
    if (s != BQ_DIAG_OK) return s;
    int got_ack = !high(SDA);
    low(SCL);
    return got_ack ? BQ_DIAG_OK : nack;
}

static BQ_DiagStatus recv_byte(uint8_t *data, int ack)
{
    uint8_t v = 0u;
    release(SDA);
    for (unsigned i = 0; i < 8u; ++i) {
        pause_i2c();
        BQ_DiagStatus s = clock_high();
        if (s != BQ_DIAG_OK) return s;
        v = (uint8_t)((v << 1) | (high(SDA) ? 1u : 0u));
        low(SCL);
    }
    if (ack) low(SDA); else release(SDA);
    pause_i2c();
    BQ_DiagStatus s = clock_high();
    low(SCL);
    release(SDA);
    if (s != BQ_DIAG_OK) return s;
    *data = v;
    return BQ_DIAG_OK;
}

BQ_DiagStatus BQ_Diag_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    release(DIAG_GPIO_PINS);
    io.Pin = DIAG_GPIO_PINS;
    io.Mode = GPIO_MODE_OUTPUT_OD;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUS, &io);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    half_ticks = SystemCoreClock / 100000u; /* 10 us half-period */
    uint32_t before = DWT->CYCCNT;
    for (unsigned i = 0; i < 32u; ++i) { __NOP(); }
    if (half_ticks == 0u || DWT->CYCCNT == before) {
        half_ticks = 0u;
        return BQ_DIAG_ERR_TIMER;
    }

#if BQ_DIAG_GPIO_WAKE
    low(WAKE);
    HAL_Delay(10u);
    int wake_low = !high(WAKE);
    release(WAKE);
    if (!wake_low) return BQ_DIAG_ERR_WAKE;
    HAL_Delay(500u); /* Initial diagnostic wait, not a ready indication. */
#endif
    return BQ_DIAG_OK;
}

static BQ_DiagStatus read_word(uint8_t reg, uint16_t *out)
{
    uint8_t lo, hi;
    if (out == 0) return BQ_DIAG_ERR_PARAM;
    if (half_ticks == 0u) return BQ_DIAG_ERR_TIMER;

    BQ_DiagStatus s = start();
    if (s != BQ_DIAG_OK) {
        release(SCL | SDA);
        return s;
    }
    s = send_byte(0x10u, BQ_DIAG_ERR_ADDR_WRITE_NACK);
    if (s == BQ_DIAG_OK) s = send_byte(reg, BQ_DIAG_ERR_REG_NACK);
    if (s == BQ_DIAG_OK) s = start();
    if (s == BQ_DIAG_OK) s = send_byte(0x11u, BQ_DIAG_ERR_ADDR_READ_NACK);
    if (s == BQ_DIAG_OK) s = recv_byte(&lo, 1);
    if (s == BQ_DIAG_OK) s = recv_byte(&hi, 0);

    BQ_DiagStatus end = stop();
    if (s != BQ_DIAG_OK) return s;
    if (end != BQ_DIAG_OK) return end;
    *out = (uint16_t)((uint16_t)lo | ((uint16_t)hi << 8));
    return BQ_DIAG_OK;
}

BQ_DiagStatus BQ_Diag_ReadBatteryStatus(uint16_t *out)
{
    return read_word(0x12u, out);
}

BQ_DiagStatus BQ_Diag_ReadCellVoltage(uint8_t cell, uint16_t *out)
{
    if (cell < 1u || cell > 16u) return BQ_DIAG_ERR_PARAM;
    return read_word((uint8_t)(0x14u + 2u * (cell - 1u)), out);
}

BQ_DiagStatus BQ_Diag_ReadStackVoltage(uint16_t *out)
{
    return read_word(0x34u, out);
}

BQ_DiagStatus BQ_Diag_ReadAlarmRawStatus(uint16_t *out)
{
    return read_word(0x64u, out);
}

const char *BQ_Diag_Error(BQ_DiagStatus result)
{
    switch (result) {
    case BQ_DIAG_OK: return "OK";
    case BQ_DIAG_ERR_PARAM: return "BAD_PARAM";
    case BQ_DIAG_ERR_TIMER: return "DWT_NOT_RUNNING";
    case BQ_DIAG_ERR_WAKE: return "PB5_NOT_LOW";
    case BQ_DIAG_ERR_SCL_LOW: return "PB8_SCL_STUCK_LOW";
    case BQ_DIAG_ERR_SDA_LOW: return "PB9_SDA_STUCK_LOW";
    case BQ_DIAG_ERR_ADDR_WRITE_NACK: return "WRITE_ADDR_0x10_NACK";
    case BQ_DIAG_ERR_REG_NACK: return "REGISTER_POINTER_NACK";
    case BQ_DIAG_ERR_ADDR_READ_NACK: return "READ_ADDR_0x11_NACK";
    default: return "UNKNOWN";
    }
}
