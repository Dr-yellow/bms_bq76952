#include "bq76952_i2c.h"

/* Software I2C: PB8=SCL, PB9=SDA. Both pins are open-drain. */
#define BQ_I2C_GPIO_PORT GPIOB
#define BQ_I2C_SCL_PIN   GPIO_PIN_8
#define BQ_I2C_SDA_PIN   GPIO_PIN_9

#define BQ_I2C_DELAY_US       5U
#define BQ_I2C_SCL_TIMEOUT_US 200U

#define SCL_LOW()  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN, GPIO_PIN_RESET)
#define SCL_RELEASE() HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN, GPIO_PIN_SET)
#define SDA_LOW()  HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN, GPIO_PIN_RESET)
#define SDA_RELEASE() HAL_GPIO_WritePin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN, GPIO_PIN_SET)
#define SCL_READ() HAL_GPIO_ReadPin(BQ_I2C_GPIO_PORT, BQ_I2C_SCL_PIN)
#define SDA_READ() HAL_GPIO_ReadPin(BQ_I2C_GPIO_PORT, BQ_I2C_SDA_PIN)

static uint8_t s_dwt_ready = 0U;

static void BQ_I2C_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_dwt_ready = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) ? 1U : 0U;
}

static void BQ_I2C_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t ticks;

    if (s_dwt_ready == 0U) {
        return;
    }

    ticks = us * (SystemCoreClock / 1000000U);
    start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
        /* Busy wait for short software-I2C timing only. */
    }
}

static BQ_I2C_Status_t BQ_I2C_WaitSCLHigh(void)
{
    uint32_t elapsed = 0U;

    while (SCL_READ() == GPIO_PIN_RESET) {
        if (elapsed >= BQ_I2C_SCL_TIMEOUT_US) {
            return BQ_I2C_ERR_TIMEOUT;
        }
        BQ_I2C_DelayUs(1U);
        elapsed++;
    }
    return BQ_I2C_OK;
}

void BQ_I2C_Init(void)
{
    /* GPIO mode is configured in CubeMX: output open-drain, external pull-ups. */
    SCL_RELEASE();
    SDA_RELEASE();
    BQ_I2C_DWT_Init();
    BQ_I2C_DelayUs(100U);
}

BQ_I2C_Status_t BQ_I2C_Start(void)
{
    SDA_RELEASE();
    SCL_RELEASE();

    if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
        return BQ_I2C_ERR_TIMEOUT;
    }

    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);

    if (SDA_READ() == GPIO_PIN_RESET) {
        return BQ_I2C_ERR_BUS_BUSY;
    }

    SDA_LOW();
    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
    SCL_LOW();
    return BQ_I2C_OK;
}

void BQ_I2C_Stop(void)
{
    SCL_LOW();
    SDA_LOW();
    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);

    SCL_RELEASE();
    (void)BQ_I2C_WaitSCLHigh();
    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);

    SDA_RELEASE();
    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
}

BQ_I2C_Status_t BQ_I2C_WriteByte(uint8_t data)
{
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++) {
        SCL_LOW();

        if ((data & 0x80U) != 0U) {
            SDA_RELEASE();
        } else {
            SDA_LOW();
        }

        BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
        SCL_RELEASE();

        if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
            SCL_LOW();
            SDA_RELEASE();
            return BQ_I2C_ERR_TIMEOUT;
        }

        BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
        SCL_LOW();
        data <<= 1;
    }

    /* Slave ACK bit: master releases SDA and samples it while SCL is high. */
    SDA_RELEASE();
    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
    SCL_RELEASE();

    if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
        SCL_LOW();
        return BQ_I2C_ERR_TIMEOUT;
    }

    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
    if (SDA_READ() != GPIO_PIN_RESET) {
        SCL_LOW();
        return BQ_I2C_ERR_NACK;
    }

    SCL_LOW();
    return BQ_I2C_OK;
}

BQ_I2C_Status_t BQ_I2C_ReadByte(uint8_t *data, uint8_t master_ack)
{
    uint8_t bit;
    uint8_t value = 0U;

    if (data == NULL) {
        return BQ_I2C_ERR_PARAM;
    }

    SDA_RELEASE();

    for (bit = 0U; bit < 8U; bit++) {
        SCL_LOW();
        BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
        SCL_RELEASE();

        if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
            SCL_LOW();
            return BQ_I2C_ERR_TIMEOUT;
        }

        BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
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

    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
    SCL_RELEASE();

    if (BQ_I2C_WaitSCLHigh() != BQ_I2C_OK) {
        SCL_LOW();
        SDA_RELEASE();
        return BQ_I2C_ERR_TIMEOUT;
    }

    BQ_I2C_DelayUs(BQ_I2C_DELAY_US);
    SCL_LOW();
    SDA_RELEASE();

    *data = value;
    return BQ_I2C_OK;
}
