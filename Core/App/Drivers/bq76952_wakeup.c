#include "bq76952_wakeup.h"

/* PB5 shares WAKEUP with K2. R86 connects WAKEUP to TS2. */
#define BQ_WAKE_GPIO_PORT GPIOB
#define BQ_WAKE_GPIO_PIN  GPIO_PIN_5
#define BQ_WAKE_PULSE_MS  100U
#define BQ_WAKE_SETTLE_MS 300U

void BQ76952_WakeupInit(void)
{
    /* Release the open-drain pin configured by MX_GPIO_Init. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
}

GPIO_PinState BQ76952_GetWakePinLevel(void)
{
    return HAL_GPIO_ReadPin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN);
}

BQ_WakeupStatus_t BQ76952_Wakeup(void)
{
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_RESET);
    HAL_Delay(BQ_WAKE_PULSE_MS);
    GPIO_PinState asserted = BQ76952_GetWakePinLevel();

    /* Always release. The resulting PB5 voltage cannot confirm BQ state. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
    HAL_Delay(BQ_WAKE_SETTLE_MS);
    return asserted == GPIO_PIN_RESET ? BQ_WAKEUP_OK : BQ_WAKEUP_ERR_ASSERT_LOW;
}
