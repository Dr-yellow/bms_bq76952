#include "bq76952_wakeup.h"

/* PB5 is NLWAKEUP: it drives Q18 (2N7002K), not TS2 directly.
 * PB5 HIGH -> Q18 ON -> TS2/WAKE pulled LOW.
 * PB5 LOW  -> Q18 OFF -> TS2/WAKE released.
 */
#define BQ_WAKE_GPIO_PORT GPIOB
#define BQ_WAKE_GPIO_PIN  GPIO_PIN_5
#define BQ_WAKE_PULSE_MS  100U
#define BQ_WAKE_SETTLE_MS 300U

void BQ76952_WakeupInit(void)
{
    /* Idle: Q18 OFF, WAKE/TS2 released. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_RESET);
}

GPIO_PinState BQ76952_GetWakePinLevel(void)
{
    /* Reads MCU-side PB5/Q18 gate, NOT the TS2 voltage. */
    return HAL_GPIO_ReadPin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN);
}

BQ_WakeupStatus_t BQ76952_Wakeup(void)
{
    /* Assert wake: PB5 high turns Q18 on and pulls TS2/WAKE low. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
    HAL_Delay(BQ_WAKE_PULSE_MS);

    if (BQ76952_GetWakePinLevel() != GPIO_PIN_SET) {
        HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_RESET);
        return BQ_WAKEUP_ERR_ASSERT_HIGH;
    }

    /* Deassert wake: PB5 low turns Q18 off and releases TS2/WAKE. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_RESET);
    HAL_Delay(BQ_WAKE_SETTLE_MS);

    if (BQ76952_GetWakePinLevel() != GPIO_PIN_RESET) {
        return BQ_WAKEUP_ERR_DEASSERT_LOW;
    }

    return BQ_WAKEUP_OK;
}
