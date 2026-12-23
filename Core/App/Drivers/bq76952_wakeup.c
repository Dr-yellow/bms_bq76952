#include "bq76952_wakeup.h"

/* STM32F103C8T6 PB5 is connected to BQ76952 TS2. */
#define BQ_WAKE_GPIO_PORT GPIOB
#define BQ_WAKE_GPIO_PIN  GPIO_PIN_5

void BQ76952_WakeupInit(void)
{
    /* PB5 is configured as open-drain output by MX_GPIO_Init().
       SET releases TS2; do not drive TS2 high push-pull. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
}

GPIO_PinState BQ76952_GetWakePinLevel(void)
{
    return HAL_GPIO_ReadPin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN);
}

BQ_WakeupStatus_t BQ76952_Wakeup(void)
{
    /* Pull TS2 low to wake the device from SHUTDOWN. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_RESET);
    HAL_Delay(100U);

    if (BQ76952_GetWakePinLevel() != GPIO_PIN_RESET) {
        HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
        return BQ_WAKEUP_ERR_PIN_STUCK_LOW;
    }

    /* Release TS2. The BQ76952 TS2 network must pull the line high. */
    HAL_GPIO_WritePin(BQ_WAKE_GPIO_PORT, BQ_WAKE_GPIO_PIN, GPIO_PIN_SET);
    HAL_Delay(300U);

    if (BQ76952_GetWakePinLevel() != GPIO_PIN_SET) {
        return BQ_WAKEUP_ERR_PIN_STUCK_LOW;
    }

    return BQ_WAKEUP_OK;
}
