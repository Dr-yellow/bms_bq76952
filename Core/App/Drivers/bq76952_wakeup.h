#ifndef BQ76952_WAKEUP_H
#define BQ76952_WAKEUP_H

#include "stm32f1xx_hal.h"

typedef enum {
    BQ_WAKEUP_OK = 0,
    BQ_WAKEUP_ERR_ASSERT_HIGH,
    BQ_WAKEUP_ERR_DEASSERT_LOW
} BQ_WakeupStatus_t;

void BQ76952_WakeupInit(void);
BQ_WakeupStatus_t BQ76952_Wakeup(void);
GPIO_PinState BQ76952_GetWakePinLevel(void);

#endif
