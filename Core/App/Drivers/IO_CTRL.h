#ifndef __IO_CTRL_H
#define __IO_CTRL_H

#include "stm32f1xx_hal.h"

#define GPIOA_RCC                __HAL_RCC_GPIOA_CLK_ENABLE
#define GPIOA_PORT               GPIOA
#define SHUT                     GPIO_PIN_8
#define SHUT_ONOFF(x)            HAL_GPIO_WritePin(GPIOA_PORT, SHUT, (GPIO_PinState)(x))

#define GPIOB_RCC                __HAL_RCC_GPIOB_CLK_ENABLE
#define GPIOB_PORT               GPIOB
#define DDSG                     GPIO_PIN_0
#define DDSG_ONOFF(x)            HAL_GPIO_WritePin(GPIOB_PORT, DDSG, (GPIO_PinState)(x))
#define DCHG                     GPIO_PIN_1
#define DCHG_ONOFF(x)            HAL_GPIO_WritePin(GPIOB_PORT, DCHG, (GPIO_PinState)(x))
#define FETOFF                   GPIO_PIN_3
#define FETOFF_ONOFF(x)          HAL_GPIO_WritePin(GPIOB_PORT, FETOFF, (GPIO_PinState)(x))
#define ALERT                    GPIO_PIN_4
#define WAKEUP                   GPIO_PIN_5
#define WAKEUP_ONOFF(x)          HAL_GPIO_WritePin(GPIOB_PORT, WAKEUP, (GPIO_PinState)(x))
#define PB15                     GPIO_PIN_15
#define PB15_ONOFF(x)            HAL_GPIO_WritePin(GPIOB_PORT, PB15, (GPIO_PinState)(x))

void IO_CTRL_Config(void);

#endif
