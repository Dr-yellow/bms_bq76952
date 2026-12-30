/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */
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
#define LED5_GPIO_PIN            GPIO_PIN_15
#define LED5_ONOFF(x)            HAL_GPIO_WritePin(GPIOA_PORT, LED5_GPIO_PIN, (GPIO_PinState)(x))

/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* USER CODE BEGIN Prototypes */
void LEDXToggle(uint8_t ledx);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */

