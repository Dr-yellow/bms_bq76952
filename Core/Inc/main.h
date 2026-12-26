/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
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

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
