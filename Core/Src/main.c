/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Com_debug.h"
#include "bq76952.h"
#include "bq76952_i2c.h"
#include "bq76952_wakeup.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  debug_printf("\r\n====================================\r\n");
  debug_printf(" BQ76952 WAKEUP / STATUS TEST\r\n");
  debug_printf("====================================\r\n");

  // BQ76952_WakeupInit();
  /* RST_SHUT 拉高 100ms(<1s) 做一次部分复位，
   可退出 TS2 Soft SHUTDOWN 并复位卡死的 I2C 通信逻辑 */
  HAL_Delay(100);

  SHUT_ONOFF(1);
  // Delay_ms(100);
  HAL_Delay(100);

  SHUT_ONOFF(0);
  // Delay_ms(300);
  HAL_Delay(300);

  debug_printf("Partial reset done\r\n");

  // /* 拉低 TS2/WAKE 再从 SHUTDOWN 唤醒 */
  WAKEUP_ONOFF(0);
  // Delay_ms(100);
  HAL_Delay(100);

  debug_printf("WAKE low: PB5=%d\r\n", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5));
  WAKEUP_ONOFF(1); // 开漏释放 WAKE 引脚
                   // Delay_ms(10);
  HAL_Delay(10);

  debug_printf("WAKE released: PB5=%d SHUT=%d FETOFF=%d\r\n",
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5),
               HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8),
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3));

  SHUT_ONOFF(0);   // RST_SHUT pin set low
  FETOFF_ONOFF(0); // DFETOFF pin (BOTHOFF) set low, release BOTHOFF, keep FETs
  debug_printf("Partial reset done----33333\r\n");
  // Delay_ms(300);   // 等待 BQ76952 完成启动后再发起 I2C 通信
  HAL_Delay(300);

  BQ_I2C_Init();

  debug_printf("[1] Wake pulse: PB5 open-drain LOW then release...\r\n");
  {
    BQ_WakeupStatus_t wake_status = BQ76952_Wakeup();
    if (wake_status != BQ_WAKEUP_OK) {
      debug_printf("[ERROR] Wake control GPIO failed, status=%d PB5=%d\r\n",
                   (int)wake_status, (int)BQ76952_GetWakePinLevel());
      while (1) {
        HAL_Delay(1000U);
      }
    }
  }

  debug_printf("[OK] PB5 sampled LOW during pulse. After release PB5=%d\r\n",
               (int)BQ76952_GetWakePinLevel());

  debug_printf("[2] I2C bus electrical check...\r\n");
  debug_printf("PB8/SCL=%d PB9/SDA=%d\r\n",
               (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8),
               (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9));

  debug_printf("[3] Read Battery Status command 0x12 once...\r\n");
  {
    uint16_t value = 0U;
    BQ_Status_t ret = BQ76952_ReadWord(0x12U, &value);
    if (ret == BQ_STATUS_OK) {
      debug_printf("[I2C PASS] BatteryStatus=0x%04X SLEEP(bit15)=%u\r\n", value,
                   (unsigned int)((value >> 15) & 1U));
    } else {
      debug_printf("[I2C FAIL] stage=%s error=%s code=%d\r\n",
                   BQ76952_I2CStageString(BQ76952_GetLastI2CStage()),
                   BQ76952_I2CStatusString(BQ76952_GetLastI2CError()),
                   (int)BQ76952_GetLastI2CError());
    }
  }

  debug_printf("[4] Polling full BQ76952 state...\r\n");
  {
    BQ_State_t bq_state;
    BQ_Status_t bq_status;
    uint8_t retry, reported = 0U;
    for (retry = 0U; retry < 10U; retry++) {
      bq_status = BQ76952_GetState(&bq_state);
      if (bq_status == BQ_STATUS_OK) {
        debug_printf("BatteryStatus=0x%04X AlarmRaw=0x%04X Awake=%u "
                     "INITCOMP=%u WAKE=%u\r\n",
                     bq_state.battery_status, bq_state.alarm_raw_status,
                     bq_state.is_awake, bq_state.init_complete,
                     bq_state.wake_flag);
        debug_printf(
            "[SUCCESS] BQ76952 awake and initialization complete.\r\n");
        reported = 1U;
        break;
      }
      if (bq_status == BQ_STATUS_ERR_I2C) {
        debug_printf("[I2C FAIL] stage=%s error=%s\r\n",
                     BQ76952_I2CStageString(BQ76952_GetLastI2CStage()),
                     BQ76952_I2CStatusString(BQ76952_GetLastI2CError()));
      } else {
        debug_printf("[STATE] BatteryStatus=0x%04X Awake=%u Result=%d\r\n",
                     bq_state.battery_status, bq_state.is_awake,
                     (int)bq_status);
      }
      HAL_Delay(100U);
    }
    if (reported == 0U)
      debug_printf("[TIMEOUT] BQ76952 state not confirmed.\r\n");
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
