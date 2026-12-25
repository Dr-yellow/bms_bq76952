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
#include "tim.h"
#include "usart.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Com_debug.h"
#include "bq76952_diag.h"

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
typedef struct {
  unsigned pa8;
  uint16_t stack_raw;
  uint16_t alarm_raw;
  BQ_DiagStatus stack_rc;
  BQ_DiagStatus alarm_rc;
} BQ_DiagInputs;

static unsigned BQ_ReadShutPin(void)
{
  /* PA8 is not configured as an output on this diagnostic build. */
  return (unsigned)(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_SET);
}

static void BQ_LogInputs(uint32_t tick, const BQ_DiagInputs *inputs)
{
  /* Stack Voltage is a signed raw value in the device's configured userV unit. */
  debug_printf("BQ INPUT t=%lu ms PA8=%u stack_userV=%d stack_rc=%s raw_alarm=0x%04X alarm_rc=%s SHUTV=%u\r\n",
               (unsigned long)tick, inputs->pa8, (int)(int16_t)inputs->stack_raw,
               BQ_Diag_Error(inputs->stack_rc), (unsigned)inputs->alarm_raw,
               BQ_Diag_Error(inputs->alarm_rc),
               (unsigned)(inputs->alarm_rc == BQ_DIAG_OK && (inputs->alarm_raw & 0x0010U) != 0U));
}


/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */
  /* Snapshot the reset flags before HAL setup, then clear them for next boot. */
  const uint32_t reset_csr = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();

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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  debug_printf("STM32 RESET CSR=0x%08lX PIN=%u POR_PDR=%u SW=%u IWDG=%u WWDG=%u LPWR=%u\r\n",
               (unsigned long)reset_csr,
               (unsigned)((reset_csr & RCC_CSR_PINRSTF) != 0U),
               (unsigned)((reset_csr & RCC_CSR_PORRSTF) != 0U),
               (unsigned)((reset_csr & RCC_CSR_SFTRSTF) != 0U),
               (unsigned)((reset_csr & RCC_CSR_IWDGRSTF) != 0U),
               (unsigned)((reset_csr & RCC_CSR_WWDGRSTF) != 0U),
               (unsigned)((reset_csr & RCC_CSR_LPWRRSTF) != 0U));
  const BQ_DiagStatus init = BQ_Diag_Init();
  const uint32_t poll_period_ms = 50U;
  uint32_t good_samples = 0U;
  uint32_t first_ok_ms = 0U;
  uint32_t last_ok_ms = 0U;
  uint16_t last_status = 0U;
  BQ_DiagInputs last_inputs = {0};
  uint32_t pa8_high_count = 0U;
  uint32_t alarm_ok_count = 0U;
  unsigned shutv_seen = 0U;
  debug_printf("BQ76952 read-only diagnostic; 50 ms polling; PA8 + stack + raw alarm; wake with K2.\r\n");
  if (init != BQ_DIAG_OK) {
    debug_printf("BQ INIT FAIL: %s\r\n", BQ_Diag_Error(init));
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t poll_start_ms = HAL_GetTick();
    uint16_t battery_status = 0U;
    if (init == BQ_DIAG_OK) {
      const BQ_DiagStatus rc = BQ_Diag_ReadBatteryStatus(&battery_status);
      const uint32_t sample_ms = HAL_GetTick();
      const unsigned pa8 = BQ_ReadShutPin();
      if (rc == BQ_DIAG_OK) {
        BQ_DiagInputs inputs = {0};
        inputs.pa8 = pa8;
        inputs.stack_rc = BQ_Diag_ReadStackVoltage(&inputs.stack_raw);
        inputs.alarm_rc = BQ_Diag_ReadAlarmRawStatus(&inputs.alarm_raw);
        last_inputs = inputs;
        if (good_samples == 0U) {
          first_ok_ms = sample_ms;
          pa8_high_count = 0U;
          alarm_ok_count = 0U;
          shutv_seen = 0U;
          debug_printf("BQ UP t=%lu ms BatteryStatus=0x%04X\r\n",
                       (unsigned long)sample_ms, (unsigned)battery_status);
          BQ_LogInputs(sample_ms, &inputs);
        }
        pa8_high_count += pa8;
        if (inputs.alarm_rc == BQ_DIAG_OK) {
          ++alarm_ok_count;
          if ((inputs.alarm_raw & 0x0010U) != 0U) shutv_seen = 1U;
        }
        last_ok_ms = sample_ms;
        last_status = battery_status;
        ++good_samples;
        if (good_samples == 20U) {
          debug_printf("BQ STABLE t=%lu ms ok=%lu span=%lu ms BatteryStatus=0x%04X\r\n",
                       (unsigned long)sample_ms, (unsigned long)good_samples,
                       (unsigned long)(last_ok_ms - first_ok_ms), (unsigned)last_status);
          BQ_LogInputs(sample_ms, &inputs);
        }
      } else if (good_samples != 0U) {
        debug_printf("BQ DOWN t=%lu ms ok=%lu span=%lu ms last_ok=%lu ms last_status=0x%04X err=%s\r\n",
                     (unsigned long)sample_ms, (unsigned long)good_samples,
                     (unsigned long)(last_ok_ms - first_ok_ms), (unsigned long)last_ok_ms,
                     (unsigned)last_status, BQ_Diag_Error(rc));
        BQ_LogInputs(last_ok_ms, &last_inputs);
        debug_printf("BQ WINDOW PA8_at_loss=%u PA8_high_samples=%lu alarm_ok=%lu SHUTV_seen=%u\r\n",
                     pa8, (unsigned long)pa8_high_count, (unsigned long)alarm_ok_count, shutv_seen);
        good_samples = 0U;
      }
    }

    const uint32_t elapsed_ms = HAL_GetTick() - poll_start_ms;
    if (elapsed_ms < poll_period_ms) {
      HAL_Delay(poll_period_ms - elapsed_ms);
    }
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
