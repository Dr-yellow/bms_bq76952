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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Com_debug.h"
#include "IO_CTRL.h"
#include "delay.h"
#include "drv_softi2c_bq769x0.h"
#include "i2c1.h"
// #include "wdg.h"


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
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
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
  // debug_printf("hallo bms\r\n");
  Delay_Init();
  IO_CTRL_Config();
  // I2C1_Configuration();

  Delay_ms(1000);

  /* RST_SHUT 拉高 100ms(<1s) 做一次部分复位，
     可退出 TS2 Soft SHUTDOWN 并复位卡死的 I2C 通信逻辑 */
  SHUT_ONOFF(1);
  Delay_ms(100);
  SHUT_ONOFF(0);
  Delay_ms(300);
  debug_printf("Partial reset done\r\n");

  /* 拉低 TS2/WAKE 再从 SHUTDOWN 唤醒 */
  WAKEUP_ONOFF(0);
  Delay_ms(100);
  debug_printf("WAKE low: PB5=%d\r\n", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5));
  WAKEUP_ONOFF(1); // 开漏释放 WAKE 引脚
  Delay_ms(10);
  debug_printf("WAKE released: PB5=%d SHUT=%d FETOFF=%d\r\n",
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5),
               HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8),
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3));

  SHUT_ONOFF(0);   // RST_SHUT pin set low
  FETOFF_ONOFF(0); // DFETOFF pin (BOTHOFF) set low, release BOTHOFF, keep FETs
                   // enabled
  Delay_ms(300);   // 等待 BQ76952 完成启动后再发起 I2C 通信
  I2C1_ScanBus();
  BQ769x2_Init();

  Delay_ms(10);
  // 二次RESET：MfgStatusInit(FET_EN=1) 是Init中写入的，只有RESET时才会被采样。
  // 第一次RESET在写入之前，FET_EN仍为0；再RESET一次即可让FET_EN自动置1退出FET测试模式
  CommandSubcommands(BQ769x2_RESET);
  Delay_ms(60);
  BQ769x2_Init(); // 第二次RESET清空了RAM配置，需要重新写入
  Delay_ms(10);
  CommandSubcommands(FET_ENABLE); // Enable the CHG and DSG FETs
  BQ769x2_PrintStatus(); // 诊断：确认FET状态与MOS是否打开（此处应为 DSG=1
                         // CHG=1）

  PB15_ONOFF(1); // 亮灯
  Delay_ms(1000);
		// IWDG_Init(6,1250);      //看门狗4S超时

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
void SystemClock_Config(void)
{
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
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
