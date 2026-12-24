#include "bms_app.h"

void bms_app_init(void) {

  Delay_ms(100);

  debug_printf("Partial reset done\r\n");

  // /* 拉低 TS2/WAKE 再从 SHUTDOWN 唤醒 */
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
  debug_printf("Partial reset done----33333\r\n");

  Delay_ms(300); // 等待 BQ76952 完成启动后再发起 I2C 通信

  debug_printf("[1] Wake pulse: PB5 open-drain LOW then release...\r\n");
  {
    BQ_WakeupStatus_t wake_status = BQ76952_Wakeup();
    if (wake_status != BQ_WAKEUP_OK) {
      debug_printf("[ERROR] Wake control GPIO failed, status=%d PB5=%d\r\n",
                   (int)wake_status, (int)BQ76952_GetWakePinLevel());
      while (1) {
        Delay_ms(1000U);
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
  CommandSubcommands(BQ769x2_RESET);
  Delay_ms(60U);
  BQ769x2_Init();
  Delay_ms(10U);
  // 二次RESET：MfgStatusInit(FET_EN=1) 是Init中写入的，只有RESET时才会被采样。
  // 第一次RESET在写入之前，FET_EN仍为0；再RESET一次即可让FET_EN自动置1退出FET测试模式
  CommandSubcommands(BQ769x2_RESET);
  Delay_ms(60U);
  BQ769x2_Init();
  Delay_ms(10U);
  CommandSubcommands(FET_ENABLE); // Enable the CHG and DSG FETs

  BQ769x2_OpenDSG(); // keep discharge FET on
  BQ769x2_OpenCHG(); // keep charge FET on
  Delay_ms(10);
  CommandSubcommands(
      SLEEP_DISABLE); // Sleep mode is enabled by default. For this example,
                      // Sleep is disabled to demonstrate full-speed
                      // measurements in Normal mode.

  Delay_ms(300);
  // BQ769x2_PrintStatus(); // 诊断：确认FET状态与MOS是否打开（此处应为 DSG=1
  //                        // CHG=1）
  // PB15_ONOFF(1);         // 亮灯
  // Delay_ms(1000);
}