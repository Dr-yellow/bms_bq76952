#include "bms_app.h"

void bms_app_init(void) {
  /* RST_SHUT 拉高 100ms(<1s) 做一次部分复位，
   可退出 TS2 Soft SHUTDOWN 并复位卡死的 I2C 通信逻辑 */
  HAL_Delay(100);

  SHUT_ONOFF(1);
  // Delay_ms(100);
  HAL_Delay(100);

  SHUT_ONOFF(0);
  // Delay_ms(300);
  HAL_Delay(300);

  debug_printf("Partial 22222 reset done\r\n");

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
}