#include "bms_app.h"
#include "bq76952_i2c.h"

// 本工程的 VCellMode=0x0007。不能把接在未保护通道上的电芯当成第 3 节。
static bool CheckCellInputs(void) {
  uint16_t v1, v2, v3, v16;
  // 退出 CFGUPDATE 后等待首轮电压转换；不把未更新的零值当成有效电压。
  for (unsigned i = 0; i < 10; ++i) {
    Delay_ms(100);
    if (BQ76952_ReadWord(Cell1Voltage, &v1) != BQ_STATUS_OK ||
        BQ76952_ReadWord(Cell2Voltage, &v2) != BQ_STATUS_OK ||
        BQ76952_ReadWord(Cell3Voltage, &v3) != BQ_STATUS_OK ||
        BQ76952_ReadWord(Cell16Voltage, &v16) != BQ_STATUS_OK) {
      debug_printf("[CHG] cell input read failed\r\n");
      return false;
    }
    if (v1 && v2 && (v3 || v16))
      break;
  }
  debug_printf("[CHG] VC1=%d VC2=%d VC3=%d VC16=%d mV\r\n",
               (int16_t)v1, (int16_t)v2, (int16_t)v3, (int16_t)v16);
  // EVE 20P 标准工作窗口；这里只检查启动条件，不替代运行中的硬件保护。
  return v1 >= 2500 && v1 < 4200 && v2 >= 2500 && v2 < 4200 &&
         v3 >= 2500 && v3 < 4200 && (int16_t)v16 < 2500;
}

void bms_app_init(void) {

  debug_printf("Partial reset 00000\r\n");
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
  BQ_I2C_Init();

  debug_printf("[1] Wake pulse: PB5 open-drain LOW then release...\r\n");

  debug_printf("[2] I2C bus electrical check...\r\n");
  debug_printf("PB8/SCL=%d PB9/SDA=%d\r\n",
               (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8),
               (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9));

  if (!CommandSubcommands(BQ769x2_RESET)) {
    debug_printf("[CHG] RESET not acknowledged; skip FET commands\r\n");
    return;
  }
  Delay_ms(60);

  if (!BQ769x2_Init()) {
    debug_printf("[CHG] configuration failed; do not charge, check CFGUPDATE\r\n");
    return;
  }

  if (!CheckCellInputs()) {
    debug_printf("[CHG] check cell voltages and 3S mapping; skip FET commands\r\n");
  } else if (!BQ769x2_EnableNormalFETControl()) {
    debug_printf("[CHG] FET_EN not confirmed; skip FET_CONTROL\r\n");
  } else if (!BQ769x2_OpenCHG()) {
    debug_printf("[CHG] FET_CONTROL write failed\r\n");
  } else {
    debug_printf("[CHG] CHG release sent; check FET and CC2_raw\r\n");
  }

  Delay_ms(10);

  // 5. 禁止睡眠
  CommandSubcommands(SLEEP_DISABLE);
  Delay_ms(10);

}
