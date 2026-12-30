#include "bms_app.h"
#include "bq76952_i2c.h"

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

  debug_printf("[3] Read Battery Status command 0x12 once...\r\n");
  // 1. 复位 BQ76952
  CommandSubcommands(BQ769x2_RESET);
  Delay_ms(60);

  // 2. 初始化寄存器，只执行一次
  BQ769x2_Init();
  Delay_ms(10);

  // 3. 检查是否处于 FET 测试模式
  if (BQ769x2_GetFET_EN() == 0) {
    CommandSubcommands(FET_ENABLE);
    Delay_ms(10);
  }

  // 4. 再次确认 FET 控制模式
  if (BQ769x2_GetFET_EN() == 1) {
    // 解除充放电 MOS 的主机关断限制
    // BQ769x2_OpenDSG();
    BQ769x2_OpenCHG();

    debug_printf("FET Enable OK\r\n");
  } else {
    debug_printf("FET Enable Failed\r\n");
  }

  Delay_ms(10);

  // 5. 禁止睡眠
  CommandSubcommands(SLEEP_DISABLE);
  Delay_ms(10);

}