#include "bms_app.h"
#include "bms_analysis.h"
#include "bms_protectInit.h"
#include "FreeRTOS.h"
#include "bms_config.h"
#include "bms_monitor.h"
#include "bq76952_i2c.h"
#include "task.h"

/* ADC校准参数 */
int ADC_offset, GAIN; // ADC偏移(mV) 和 总增益(uV)
float ADC_GAIN = 0;   // ADC增益值(uV)

// PB5、PA8 未配置为输出。由板上 K2 唤醒，不直接驱动 TS2。
static void WaitForBatteryMonitor(void) {
  BQ_I2C_Init();
  uint16_t status;
  while (BQ76952_ReadWord(BatteryStatus, &status) != BQ_STATUS_OK) {
    debug_printf("Wait BQ: %s stage=%u SCL=%d SDA=%d; press K2/WAKE\r\n",
                 BQ76952_I2CStatusString(BQ76952_GetLastI2CError()),
                 (unsigned)BQ76952_GetLastI2CStage(),
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8),
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9));
    vTaskDelay(pdMS_TO_TICKS(1000U));
  }
  debug_printf("BQ ready: BatteryStatus=0x%04X\r\n", status);
}

/* BQ芯片初始化(多芯片支持预留) */
static bool BQ_1_2_config(void) {
  if (!CommandSubcommands(BQ769x2_RESET)) return false;
  Delay_ms(60);
  if (!BMS_ProtectInit()) return false;
  uint8_t enabled = BQ769x2_GetFET_EN();
  if (enabled == 0 && !CommandSubcommands(FET_ENABLE)) return false;
  if (enabled > 1 || BQ769x2_GetFET_EN() != 1) return false;
  if (!CommandSubcommands(SLEEP_DISABLE)) return false;
  FETOFF_ONOFF(0); // 仅释放外部限制，故障时仍由芯片关断。
  return true;
}

BQ769X0_InitDataTypedef InitData;

void bms_app_init(void) {

  InitData.AlertOps.ocd = BMS_ProtectHwOCD;
  InitData.AlertOps.scd = BMS_ProtectHwSCD;
  InitData.AlertOps.ov = BMS_ProtectHwOV;
  InitData.AlertOps.uv = BMS_ProtectHwUV;

  // 使用硬件中断通知,如果烧写程序后必须重新上下电一次BQ芯片或者复位
  InitData.AlertOps.cc = BMS_MonitorHwCurrent;
  // InitData.AlertOps.cc 	 = NULL;

  // 这两个中断会造成系统故障
  // 第一个报警时设备故障,表示BQ芯片有问题了
  // 第二个报警可能存在被外界电磁信号干扰造成误判,之前出现过,换了个跟官方一样阻值的电阻就没出现过了
  InitData.AlertOps.device = BMS_ProtectHwDevice;
  InitData.AlertOps.ovrd = BMS_ProtectHwOvrd;

  InitData.ConfigData.SCDDelayTime = INIT_SCD_DELAY;
  InitData.ConfigData.OCDDelayTime = INIT_OCD_DELAY;
  InitData.ConfigData.UVDelayTime = INIT_UV_DELAY;
  InitData.ConfigData.OVDelayTime = INIT_OV_DELAY;
  InitData.ConfigData.UVPThreshold = INIT_UV_PROTECT * 1000;
  InitData.ConfigData.OVPThreshold = INIT_OV_PROTECT * 1000;

  // 硬件初始化
  // DFETOFFPinConfig=0x42：PB3 高电平同时禁止充放电。
  FETOFF_ONOFF(1);
  GPIO_InitTypeDef pin = {.Pin = FETOFF, .Mode = GPIO_MODE_OUTPUT_PP,
                          .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW};
  HAL_GPIO_Init(GPIOB_PORT, &pin);
  WaitForBatteryMonitor();
  if (!BQ_1_2_config()) {
    BMS_ProtectHwDevice();
    // 已开始写配置，失败后不自动重复复位或释放 FETOFF。
    for (;;) {
      debug_printf("Protection init failed; PB3 held high; reset required\r\n");
      vTaskDelay(pdMS_TO_TICKS(2000U));
    }
  }

  BMS_AnalysisInit(); // 启动监控线程前建立电荷基准
  BMS_MonitorInit(); // 电池监控初始化
// BMS_EnergyInit();	// 能量管理初始化
}
