#ifndef __BMS_MONITOR_H__
#define __BMS_MONITOR_H__

#include "cmsis_os2.h"
#include "bms_config.h"
#include "bms_types.h"
#include "bms_app.h"
#include <stdatomic.h>
#include "bq76952.h"

#define MONITOR_PERIOD_MS 250U
#define CELL_VOLTAGE_PERIOD_MS 250U
#define PACK_VOLTAGE_PERIOD_MS 250U
#define CURRENT_PERIOD_MS 1000U
#define MONITOR_LOG_PERIOD_MS 1000U
#define TEMP_PERIOD_MS 2000U
#define ACTIVE_CURRENT_A 0.020f
#define CHARGER_DELTA_V 0.30f // 外部电源判据，需按板上 PACK 与 Stack 实测偏差校准
typedef enum {
  CHARGER_UNKNOWN,       // 采样失效或正在确认
  CHARGER_NO_EVIDENCE,   // 未检测到充电，不能据此断定插头已拔出
  CHARGER_POSSIBLE,      // PACK 明显高于 Stack
  CHARGER_CHARGING       // 持续有正向电流流入电池
} BMS_ChargerState;
#define SLEEP_TIMEOUT_MS (BMS_ENTRY_SLEEP_TIME * 60000UL)
typedef struct {
  float CellTemp[BMS_TEMP_MAX]; // 固定顺序：[0] TS1 电芯，[1] TS3 MOS，单位 ℃
  bool TempValid[BMS_TEMP_MAX]; // 按通道判断，不用有效数量推断下标
  float BatteryVoltage;                       // 电池总电压
  float BatteryCurrent;                       // 电池组电流
  float PackPinVoltage; // PACK 外部端口电压，单位 V
  bool PackPinValid, FetStatusValid, ChargeFetOn;
  BMS_ChargerState ChargerState;
  float FetTemp; // TS3，摄氏度，不参与电芯温度排序
  bool CellValid, StackValid, CurrentValid, FetTempValid;
  BMS_CellDataTypedef CellData[BMS_CELL_MAX]; // 电芯数据,电压数据会从小到大排序
  float CellVoltage[BMS_CELL_MAX];            // 电芯电压,未排序的
  uint32_t CellTempEffectiveNumber;           // 两路有效读数总数，不代表电芯传感器数量
} BMS_MonitorDataTypedef;

extern BMS_MonitorDataTypedef BMS_MonitorData;


extern BMS_GlobalParamTypedef BMS_GlobalParam;
extern osSemaphoreId_t BalanceSem;

/** @brief 读取 DA 配置以确定电压和电流单位，设置通道数量并创建监控线程。 */
void BMS_MonitorInit(void);
/** @brief 在中断中标记电流采样请求，不访问 I2C。任务处理前的多次请求合并为一次。 */
void BMS_MonitorHwCurrent(void);
/** @brief 启用或禁用单体电压采样，不影响电池组总压采样。 */
void BMS_MonitorStateCellVoltage(BMS_StateTypedef state);
/** @brief 启用或禁用电池组总压采样，不影响单体电压采样。 */
void BMS_MonitorStateBatVoltage(BMS_StateTypedef state);
/** @brief 同时启用或禁用 TS1 电芯温度和 TS3 MOS 温度采样。 */
void BMS_MonitorStateCellTemp(BMS_StateTypedef state);
/** @brief 启用或禁用电流采样，同时控制定时轮询和中断触发采样。 */
void BMS_MonitorStateBatCurrent(BMS_StateTypedef state);

// 由板级采样模块实现，更新 BMS_MonitorData（电流单位 A）。
/** @brief 读取三节电芯电压（V），保留原始顺序并生成带编号的升序副本。任一读取失败时标记整组无效。 */
void Bms_HalMonitorCellVoltage(void);
/** @brief 读取 Stack Voltage，按芯片配置换算为伏。读取失败时清除 StackValid，保留上次读数。 */
void Bms_HalMonitorBatteryVoltage(void);
/** @brief 分别采集 TS1 电芯温度和 TS3 MOS 温度，独立更新有效性，按固定下标保存两路数据。 */
void Bms_HalMonitorCellTemperature(void);
/** @brief 读取有符号 CC2 电流，保存原始值并换算为安培；正值表示充电，负值表示放电。 */
void Bms_HalMonitorBatteryCurrent(void);

#endif // __BMS_MONITOR_H__
