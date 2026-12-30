#ifndef BMS_ANALYSIS_H
#define BMS_ANALYSIS_H

#include "bms_monitor.h"
#include "bms_protectInit.h"
#include "bq76952.h"
#include "bms_utils.h"

typedef struct {
  uint8_t SOH, SOP, SOE; // 预留，未估算
  uint32_t LoopCount;
  float CapacityLoop;
  float SOC; // 0～1，仅 SOCValid 时可用
  float AverageVoltage, MaxVoltageDifference; // V
  float PowerReal; // W，充电为正
  float CellVoltMax, CellVoltMin;
  float CapacityRated, CapacityReal, CapacityRemain; // Ah，实际容量为温度补偿估值
  float NetChargeAh; // 自最近电荷基准以来的净电荷；不是剩余容量
  uint32_t ElapsedSeconds;
  bool VoltageValid, PowerValid, ChargeValid, SOCValid;
} BMS_AnalysisDataTypedef;

extern BMS_AnalysisDataTypedef BMS_AnalysisData;
/** @brief 在监控任务创建前初始化容量与硬件电荷基准。 */
void BMS_AnalysisInit(void);
/** @brief 在监控任务中更新统计量和 SOC，currentUnitA 为每个 userA 对应的安培数。 */
void BMS_AnalysisUpdate(const BMS_MonitorDataTypedef *sample, float currentUnitA);
// 仅在监控任务中调用，使用外部标定的当前 SOC 建立基准。
bool BMS_AnalysisSetSOC(float soc);

#endif
