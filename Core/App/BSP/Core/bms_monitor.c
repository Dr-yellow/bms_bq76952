#include "bms_monitor.h"
#include "bms_protectInit.h"
#include "bms_analysis.h"

_Static_assert(BMS_CELL_MAX == 3, "Match VCellMode 0x0007");
static float stackUnitV;
static float currentUnitA;
static int16_t lastCurrentRaw;
static int32_t currentUnitDeciMa;

/** @brief
 * 读取三节电芯电压（V），保留原始顺序并生成带编号的升序副本。任一读取失败时标记整组无效。
 */
void Bms_HalMonitorCellVoltage(void) {
  BMS_CellDataTypedef sorted[BMS_CELL_MAX];
  float volts[BMS_CELL_MAX];
  for (unsigned i = 0; i < BMS_CELL_MAX; ++i) {
    uint16_t raw;
    if (BQ76952_ReadWord(Cell1Voltage + 2U * i, &raw) != BQ_STATUS_OK) {
      BMS_MonitorData.CellValid = false;
      return;
    }
    volts[i] = (int16_t)raw / 1000.0f;
    unsigned j = i;
    while (j && sorted[j - 1].CellVoltage > volts[i]) {
      sorted[j] = sorted[j - 1];
      --j;
    }
    sorted[j] = (BMS_CellDataTypedef){volts[i], i + 1U};
  }
  for (unsigned i = 0; i < BMS_CELL_MAX; ++i) {
    BMS_MonitorData.CellVoltage[i] = volts[i];
    BMS_MonitorData.CellData[i] = sorted[i];
  }
  BMS_MonitorData.CellValid = true;
}

/** @brief 读取 Stack Voltage，按芯片配置换算为伏。读取失败时清除
 * StackValid，保留上次读数。 */
void Bms_HalMonitorBatteryVoltage(void) {
  uint16_t raw;
  BMS_MonitorData.StackValid =
      BQ76952_ReadWord(StackVoltage, &raw) == BQ_STATUS_OK;
  if (BMS_MonitorData.StackValid) {
    BMS_MonitorData.BatteryVoltage = (int16_t)raw * stackUnitV;
  }
}

static const char *tempStatus[2] = {"OFF", "OFF"};

/**
 * @brief 读取指定温度命令，将 0.1 K 转为摄氏度。
 * @param status 返回单位或本次失败原因。
 * @param command 温度直接命令地址。
 * @param temperature 成功时写入温度，失败时保持原值。
 * @return 通信成功且原始值有效时返回 true。
 */
static bool ReadTemperature(uint8_t command, float *temperature, const char **status) {
  uint16_t raw;
  if (BQ76952_ReadWord(command, &raw) != BQ_STATUS_OK) {
    *status = "I2C_ERR";
    return false;
  }
  if (raw == 0U || raw > 32767U) {
    *status = raw == 0U ? "RAW_ZERO" : "RAW_INVALID";
    debug_printf("Temp 0x%02X: invalid raw=0x%04X\r\n", command, raw);
    return false;
  }
  *temperature = raw * 0.1f - 273.15f;
  *status = "C";
  return true;
}

_Static_assert(BMS_TEMP_MAX >= 2, "TS1 and TS3 require two temperature slots");

/** @brief 在温度故障首次出现时回读实际配置和内部温度，不改变保护设置。 */
static void DiagnoseTemperature(void) {
  uint16_t battery;
  if (BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK) {
    debug_printf("BQ offline: BatteryStatus %s; skip TS diagnostics\r\n",
                 BQ76952_I2CStatusString(BQ76952_GetLastI2CError()));
    return;
  }
  uint32_t ts1 = BQ769x2_ReadRegister(TS1Config, 1U);
  uint32_t ts3 = BQ769x2_ReadRegister(TS3Config, 1U);
  uint32_t mask = BQ769x2_ReadRegister(VCellMode, 2U);
  uint16_t internal;
  debug_printf("TS1cfg=%02lX TS3cfg=%02lX VCellMode=%04lX\r\n",
               (unsigned long)ts1, (unsigned long)ts3, (unsigned long)mask);
  if (BQ76952_ReadWord(IntTemperature, &internal) == BQ_STATUS_OK)
    debug_printf("Internal raw=%u (0.1 K)\r\n", (unsigned)internal);
  else
    debug_printf("Internal temperature: I2C error\r\n");
  // ZHCU948B 表 4-6、4-7：原始 ADC 计数仅用于诊断。
  uint8_t frame[32];
  for (unsigned i = 0; i < 2U; ++i) {
    BQ_Status_t result = i ? BQ76952_ReadDAStatus7(frame) : BQ76952_ReadDAStatus6(frame);
    if (result == BQ_STATUS_OK) {
      const uint8_t *p = frame + (i ? 0U : 24U);
      debug_printf("TS%u ADC=0x%02X%02X%02X%02X\r\n", i ? 3U : 1U,
                   p[3], p[2], p[1], p[0]);
    } else {
      debug_printf("DASTATUS%u read failed\r\n", 6U + i);
    }
  }
  // 仅诊断，不将未启用的通道计入电池组或修改 VCellMode。
  for (unsigned i = BMS_CELL_MAX; i < 16U; ++i) {
    uint16_t raw;
    if (BQ76952_ReadWord(Cell1Voltage + 2U * i, &raw) != BQ_STATUS_OK) {
      debug_printf("VC%u: I2C error\r\n", i + 1U);
    } else if ((int16_t)raw > 500) {
      debug_printf("Check wiring: VC%u=%d mV\r\n", i + 1U, (int16_t)raw);
    }
  }
}

/** @brief 按固定通道保存 TS1 和 TS3，单路失败不影响另一路，保留 MOS 专用字段。 */
void Bms_HalMonitorCellTemperature(void) {
  BMS_MonitorDataTypedef *m = &BMS_MonitorData;
  m->TempValid[0] = ReadTemperature(TS1Temperature, &m->CellTemp[0], &tempStatus[0]);
  m->TempValid[1] = ReadTemperature(TS3Temperature, &m->CellTemp[1], &tempStatus[1]);
  m->CellTempEffectiveNumber = (uint32_t)m->TempValid[0] + m->TempValid[1];
  m->FetTempValid = m->TempValid[1];
  if (m->FetTempValid) m->FetTemp = m->CellTemp[1];
}

/** @brief 读取有符号 CC2
 * 电流，保存原始值并换算为安培；正值表示充电，负值表示放电。 */
void Bms_HalMonitorBatteryCurrent(void) {
  uint16_t raw;
  BMS_MonitorData.CurrentValid =
      BQ76952_ReadWord(CC2Current, &raw) == BQ_STATUS_OK;
  if (BMS_MonitorData.CurrentValid) {
    lastCurrentRaw = (int16_t)raw;
    BMS_MonitorData.BatteryCurrent = (int16_t)raw * currentUnitA;
  }
}

BMS_MonitorDataTypedef BMS_MonitorData;
osSemaphoreId_t BalanceSem;

static atomic_bool cellEnabled = true;
static atomic_bool packEnabled = true;
static atomic_bool tempEnabled = true;
static atomic_bool currentEnabled = true;
static atomic_bool currentPending;
static osThreadId_t monitorTask;

/** @brief 原子更新指定通道的采样开关，忽略非使能、非禁用的状态值。 */
static void SetEnabled(atomic_bool *enabled, BMS_StateTypedef state) {
  if (state == BMS_STATE_ENABLE || state == BMS_STATE_DISABLE) {
    *enabled = (state == BMS_STATE_ENABLE);
  }
}

/** @brief 启用或禁用单体电压采样，不影响电池组总压采样。 */
void BMS_MonitorStateCellVoltage(BMS_StateTypedef state) {
  SetEnabled(&cellEnabled, state);
}

/** @brief 启用或禁用电池组总压采样，不影响单体电压采样。 */
void BMS_MonitorStateBatVoltage(BMS_StateTypedef state) {
  SetEnabled(&packEnabled, state);
}

/** @brief 同时启用或禁用 TS1 电芯温度和 TS3 MOS 温度采样。 */
void BMS_MonitorStateCellTemp(BMS_StateTypedef state) {
  SetEnabled(&tempEnabled, state);
}

/** @brief 启用或禁用电流采样，同时控制定时轮询和中断触发采样。 */
void BMS_MonitorStateBatCurrent(BMS_StateTypedef state) {
  SetEnabled(&currentEnabled, state);
}

/** @brief 在中断中标记电流采样请求，不访问
 * I2C。任务处理前的多次请求合并为一次。 */
void BMS_MonitorHwCurrent(void) { currentPending = true; }

/**
 * @brief
 * 根据有效电流更新充电、放电和待机模式；待机超时且取得均衡信号量后才进入软件睡眠模式。
 * @param current 电池组电流（A），达到正、负阈值时分别判为充电、放电。
 */
static void BMS_MonitorSysMode(float current) {
  static uint32_t standbyStart;
  const uint32_t now = osKernelGetTickCount();
  const uint32_t timeout =
      (uint32_t)((uint64_t)SLEEP_TIMEOUT_MS * osKernelGetTickFreq() / 1000U);
  const BMS_SysModeTypedef previous = BMS_GlobalParam.SysMode;

  if (current >= ACTIVE_CURRENT_A) {
    BMS_GlobalParam.SysMode = BMS_MODE_CHARGE;
  } else if (current <= -ACTIVE_CURRENT_A) {
    BMS_GlobalParam.SysMode = BMS_MODE_DISCHARGE;
  } else if (current > -ACTIVE_CURRENT_A && current < ACTIVE_CURRENT_A) {
    if (previous == BMS_MODE_SLEEP) {
      return;
    }
    if (previous != BMS_MODE_STANDBY) {
      standbyStart = now;
      BMS_GlobalParam.SysMode = BMS_MODE_STANDBY;
    }
    // 未接入均衡信号量时，不能确认均衡已停止，保持待机。
    if (now - standbyStart >= timeout && BalanceSem != NULL &&
        osSemaphoreAcquire(BalanceSem, 0U) == osOK) {
      BMS_GlobalParam.SysMode = BMS_MODE_SLEEP;
      osSemaphoreRelease(BalanceSem);
    }
  }

  if (previous != BMS_GlobalParam.SysMode) {
    static const char *const names[] = {"INIT", "CHARGE", "DISCHARGE",
                                        "STANDBY", "SLEEP"};
    const int32_t deciMa = lastCurrentRaw * currentUnitDeciMa;
    const long magnitude = deciMa < 0 ? -deciMa : deciMa;
    debug_printf("Monitor mode: %d(%s) -> %d(%s), CC2=%d, I=%s%ld.%ld mA\r\n",
                 previous, names[previous], BMS_GlobalParam.SysMode,
                 names[BMS_GlobalParam.SysMode], lastCurrentRaw,
                 deciMa < 0 ? "-" : "", magnitude / 10, magnitude % 10);
  }
}

// 首次运行或重新启用时立即采样。按实际 tick 计时，超时只采最新一帧。
typedef struct {
  uint32_t last;
  bool started;
} MonitorTimer;

/**
 * @brief
 * 判断本周期是否需要采样，首次启用时立即触发，超时跳过错过的周期而不连续补采。
 * @param timer 当前通道独立维护的计时状态。
 * @param now 当前内核 tick，使用无符号差值处理回绕。
 * @param ms 采样间隔（毫秒），必须大于零。
 * @param enabled 禁用时重置计时状态。
 * @return 本次应执行采样时返回 true。
 */
static bool MonitorDue(MonitorTimer *timer, uint32_t now, uint32_t ms,
                       bool enabled) {
  if (!enabled) {
    timer->started = false;
    return false;
  }
  const uint32_t ticks = (osKernelGetTickFreq() * ms + 999U) / 1000U;
  if (!timer->started) {
    timer->started = true;
    timer->last = now;
    return true;
  }
  uint32_t elapsed = now - timer->last;
  if (elapsed < ticks)
    return false;
  timer->last += elapsed - elapsed % ticks;
  return true;
}

/** @brief 仅在确认状态变化时报告接入和充电事件，零电流不等同于拔出。 */
static void ReportChargerEvent(BMS_ChargerState state) {
  static BMS_ChargerState previous = CHARGER_UNKNOWN;
  if (state == CHARGER_UNKNOWN || state == previous) return;

  if (previous == CHARGER_CHARGING)
    debug_printf("Charger: CHARGE_CURRENT_STOPPED (below threshold)\r\n");
  if (state == CHARGER_POSSIBLE)
    debug_printf("Charger: POSSIBLE_INPUT (PACK above Stack)\r\n");
  if (state == CHARGER_CHARGING)
    debug_printf("Charger: INPUT_DETECTED, CHARGE_STARTED I=%ld mA\r\n",
                 (long)(BMS_MonitorData.BatteryCurrent * 1000.0f + 0.5f));
  previous = state;
}

/** @brief 用新鲜 CC2 样本确认充电，PACK 压差仅作接入提示，不改变保护或强制开管。 */
static void MonitorCharger(bool enabled) {
  static BMS_ChargerState candidate;
  BMS_MonitorDataTypedef *m = &BMS_MonitorData;
  uint16_t raw;
  uint8_t fet;
  m->PackPinValid = enabled && m->StackValid &&
      BQ76952_ReadWord(PACKPinVoltage, &raw) == BQ_STATUS_OK;
  if (m->PackPinValid) m->PackPinVoltage = (int16_t)raw * stackUnitV;
  m->FetStatusValid = enabled && BQ76952_ReadStatus(FETStatus, &fet) == BQ_STATUS_OK;
  m->ChargeFetOn = m->FetStatusValid && (fet & 0x01U);

  BMS_ChargerState next = CHARGER_UNKNOWN;
  if (enabled && m->CurrentValid) {
    if (m->BatteryCurrent >= ACTIVE_CURRENT_A)
      next = CHARGER_CHARGING;
    else if (m->BatteryCurrent > -ACTIVE_CURRENT_A &&
             m->PackPinValid && m->BatteryVoltage > 0 &&
             m->PackPinVoltage - m->BatteryVoltage >= CHARGER_DELTA_V)
      next = CHARGER_POSSIBLE;
    else if (m->PackPinValid)
      next = CHARGER_NO_EVIDENCE;
  }
  // 连续两次一致才确认；读数无效或状态切换时不沿用旧的充电结论。
  m->ChargerState = next == candidate ? next : CHARGER_UNKNOWN;
  candidate = next;
}

/**
 * @brief
 * 按各通道周期调度采样，禁用时清除有效标记。额外的电流中断采样不改变轮询周期。
 * @param now 本轮监控开始时的内核 tick。
 */
static void BMS_MonitorBattery(uint32_t now) {
  static MonitorTimer cells, stack, temp, current;
  static unsigned tempRetries;
  static bool faultReported;
  const bool readCells = cellEnabled, readStack = packEnabled;
  const bool readTemp = tempEnabled, readCurrent = currentEnabled;

  if (!readCells)
    BMS_MonitorData.CellValid = false;
  if (!readStack)
    BMS_MonitorData.StackValid = false;
  if (!readTemp) {
    faultReported = false;
    tempRetries = 0;
    tempStatus[0] = tempStatus[1] = "OFF";
    BMS_MonitorData.TempValid[0] = false;
    BMS_MonitorData.TempValid[1] = false;
    BMS_MonitorData.CellTempEffectiveNumber = 0;
    BMS_MonitorData.FetTempValid = false;
  }
  if (!readCurrent)
    BMS_MonitorData.CurrentValid = false;

  if (MonitorDue(&cells, now, CELL_VOLTAGE_PERIOD_MS, readCells))
    Bms_HalMonitorCellVoltage();
  if (MonitorDue(&stack, now, PACK_VOLTAGE_PERIOD_MS, readStack))
    Bms_HalMonitorBatteryVoltage();
  // 每次正常采样失败后，最多在接下来的三个任务周期重采，不阻塞其他通道。
  if (MonitorDue(&temp, now, TEMP_PERIOD_MS, readTemp)) {
    Bms_HalMonitorCellTemperature();
    tempRetries = BMS_MonitorData.CellTempEffectiveNumber < 2U ? 3U : 0U;
  } else if (tempRetries != 0U) {
    --tempRetries;
    Bms_HalMonitorCellTemperature();
    if (BMS_MonitorData.CellTempEffectiveNumber == 2U) {
      debug_printf("Temp recovered on retry %u\r\n", 3U - tempRetries);
      tempRetries = 0;
    } else if (!tempRetries && !faultReported) {
      debug_printf("Temp failed after 3 retries\r\n");
      DiagnoseTemperature();
      faultReported = true;
    }
  }
  if (BMS_MonitorData.CellTempEffectiveNumber == 2U) faultReported = false;

  // 中断只追加一次采样，不推迟下一次定时轮询。
  bool periodic = MonitorDue(&current, now, CURRENT_PERIOD_MS, readCurrent);
  bool pending = atomic_exchange(&currentPending, false);
  if (readCurrent && (periodic || pending)) {
    Bms_HalMonitorBatteryCurrent();
    MonitorCharger(true);
    if (BMS_MonitorData.CurrentValid)
      BMS_MonitorSysMode(BMS_MonitorData.BatteryCurrent);
    ReportChargerEvent(BMS_MonitorData.ChargerState);
  } else if (!readCurrent) {
    MonitorCharger(false);
  }
}

#if DEBUG_LOG_ENABLE
/**
 * @brief 将读数格式化为串口文本，无效时输出 NA，不依赖浮点 printf。
 * @param out 至少 16 字节的输出缓冲区。
 * @param valid 本次读数是否有效。
 * @param value 待显示的读数。
 * @param scale 1000 表示放大千倍后输出整数，10 表示保留一位小数。
 */
static void FormatReading(char out[16], bool valid, float value, int scale) {
  if (!valid) {
    strcpy(out, "NA");
    return;
  }
  long scaled = (long)(value * scale + (value < 0 ? -0.5f : 0.5f));
  if (scale == 1000) {
    snprintf(out, 16, "%ld", scaled);
  } else {
    long magnitude = scaled < 0 ? -scaled : scaled;
    snprintf(out, 16, "%s%ld.%ld", scaled < 0 ? "-" : "", magnitude / 10,
             magnitude % 10);
  }
}

/** @brief 输出同一轮的电压统计、功率、容量和保护位；无效样本显示 NA。 */
static void AnalysisReport(unsigned long sequence) {
  const BMS_AnalysisDataTypedef *a = &BMS_AnalysisData;
  char minV[16], maxV[16], avg[16], diff[16], power[16];
  FormatReading(minV, a->VoltageValid, a->CellVoltMin, 1000);
  FormatReading(maxV, a->VoltageValid, a->CellVoltMax, 1000);
  FormatReading(avg, a->VoltageValid, a->AverageVoltage, 1000);
  FormatReading(diff, a->VoltageValid, a->MaxVoltageDifference, 1000);
  FormatReading(power, a->PowerValid, a->PowerReal, 1000);
  debug_printf("Analysis #%lu Min=%s Max=%s Avg=%s Diff=%s mV P=%s mW Alert=0x%04X\r\n",
               sequence, minV, maxV, avg, diff, power, (unsigned)BMS_ProtectAlert);

  char soc[16], remain[16], capacity[16], net[16], elapsed[16];
  FormatReading(soc, a->SOCValid, a->SOC * 100.0f, 10);
  FormatReading(remain, a->SOCValid, a->CapacityRemain, 1000);
  FormatReading(capacity, true, a->CapacityReal, 1000);
  FormatReading(net, a->ChargeValid, a->NetChargeAh * 1000.0f, 10);
  if (a->ChargeValid)
    snprintf(elapsed, sizeof elapsed, "%lu", (unsigned long)a->ElapsedSeconds);
  else
    strcpy(elapsed, "NA");
  debug_printf("Charge #%lu SOC=%s%% Remain=%s Cap=%s Net=%s mAh Time=%s s\r\n",
               sequence, soc, remain, capacity, net, elapsed);
}

/**
 * @brief 按日志周期输出采样和分析结果，使用最近采样值，不额外访问 I2C。
 * @param now 本轮监控开始时的内核 tick。
 */
static void MonitorReport(uint32_t now) {
  static MonitorTimer report;
  static unsigned long sequence;
  if (!MonitorDue(&report, now, MONITOR_LOG_PERIOD_MS, true))
    return;
  const BMS_MonitorDataTypedef *m = &BMS_MonitorData;
  char v[3][16], stack[16], current[16], cellTemp[16], fetTemp[16];
  for (unsigned i = 0; i < BMS_CELL_MAX; ++i)
    FormatReading(v[i], m->CellValid, m->CellVoltage[i], 1000);
  FormatReading(stack, m->StackValid, m->BatteryVoltage, 1000);
  FormatReading(current, m->CurrentValid, m->BatteryCurrent * 1000.0f, 10);
  FormatReading(cellTemp, m->TempValid[0], m->CellTemp[0], 10);
  FormatReading(fetTemp, m->TempValid[1], m->CellTemp[1], 10);
  ++sequence;
  debug_printf("Monitor #%lu VC=%s/%s/%s mV Stack=%s mV I=%s mA\r\n",
               sequence, v[0], v[1], v[2], stack, current);
  debug_printf("Temp #%lu TS1=%s %s TS3=%s %s valid=%lu/2\r\n", sequence,
               cellTemp, tempStatus[0], fetTemp, tempStatus[1],
               (unsigned long)m->CellTempEffectiveNumber);
  AnalysisReport(sequence);
  static const char *const states[] = {"UNKNOWN", "NO_EVIDENCE", "POSSIBLE", "CHARGING"};
  char pack[16];
  FormatReading(pack, m->PackPinValid, m->PackPinVoltage, 1000);
  debug_printf("Charger #%lu State=%s PACK=%s mV CHG_FET=%s\r\n",
               sequence, states[m->ChargerState], pack,
               !m->FetStatusValid ? "NA" : (m->ChargeFetOn ? "ON" : "OFF"));
}
#endif

/**
 * @brief
 * 监控线程入口：周期采样、更新电池分析并按配置打印日志，任务超时后重新同步时间基准。
 * @param argument CMSIS-RTOS2 线程参数，当前未使用。
 */
static void BMS_MonitorTaskEntry(void *argument) {
  (void)argument;
  const uint32_t period =
      (osKernelGetTickFreq() * MONITOR_PERIOD_MS + 999U) / 1000U;
  // Alarm Raw Status bit7 在首次完整扫描（含热敏电阻）后保持置位。
  // INITCOMP 可能先置位。只读 0x64，不清除 0x62 中的告警。
  const uint16_t fullScanMask = 1U << 7;
  BQ_State_t state = {0};
  bool scanReady = false;
  for (unsigned attempt = 0; attempt <= 8U; ++attempt) {
    scanReady = BQ76952_GetState(&state) == BQ_STATUS_OK &&
                (state.alarm_raw_status & fullScanMask) != 0U;
    if (scanReady || attempt == 8U) break;
    osDelay(period);
  }
  debug_printf("Scan %s INITCOMP=%u FULLSCAN=%u BAT=%04X AlarmRaw=%04X\r\n",
               scanReady ? "ready" : "timeout", state.init_complete,
               (unsigned)((state.alarm_raw_status & fullScanMask) != 0U),
               state.battery_status, state.alarm_raw_status);
  // SHUTV 在低压关机前就会置位，趁总线可用回读实际阈值和延时。
  if (state.alarm_raw_status & (1U << 4)) {
    debug_printf("SHUTV=1: stack below shutdown threshold\r\n");
    uint32_t limit = BQ769x2_ReadRegister(ShutdownStackVoltage, 2U);
    uint32_t delay = BQ769x2_ReadRegister(LowVShutdownDelay, 1U);
    if (limit <= 32767U && delay <= 63U) {
      debug_printf("Shutdown stack=%lu mV delay=%lu s\r\n",
                   (unsigned long)limit * 10UL, (unsigned long)delay);
    } else {
      debug_printf("Shutdown settings unavailable\r\n");
    }
  }
  uint32_t next = osKernelGetTickCount();
  bool firstWake = true;
  for (;;) {
    const uint32_t now = osKernelGetTickCount();
    BMS_MonitorBattery(now);
    BMS_ProtectUpdate(now);
    BMS_AnalysisUpdate(&BMS_MonitorData, currentUnitA);
#if DEBUG_LOG_ENABLE
    MonitorReport(now);
#endif
    next += period;
    if (osDelayUntil(next) != osOK) {
      // 采样超时后重新同步，避免连续补采。
      osDelay(period);
      next = osKernelGetTickCount();
    }
    if (firstWake) {
      firstWake = false;
      debug_printf("Monitor wake dt=%lu ticks stackMinFree=%lu B\r\n",
                   (unsigned long)(osKernelGetTickCount() - now),
                   (unsigned long)osThreadGetStackSpace(osThreadGetId()));
    }
  }
}

/**
 * @brief 读取 DA 配置以确定电压和电流单位，设置通道数量并创建监控线程。
 * 已创建时直接返回；配置读取失败或线程创建失败时打印错误。
 */
void BMS_MonitorInit(void) {
  static const osThreadAttr_t attributes = {
      .name = "monitorTask",
      .stack_size = 2560U,
      .priority = osPriorityNormal5,
  };
  if (monitorTask != NULL) {
    return;
  }
  // 根据实际 DA 配置换算电压和电流，不假定芯片使用出厂单位。
  static const float amps[] = {0.0001f, 0.001f, 0.01f, 0.1f};
  uint32_t config = BQ769x2_ReadRegister(DAConfiguration, 1U);
  if (config > 0xFFU) {
    BMS_ProtectHwDevice();
    debug_printf("Monitor: DA configuration read failed\r\n");
    return;
  }
  stackUnitV = (config & 4U) ? 0.01f : 0.001f;
  currentUnitA = amps[config & 3U];
  static const int32_t deciMaPerCount[] = {1, 10, 100, 1000};
  currentUnitDeciMa = deciMaPerCount[config & 3U];
  debug_printf("DA=0x%02lX, CC2 unit=%ld uA/count\r\n", (unsigned long)config,
               (long)currentUnitDeciMa * 100L);
  BMS_GlobalParam.Cell_Real_Number = BMS_CELL_MAX;
  BMS_GlobalParam.Temp_Real_Number = 2U;
  monitorTask = osThreadNew(BMS_MonitorTaskEntry, NULL, &attributes);
  if (monitorTask == NULL) {
    BMS_ProtectHwDevice();
    debug_printf("Monitor: task creation failed\r\n");
  }
}
