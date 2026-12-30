#include "bms_protectInit.h"
#include "bms_monitor.h"

// 应用层目标值。电流、温度和延时不直接用旧版 BQ769x0 编码写入 BQ76952。
BMS_ProtectParamTypedef BMS_ProtectParam = {
    .ShoutdownVoltage = INIT_SHUTDOWN_VOLTAGE,
    .OVProtect = INIT_OV_PROTECT, .OVRelieve = INIT_OV_RELIEVE,
    .UVProtect = INIT_UV_PROTECT, .UVRelieve = INIT_UV_RELIEVE,
    .OCCProtect = INIT_OCC_MAX, .OCDProtect = INIT_OCD_MAX,
    .OVDelay = INIT_OV_DELAY, .UVDelay = INIT_UV_DELAY,
    .OCDDelay = INIT_OCD_DELAY, .SCDDelayTime = INIT_SCD_DELAY,
    .OCDRelieve = INIT_OCD_RELIEVE, .SCDRelieve = INIT_SCD_RELIEVE,
    .OCCDelayTime = INIT_OCC_DELAY, .OCCRelieve = INIT_OCC_RELIEVE,
    .OTCProtect = INIT_OTC_PROTECT, .OTCRelieve = INIT_OTC_RELIEVE,
    .OTDProtect = INIT_OTD_PROTECT, .OTDRelieve = INIT_OTD_RELIEVE,
    .LTCProtect = INIT_LTC_PROTECT, .LTCRelieve = INIT_LTC_RELIEVE,
    .LTDProtect = INIT_LTD_PROTECT, .LTDRelieve = INIT_LTD_RELIEVE,
};

BMS_ProtectAlertTypedef BMS_ProtectAlert = FlAG_ALERT_NO;

static atomic_uint pending;
static uint32_t occStart;
static bool timing;
static uint8_t appliedMask;

/** @brief 保存各过流故障最后一次出现的节拍，独立计算冷却时间。 */
typedef struct {
  uint32_t bit;
  uint32_t last;
} Cooldown;

static Cooldown occ = {FlAG_ALERT_OCC, 0};
static Cooldown ocd = {FlAG_ALERT_OCD, 0};
static Cooldown scd = {FlAG_ALERT_SCD, 0};

/** @brief 上报放电过流，等待监控任务处理。 */
void BMS_ProtectHwOCD(void) { atomic_fetch_or(&pending, FlAG_ALERT_OCD); }
/** @brief 上报放电短路，不在中断中访问总线。 */
void BMS_ProtectHwSCD(void) { atomic_fetch_or(&pending, FlAG_ALERT_SCD); }
/** @brief 上报单体过压。 */
void BMS_ProtectHwOV(void) { atomic_fetch_or(&pending, FlAG_ALERT_OV); }
/** @brief 上报单体欠压。 */
void BMS_ProtectHwUV(void) { atomic_fetch_or(&pending, FlAG_ALERT_UV); }
/** @brief 设备异常立即拉高 PB3，锁定双向禁止。 */
void BMS_ProtectHwDevice(void) {
  FETOFF_ONOFF(1);
  atomic_fetch_or(&pending, FLAG_ALERT_DEVICE);
}
/** @brief 外部异常立即禁止充放电，不自动恢复。 */
void BMS_ProtectHwOvrd(void) {
  FETOFF_ONOFF(1);
  atomic_fetch_or(&pending, FLAG_ALERT_OVRD);
}

/** @brief 故障持续时刷新计时，仅在有效电流下允许超时恢复。 */
static void CheckCooldown(Cooldown *timer, uint32_t active, uint32_t now,
                          uint8_t seconds) {
  if (active & timer->bit) {
    timer->last = now;
  } else if (BMS_MonitorData.CurrentValid &&
             now - timer->last >= seconds * osKernelGetTickFreq()) {
    BMS_ProtectAlert &= ~timer->bit;
  }
}

/** @brief 按 ZHCU948B 表 5-2、5-4、5-6 合并实时及锁存故障。 */
static uint32_t ReadProtection(void) {
  uint8_t a, b, c;
  if (BQ76952_ReadStatus(SafetyStatusA, &a) != BQ_STATUS_OK ||
      BQ76952_ReadStatus(SafetyStatusB, &b) != BQ_STATUS_OK ||
      BQ76952_ReadStatus(SafetyStatusC, &c) != BQ_STATUS_OK)
    return FLAG_ALERT_DEVICE;

  uint32_t flags = 0;
  if ((a & 0x80U) || (c & 0x40U)) flags |= FlAG_ALERT_SCD;
  if ((a & 0x60U) || (c & 0xA0U)) flags |= FlAG_ALERT_OCD;
  if (a & 0x10U) flags |= FlAG_ALERT_OCC;
  if ((a & 0x08U) || (c & 0x10U)) flags |= FlAG_ALERT_OV;
  if (a & 0x04U) flags |= FlAG_ALERT_UV;
  if (b & 0x10U) flags |= FlAG_ALERT_OTC;
  if (b & 0x20U) flags |= FlAG_ALERT_OTD;
  if (b & 0x01U) flags |= FlAG_ALERT_LTC;
  if (b & 0x02U) flags |= FlAG_ALERT_LTD;
  if ((b & 0xC4U) || (c & 0x06U)) flags |= FLAG_ALERT_DEVICE;
  return flags;
}

/** @brief 在监控线程中累计连续过流时间，按电压和 TS1 回差逐位恢复。 */
void BMS_ProtectUpdate(uint32_t now) {
  const BMS_MonitorDataTypedef *m = &BMS_MonitorData;
  const BMS_ProtectParamTypedef *p = &BMS_ProtectParam;
  uint32_t active = ReadProtection() | atomic_exchange(&pending, 0U);
  if (m->CurrentValid && m->BatteryCurrent > p->OCCProtect) {
    if (!timing) occStart = now;
    timing = true;
    if ((BMS_ProtectAlert & FlAG_ALERT_OCC) ||
        now - occStart >= p->OCCDelayTime * osKernelGetTickFreq())
      active |= FlAG_ALERT_OCC;
  } else {
    timing = false;
  }

  if (m->CellValid) {
    if (m->CellData[BMS_CELL_MAX - 1].CellVoltage < p->OVRelieve)
      BMS_ProtectAlert &= ~FlAG_ALERT_OV;
    if (m->CellData[0].CellVoltage > p->UVRelieve)
      BMS_ProtectAlert &= ~FlAG_ALERT_UV;
  }
  // 关断后电流归零，不能依赖当前工作模式判断是否恢复。
  if (m->TempValid[0]) {
    float t = m->CellTemp[0];
    if (t > p->OTCProtect) active |= FlAG_ALERT_OTC;
    if (t > p->OTDProtect) active |= FlAG_ALERT_OTD;
    if (t < p->LTCProtect) active |= FlAG_ALERT_LTC;
    if (t < p->LTDProtect) active |= FlAG_ALERT_LTD;
    if (t < p->OTCRelieve) BMS_ProtectAlert &= ~FlAG_ALERT_OTC;
    if (t < p->OTDRelieve) BMS_ProtectAlert &= ~FlAG_ALERT_OTD;
    if (t > p->LTCRelieve) BMS_ProtectAlert &= ~FlAG_ALERT_LTC;
    if (t > p->LTDRelieve) BMS_ProtectAlert &= ~FlAG_ALERT_LTD;
  }
  CheckCooldown(&occ, active, now, p->OCCRelieve);
  CheckCooldown(&ocd, active, now, p->OCDRelieve);
  CheckCooldown(&scd, active, now, p->SCDRelieve);
  BMS_ProtectAlert |= active;

  // 电压故障由芯片自主关断和恢复，不强制开管。
  if (BMS_ProtectAlert & (FLAG_ALERT_DEVICE | FLAG_ALERT_OVRD)) {
    FETOFF_ONOFF(1);
    return;
  }
  uint8_t mask = 0;
  if (BMS_ProtectAlert & (FlAG_ALERT_OCC | FlAG_ALERT_OTC | FlAG_ALERT_LTC))
    mask |= 0x0C; // CHG_OFF、PCHG_OFF
  if (BMS_ProtectAlert & (FlAG_ALERT_OCD | FlAG_ALERT_SCD | FlAG_ALERT_OTD | FlAG_ALERT_LTD))
    mask |= 0x03; // DSG_OFF、PDSG_OFF
  if (mask != appliedMask) {
    if (!BQ769x2_SetFETState(mask)) {
      BMS_ProtectHwDevice();
      BMS_ProtectAlert |= FLAG_ALERT_DEVICE;
      return;
    }
    appliedMask = mask;
  }
}

/** @brief 启动时配置并回读硬件保护，失败时由调用方保持 PB3 禁止。 */
bool BMS_ProtectInit(void) {

  // ZHCU948B §13.6：50.6 mV/LSB，欠压向上、过压向下取整。
  uint32_t uv = (InitData.ConfigData.UVPThreshold * 10U + 505U) / 506U;
  uint32_t ov = InitData.ConfigData.OVPThreshold * 10U / 506U;
  if (uv < 20U || uv > 90U || ov < 20U || ov > 110U || uv >= ov) {
    debug_printf("Invalid CUV/COV settings\r\n");
    return false;
  }
  if (!BQ769x2_Init((uint8_t)uv, (uint8_t)ov)) {
    BMS_ProtectHwDevice();
    return false;
  }
  // PB3 仍为高电平，先处理已有故障，再允许上层释放外部禁止。
  BMS_ProtectUpdate(osKernelGetTickCount());
  if (BMS_ProtectAlert & (FLAG_ALERT_DEVICE | FLAG_ALERT_OVRD)) return false;
  debug_printf("Protection verified: CUV=%lu.%lu COV=%lu.%lu mV\r\n",
               uv * 506UL / 10, uv * 506UL % 10,
               ov * 506UL / 10, ov * 506UL % 10);
  return true;
}
