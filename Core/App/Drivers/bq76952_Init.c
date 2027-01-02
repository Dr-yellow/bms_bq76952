#include "bq76952_Init.h"
#include <stddef.h>

// 三元锂和磷酸铁锂区别看标称电压,三元锂:3.6V或3.7V
// 磷酸铁锂 : 3.2V
// 三元锂过充终止:4.2V  				磷酸铁锂过充终止:3.6V
// 三元锂过放截止:3.2V  				磷酸铁锂过放截止:2.5V
// 以上值只是行业参考，锂电池过充、过放值还得根据电池卖家给的值

// BQ芯片可配置过压保护阈值,范围3.15~4.7V
// static const uint16_t OVPThreshold = 4200;

// BQ芯片可配置欠压保护阈值,范围1.58~3.1V
// static const uint16_t UVPThreshold = 2900;
// */

typedef struct {
  uint16_t address;
  uint16_t value;
  uint8_t length;
} BQ769x2_InitSetting;

static const BQ769x2_InitSetting init_settings[] = {
    {PowerConfig, 0x2D80, 2}, // 深度睡眠时保持 LDO 工作
    {REG0Config, 0x01, 1},    // 启用 REG0 预稳压器
    {REG12Config, 0x0D, 1},   // REG1 输出 3.3 V

    {DFETOFFPinConfig, 0x42, 1}, // DFETOFF 同时控制充放电 MOS
    {ALERTPinConfig, 0x2A, 1},   // ALERT 高电平有效
    {TS1Config, 0x07, 1},        // 电芯温度
    {TS3Config, 0x0F, 1},        // MOS 温度
    {HDQPinConfig, 0x00, 1},     // 未接热敏电阻

    {VCellMode, 0x0007, 2},         // 仅启用 VC1～VC3 通道保护
    {EnabledProtectionsA, 0xBC, 1}, // SCD、OCD1、OCC、COV、CUV
    {EnabledProtectionsB, 0xF7, 1}, // 温度保护
    {DefaultAlarmMask, 0xF882, 2},  // 启用 FullScan 和 ADScan 告警

    /**
  * @brief 充电或静置时自动均衡 配置值
  * @retval 0x00	禁止自动均衡
     0x01	允许充电时均衡
     0x02	允许静置时均衡
     0x03	允许充电及静置时均衡
  */
    {BalancingConfiguration, 0x01, 1},

    {CUVThreshold, 0x31, 1},    // 欠压约 2479 mV
    {COVThreshold, 0x55, 1},    // 过压约 4301 mV
    {OCCThreshold, 0x05, 1},    // 充电过流 10 mV
    {OCD1Threshold, 0x0A, 1},   // 放电过流 20 mV
    {SCDThreshold, 0x05, 1},    // 短路 100 mV
    {SCDDelay, 0x03, 1},        // 短路延时 30 us
    {SCDLLatchLimit, 0x01, 1},  // 短路锁存次数
    // 不覆盖 Mfg Status Init（H2）；保留器件的 PF_EN 等设置。
    // 退出配置模式后读回实际 FET_EN (bit4)，仅在需要时切换一次。
};

// 通过FET_CONTROL子命令(0x0097)单独控制充放电MOS管
// FET_STATUS (0x7F)：bit0=CHG, bit1=PCHG, bit2=DSG,
// bit3=PDSG（1=打开,0=关闭）——只读 FET_CONTROL(0x0097)
// 采用“主机强制关闭”语义（1=强制关闭, 0=允许器件正常导通）：
//   bit0=DSG_OFF, bit1=PDSG_OFF, bit2=CHG_OFF, bit3=PCHG_OFF
// 注意：不要用 FET_STATUS 反推后回写 FET_CONTROL。FET_STATUS
// 反映的是FET实际状态
//       （含器件自主控制结果），回写存在时序竞争：若在FET尚未导通时读取，会把“另一路”
//       也误置为强制关闭，导致MOS始终无法打开。这里用软件保存期望的强制关闭掩码，
//       每次整字节写入，避免该竞争。
static uint8_t s_FET_off_mask = 0x00; // 0=不强制关闭任何FET（允许器件正常导通）

static bool BQ769x2_SetFETState(uint8_t off_mask) {
  uint8_t TX_Reg[3];
  uint8_t TX_Buffer[2];
  TX_Reg[0] = (uint8_t)FET_CONTROL;
  TX_Reg[1] = (uint8_t)(FET_CONTROL >> 8);
  TX_Reg[2] = off_mask & 0x0F;
  if (IIC1_write_n_bytes(0x3E, TX_Reg, 3) != 0)
    return false;
  Delay_us(1000);
  TX_Buffer[0] = Checksum(TX_Reg, 3);
  TX_Buffer[1] = 0x05; // 地址2字节+数据1字节+校验/长度2字节=5
  if (IIC1_write_n_bytes(0x60, TX_Buffer, 2) != 0)
    return false;
  Delay_us(1000);
  s_FET_off_mask = TX_Reg[2];
  return true;
}

// 发送子命令 (子命令是 16 位,形参必须用 uint16_t,否则高字节被截断)。
bool CommandSubcommands(uint16_t command) {
  const uint8_t bytes[] = {(uint8_t)command, (uint8_t)(command >> 8)};
  // RESET 和 FET_ENABLE 不可盲重发，ACK 丢失时器件可能已经执行。
  uint8_t ret = IIC1_write_n_bytes(0x3E, bytes, 2U);
  debug_printf("[SUB] cmd=0x%04X ret=%u\r\n", (unsigned)command, ret);
  Delay_ms(50U);
  return ret == 0U;
}

// 0x0057 是返回 H2 的子命令，不是地址 0x57 的直接命令。
static bool ReadManufacturingStatus(uint16_t *status) {
  uint8_t frame[4] = {(uint8_t)MANUFACTURINGSTATUS,
                      (uint8_t)(MANUFACTURINGSTATUS >> 8)};
  if (IIC1_write_n_bytes(0x3E, frame, 2) != 0)
    return false;

  for (unsigned i = 0; i < 10; ++i) {
    uint16_t echo, trailer;
    Delay_ms(1);
    if (BQ76952_ReadWord(0x3E, &echo) != BQ_STATUS_OK)
      return false;
    if (echo != MANUFACTURINGSTATUS)
      continue;
    if (BQ76952_ReadWord(0x40, status) != BQ_STATUS_OK ||
        BQ76952_ReadWord(0x60, &trailer) != BQ_STATUS_OK)
      return false;
    frame[2] = (uint8_t)*status;
    frame[3] = (uint8_t)(*status >> 8);
    // 0x60 为反码校验，0x61 为子命令、数据、校验和长度的总字节数。
    if ((trailer >> 8) != 6 || (uint8_t)trailer != Checksum(frame, 4)) {
      debug_printf("[CHG] invalid MFG checksum/length: 0x%04X\r\n",
                   (unsigned)trailer);
      return false;
    }
    debug_printf("[CHG] MFG=0x%04X FET_EN=%u\r\n", (unsigned)*status,
                 (*status >> 4) & 1U);
    return true;
  }
  debug_printf("[CHG] MFG response timeout\r\n");
  return false;
}

bool BQ769x2_EnableNormalFETControl(void) {
  const uint16_t fet_en = 1U << 4;
  uint16_t status;
  if (!ReadManufacturingStatus(&status))
    return false;
  if (status & fet_en)
    return true;

  // 0x0022 是翻转命令。即使 ACK 丢失也只回读，不重复发送。
  CommandSubcommands(FET_ENABLE);
  return ReadManufacturingStatus(&status) && (status & fet_en);
}

void Subcommands(uint16_t command, uint16_t data, uint8_t type)
// See the TRM or the BQ76952 header file for a full list of Subcommands
{
  // security keys and Manu_data writes dont work with this function (reading
  // these commands works) max readback size is 32 bytes i.e. DASTATUS, CUV/COV
  // snapshot
  uint8_t TX_Reg[4] = {0x00, 0x00, 0x00, 0x00};
  uint8_t TX_Buffer[2] = {0x00, 0x00};

  // TX_Reg in little endian format
  TX_Reg[0] = command & 0xff;
  TX_Reg[1] = (command >> 8) & 0xff;

  if (type == W) {
    // FET_Control, REG12_Control
    TX_Reg[2] = data & 0xff;
    IIC1_write_n_bytes(0x3E, TX_Reg, 3);
    Delay_us(1000);
    TX_Buffer[0] = Checksum(TX_Reg, 3);
    TX_Buffer[1] = 0x05; // combined length of registers address and data
    IIC1_write_n_bytes(0x60, TX_Buffer, 2);
    Delay_us(1000);
  } else if (type == W2) { // write data with 2 bytes
    // CB_Active_Cells, CB_SET_LVL
    TX_Reg[2] = data & 0xff;
    TX_Reg[3] = (data >> 8) & 0xff;
    IIC1_write_n_bytes(0x3E, TX_Reg, 4);
    Delay_us(1000);
    TX_Buffer[0] = Checksum(TX_Reg, 4);
    TX_Buffer[1] = 0x06; // combined length of registers address and data
    IIC1_write_n_bytes(0x60, TX_Buffer, 2);
    Delay_us(1000);
  }
}

static bool WriteSetting(const BQ769x2_InitSetting *setting) {
  uint8_t data[] = {(uint8_t)setting->address, (uint8_t)(setting->address >> 8),
                    (uint8_t)setting->value, (uint8_t)(setting->value >> 8)};
  if (setting->length != 1 && setting->length != 2)
    return false;
  const uint8_t len = 2 + setting->length;
  const uint8_t commit[] = {Checksum(data, len), (uint8_t)(len + 2)};
  if (IIC1_write_n_bytes(0x3E, data, len) != 0)
    return false;
  Delay_ms(2);
  if (IIC1_write_n_bytes(0x60, commit, 2) != 0)
    return false;
  Delay_ms(2);
  return true;
}

void BQ769x2_OpenDSG(void) // 打开放电MOS管（清除DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask & ~0x01);
}

void BQ769x2_CloseDSG(void) // 关闭放电MOS管（置位DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x01);
}

bool BQ769x2_OpenCHG(void) // 仅解除主机关断；是否导通由芯片保护逻辑决定
{
  return BQ769x2_SetFETState(s_FET_off_mask & ~0x04);
}

void BQ769x2_CloseCHG(void) // 关闭充电MOS管（置位CHG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x04);
}

bool BQ769x2_Init(void) {
  uint16_t battery;
  if (!CommandSubcommands(SET_CFGUPDATE))
    return false;
  Delay_ms(100U);
  if (BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK ||
      !(battery & 1U)) {
    debug_printf("[CHG] CFGUPDATE entry not confirmed\r\n");
    return false;
  }

  for (size_t i = 0; i < sizeof(init_settings) / sizeof(init_settings[0]);
       ++i) {
    const BQ769x2_InitSetting *setting = &init_settings[i];
    if (!WriteSetting(setting)) {
      debug_printf("[CHG] config write failed: 0x%04X\r\n",
                   (unsigned)setting->address);
      return false;
    }
  }

  if (!CommandSubcommands(EXIT_CFGUPDATE))
    return false;
  Delay_ms(100U);
  if (BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK ||
      (battery & 1U)) {
    debug_printf("[CHG] CFGUPDATE exit not confirmed\r\n");
    return false;
  }
  debug_printf("[CHG] BatteryStatus=0x%04X\r\n", (unsigned)battery);
  return true;
}
