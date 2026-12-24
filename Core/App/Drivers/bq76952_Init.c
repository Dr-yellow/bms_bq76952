#include "bq76952_Init.h"
#include "bq76952_wakeup.h"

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

unsigned char Checksum(unsigned char *ptr, unsigned char len)
// Calculates the checksum when writing to a RAM register. The checksum is the
// inverse of the sum of the bytes.
{
  unsigned char i;
  unsigned char checksum = 0;

  for (i = 0; i < len; i++)
    checksum += ptr[i];

  checksum = 0xff & ~checksum;

  return (checksum);
}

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

static void BQ769x2_SetFETState(uint8_t off_mask) {
  uint8_t TX_Reg[3];
  uint8_t TX_Buffer[2];
  s_FET_off_mask = off_mask & 0x0F;
  TX_Reg[0] = 0x97; // FET_CONTROL 子命令
  TX_Reg[1] = 0x00;
  TX_Reg[2] = s_FET_off_mask; // 整字节写入（写0=释放强制关闭）
  IIC1_write_n_bytes(0x3E, TX_Reg, 3);
  Delay_us(10U);
  TX_Buffer[0] = Checksum(TX_Reg, 3);
  TX_Buffer[1] = 0x05; // 地址2字节+数据1字节+校验/长度2字节=5
  IIC1_write_n_bytes(0x60, TX_Buffer, 2);
  Delay_us(1000);
}

void BQ769x2_OpenDSG(void) // 打开放电MOS管（清除DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask & ~0x01);
}

void BQ769x2_CloseDSG(void) // 关闭放电MOS管（置位DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x01);
}

void BQ769x2_OpenCHG(void) // 打开充电MOS管（清除CHG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask & ~0x04);
}

void BQ769x2_CloseCHG(void) // 关闭充电MOS管（置位CHG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x04);
}

// 发送子命令 (子命令是 16 位,形参必须用 uint16_t,否则高字节被截断)。
// 失败时恢复总线 + 唤醒芯片, 最多重试 3 次; 返回 0=成功。
void CommandSubcommands(uint16_t command) {
  uint8_t TX_Reg[2] = {0x00, 0x00};
  uint8_t ret_1;
  uint8_t attempt;

  // TX_Reg in little endian format
  TX_Reg[0] = command & 0xff;
  TX_Reg[1] = (command >> 8) & 0xff;

  for (attempt = 0U; attempt < 3U; attempt++) {
    ret_1 = IIC1_write_n_bytes(0x3E, TX_Reg, 2);
    if (ret_1 == 0U) {
      break;
    }
    debug_printf("[SUB] 0x%04X fail=%d (try %u), recover bus & wake\r\n",
                 (unsigned)command, ret_1, attempt + 1U);
    BQ_I2C_RecoverBus();
    (void)BQ76952_Wakeup();
    Delay_ms(50U);
  }
  debug_printf("ret_1=%d (cmd=0x%04X)\r\n", ret_1, (unsigned)command);
  Delay_ms(50U);

  if (ret_1 != 0U) {
    debug_printf("[INIT] 0x%04x FAILED - 后面的寄存器写入不会生效!\r\n",
                 command);
  }
}

// 写 RAM 寄存器的一个阶段 (写 0x3E 或 0x60): 失败时恢复总线 + 唤醒, 重试 3 次。
static uint8_t BQ769x2_WritePhase(uint8_t cmd, const uint8_t *data, uint8_t len,
                                  uint16_t reg_addr, uint8_t phase) {
  uint8_t ret;
  uint8_t attempt;
  for (attempt = 0U; attempt < 3U; attempt++) {
    ret = IIC1_write_n_bytes(cmd, data, len);
    if (ret == 0U) {
      return 0U;
    }
    debug_printf(
        "[REG] 0x%04X phase%u fail=%d (try %u), recover bus & wake\r\n",
        (unsigned)reg_addr, phase, ret, attempt + 1U);
    BQ_I2C_RecoverBus();
    (void)BQ76952_Wakeup();
    Delay_ms(50U);
  }
  debug_printf("[REG] 0x%04X phase%u GIVE UP ret=%d\r\n", (unsigned)reg_addr,
               phase, ret);
  return ret;
}
// 写入寄存器 (必须先进入 CONFIG_UPDATE 模式)。返回 0=成功, 非 0=失败码。
uint8_t BQ769x2_SetRegister(uint16_t reg_addr, uint32_t reg_data,
                            uint8_t datalen) {
  uint8_t TX_Buffer[2] = {0x00, 0x00};
  uint8_t TX_RegData[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  uint8_t ret;
  uint8_t addr_len;

  // TX_RegData in little endian format
  TX_RegData[0] = reg_addr & 0xff;
  TX_RegData[1] = (reg_addr >> 8) & 0xff;
  TX_RegData[2] = reg_data & 0xff; // 1st byte of data

  switch (datalen) {
  case 1:
    addr_len = 3U;
    break;
  case 2:
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    addr_len = 4U;
    break;
  case 4:
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    TX_RegData[4] = (reg_data >> 16) & 0xff;
    TX_RegData[5] = (reg_data >> 24) & 0xff;
    addr_len = 6U;
    break;
  default:
    debug_printf("[REG] 0x%04X bad datalen=%u\r\n", (unsigned)reg_addr,
                 datalen);
    return 4U;
  }

  // phase1: 写 寄存器地址 + 数据 到 0x3E
  ret = BQ769x2_WritePhase(0x3E, TX_RegData, addr_len, reg_addr, 1U);
  if (ret != 0U) {
    return ret; // phase1 失败就不再发 phase2
  }
  Delay_ms(2U);

  // phase2: 写 校验和 + 长度 到 0x60, 触发真正写入
  TX_Buffer[0] = Checksum(TX_RegData, addr_len);
  TX_Buffer[1] = (uint8_t)(addr_len + 2U); // 含器件地址 + 命令地址 2 字节
  ret = BQ769x2_WritePhase(0x60, TX_Buffer, 2U, reg_addr, 2U);
  return ret;
}

// 等待 RESET 后芯片重新上线并完成初始化 (INITCOMP = AlarmRawStatus bit9)。
// RESET 期间 BQ76952 的 I2C 不应答地址,盲延时不可靠,必须轮询。
static uint8_t BQ769x2_WaitReadyAfterReset(uint32_t timeout_ms) {
  uint16_t alarm = 0U;
  uint32_t elapsed = 0U;
  const uint32_t step_ms = 100U;
  while (elapsed < timeout_ms) {
    if (BQ76952_ReadWord(AlarmRawStatus, &alarm) == BQ_STATUS_OK) {
      if ((alarm & (1U << 9)) != 0U) {
        debug_printf("[INIT] INITCOMP set, AlarmRaw=0x%04X after %lu ms\r\n",
                     alarm, (unsigned long)elapsed);
        return 1U;
      }
    }
    Delay_ms(step_ms);
    elapsed += step_ms;
  }
  debug_printf("[INIT] TIMEOUT INITCOMP, last AlarmRaw=0x%04X\r\n", alarm);
  return 0U;
}

void BQ769x2_Init() {

  // RESET 让芯片数字核复位重启,I2C 在重启窗口内不应答地址。
  // 必须轮询 INITCOMP 确认芯片就绪,否则下一条 SET_CFGUPDATE 会报
  // "Device Address NACK" (ret_1=1)。
  if (BQ769x2_WaitReadyAfterReset(5000U) == 0U) {
    debug_printf("[INIT] chip offline after RESET, re-wake and retry\r\n");
    (void)BQ76952_Wakeup();
    (void)BQ769x2_WaitReadyAfterReset(3000U);
  }

  CommandSubcommands(SET_CFGUPDATE);
  Delay_ms(1000);

  // Setting the DSLP_LDO bit allows the LDOs to remain active when the device
  // goes into Deep Sleep mode Set wake speed bits to 00 for best performance
  BQ769x2_SetRegister(PowerConfig, 0x2D80, 2);
  Delay_ms(1000);

  // 'REG0 Config' - set REG0_EN bit to enable pre-regulator
  BQ769x2_SetRegister(REG0Config, 0x01, 1);
  Delay_ms(1000);

  // 'REG12 Config' - Enable REG1 with 3.3V output (0x0D for 3.3V, 0x0F for
  // 5V)
  BQ769x2_SetRegister(REG12Config, 0x0D, 1);
  Delay_ms(1000);

  // Set DFETOFF pin to control BOTH CHG and DSG FET - 0x92FB = 0x42 (set to
  // 0x00 to disable)
  BQ769x2_SetRegister(DFETOFFPinConfig, 0x42, 1);
  Delay_ms(1000);

  // Set up ALERT Pin - 0x92FC = 0x2A
  // This configures the ALERT pin to drive high (REG1 voltage) when enabled.
  // The ALERT pin can be used as an interrupt to the MCU when a protection
  // has triggered or new measurements are available
  BQ769x2_SetRegister(ALERTPinConfig, 0x2A, 1);
  Delay_ms(1000);

  // Set TS1 to measure Cell Temperature - 0x92FD = 0x07
  BQ769x2_SetRegister(TS1Config, 0x07, 1);
  Delay_ms(1000);

  // Set TS3 to measure FET Temperature - 0x92FF = 0x0F
  BQ769x2_SetRegister(TS3Config, 0x0F, 1);
  Delay_ms(1000);

  // Set HDQ to measure Cell Temperature - 0x9300 = 0x07
  BQ769x2_SetRegister(HDQPinConfig, 0x00, 1);
  // No thermistor installed on EVM HDQ pin, so set to 0x00
  Delay_ms(1000);

  // 'VCell Mode' - 0x9304; each bit enables that cell input for protection.
  // 0x0000 = all 16 cells enabled. For a 3-cell pack only cells 1..3 may be
  // enabled, otherwise the unused inputs (4..16) trip CUV/COV and the FETs
  // are held off.
  BQ769x2_SetRegister(VCellMode, 0x0007, 2);
  Delay_ms(1000);

  // Enable protections in 'Enabled Protections A' 0x9261 = 0xBC
  // Enables SCD (short-circuit), OCD1 (over-current in discharge), OCC
  // (over-current in charge), COV (over-voltage), CUV (under-voltage)
  BQ769x2_SetRegister(EnabledProtectionsA, 0xBC, 1);
  Delay_ms(1000);

  // Enable all protections in 'Enabled Protections B' 0x9262 = 0xF7
  // Enables OTF (over-temperature FET), OTINT (internal over-temperature),
  // OTD (over-temperature in discharge), OTC (over-temperature in charge),
  // UTINT (internal under-temperature), UTD (under-temperature in discharge),
  // UTC (under-temperature in charge)
  BQ769x2_SetRegister(EnabledProtectionsB, 0xF7, 1);
  Delay_ms(1000);

  // 'Default Alarm Mask' - 0x..82 Enables the FullScan and ADScan bits,
  // default value = 0xF800
  BQ769x2_SetRegister(DefaultAlarmMask, 0xF882, 2);
  Delay_ms(1000);

  // Set up Cell Balancing Configuration - 0x9335 = 0x03   -  Automated
  // balancing while in Relax or Charge modes Also see "Cell Balancing with
  // BQ769x2 Battery Monitors" document on ti.com
  BQ769x2_SetRegister(BalancingConfiguration, 0x03, 1);
  Delay_ms(1000);

  // Set up CUV (under-voltage) Threshold - 0x9275 = 0x31 (2479 mV)
  // CUV Threshold is this value multiplied by 50.6mV
  BQ769x2_SetRegister(CUVThreshold, 0x31, 1);
  Delay_ms(1000);

  // Set up COV (over-voltage) Threshold - 0x9278 = 0x55 (4301 mV)
  // COV Threshold is this value multiplied by 50.6mV
  BQ769x2_SetRegister(COVThreshold, 0x55, 1);
  Delay_ms(1000);

  // Set up OCC (over-current in charge) Threshold - 0x9280 = 0x05 (10 mV =
  // 10A across 1mOhm sense resistor) Units in 2mV
  BQ769x2_SetRegister(OCCThreshold, 0x05, 1);
  Delay_ms(1000);

  // Set up OCD1 Threshold - 0x9282 = 0x0A (20 mV = 20A across 1mOhm sense
  // resistor) units of 2mV
  BQ769x2_SetRegister(OCD1Threshold, 0x0A, 1);
  Delay_ms(1000);

  // Set up SCD Threshold - 0x9286 = 0x05 (100 mV = 100A across 1mOhm sense
  // resistor)  0x05=100mV
  BQ769x2_SetRegister(SCDThreshold, 0x05, 1);
  Delay_ms(1000);

  // Set up SCD Delay - 0x9287 = 0x03 (30 us) Enabled with a delay of (value -
  // 1) * 15 µs; min value of 1
  BQ769x2_SetRegister(SCDDelay, 0x03, 1);
  Delay_ms(1000);

  // Set up SCDL Latch Limit to 1 to set SCD recovery only with load removal
  // 0x9295 = 0x01 If this is not set, then SCD will recover based on time
  // (SCD Recovery Time parameter).
  BQ769x2_SetRegister(SCDLLatchLimit, 0x01, 1);
  Delay_ms(1000);

  // 'Mfg Status Init' - 0x9343 = 0x0001
  // bit0(FET_EN)=1：每次 RESET 后 FET
  // 直接进入正常控制，避免FET测试模式(MOS关闭)
  BQ769x2_SetRegister(MfgStatusInit, 0x0001, 1);
  Delay_ms(1000);

  // Exit CONFIGUPDATE mode  - Subcommand 0x0092
  CommandSubcommands(EXIT_CFGUPDATE);
  Delay_ms(1000);

  // 读回验证: I2C ACK 不等于真的写进去了。读几个关键寄存器确认配置生效。
  // RAM 寄存器随时可读, 退出 CONFIG_UPDATE 后仍能读。
  {
    uint32_t r;
    r = BQ769x2_ReadRegister(EnabledProtectionsA, 1);
    debug_printf(
        "[VERIFY] EnabledProtectionsA(0x9261)=0x%02lX (expect 0xBC)\r\n",
        (unsigned long)r);
    r = BQ769x2_ReadRegister(VCellMode, 2);
    debug_printf("[VERIFY] VCellMode(0x9304)=0x%04lX (expect 0x0007)\r\n",
                 (unsigned long)r);
    r = BQ769x2_ReadRegister(COVThreshold, 1);
    debug_printf("[VERIFY] COVThreshold(0x9278)=0x%02lX (expect 0x55)\r\n",
                 (unsigned long)r);
    r = BQ769x2_ReadRegister(CUVThreshold, 1);
    debug_printf("[VERIFY] CUVThreshold(0x9275)=0x%02lX (expect 0x31)\r\n",
                 (unsigned long)r);
  }
}