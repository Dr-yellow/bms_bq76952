//  BQ76952EVM demo code for STM32 NUCLEO-F103RB + BQ76952EVM 
//
//  Connection description: The I2C SCL and SDA pins are the only pin connections required between the
//  NUCLEO board and the BQ76952EVM for this demo code. Also a ground connection should be made between the 2 boards.
//  The ALERT, RST_SHUT, and DFETOFF pins are also configured on the MCU and can be used as shown.
//
//                                     /|\ /||
//                   STM32             5k |
//                 -----------------    |  5k
//                |             PB8 |---+---|-- I2C Clock (SCL)
//                |                 |       |
//                |		        PB9 |-------+-- I2C Data (SDA)
//                |                 |
//     DFETOFF ---| PA8             |
//                |                 |
//   RST_SHUT  ---| PA9        		|--- Green LED
//                |                 |
//      ALERT  ---|	PA10            |
//                |                 |

#include "bq76952_Init.h"
#include "bq76952.h"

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
#define DEV_ADDR                                                               \
  0x10 // BQ769x2 address is 0x10 including R/W bit or 0x8 as 7-bit address

uint8_t RX_data[2] = {
    0x00, 0x00}; // used in several functions to store data read from BQ769x2
uint8_t RX_32Byte[32] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
// used in Subcommands read function
// Global Variables for cell voltages, temperatures, Stack voltage, PACK Pin
// voltage, LD Pin voltage, CC2 current
uint16_t CellVoltage[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint16_t Stack_Voltage = 0x00;
uint16_t Pack_Voltage = 0x00;
uint16_t LD_Voltage = 0x00;
uint16_t Pack_Current = 0x00;

uint8_t value_SafetyStatusA; // Safety Status Register A
uint8_t value_SafetyStatusB; // Safety Status Register B
uint8_t value_SafetyStatusC; // Safety Status Register C
uint8_t value_PFStatusA;     // Permanent Fail Status Register A
uint8_t value_PFStatusB;     // Permanent Fail Status Register B
uint8_t value_PFStatusC;     // Permanent Fail Status Register C
uint8_t FET_Status;      // FET Status register contents  - Shows states of FETs
uint16_t CB_ActiveCells; // Cell Balancing Active Cells

uint8_t UV_Fault = 0;             // under-voltage fault state
uint8_t OV_Fault = 0;             // over-voltage fault state
uint8_t SCD_Fault = 0;            // short-circuit fault state
uint8_t OCD_Fault = 0;            // over-current fault state
uint8_t ProtectionsTriggered = 0; // Set to 1 if any protection triggers

uint8_t LD_ON = 0; // Load Detect status bit
uint8_t DSG = 0;   // discharge FET state
uint8_t CHG = 0;   // charge FET state
uint8_t PCHG = 0;  // pre-charge FET state
uint8_t PDSG = 0;  // pre-discharge FET state

uint16_t AlarmBits = 0x00;
float Temperature[3] = {0, 0, 0};

uint32_t AccumulatedCharge_Int;  // in BQ769x2_READPASSQ func
uint32_t AccumulatedCharge_Frac; // in BQ769x2_READPASSQ func
uint32_t AccumulatedCharge_Time; // in BQ769x2_READPASSQ func

int Batteryval[50] = {0};
unsigned char shang[500] = {0xAA, 0x01};
unsigned char shang1[50] = {0xAA, 0x02};
unsigned char shang2[50] = {0xAA, 0x03};
unsigned char shang3[50] = {0xAA, 0x04};
unsigned char shang4[50] = {0x55, 0x58}; // MOS状态数据包头

unsigned char can_buf1[8] = {0xAA, 0x01};
unsigned char can_buf2[8] = {0xAA, 0x02};
unsigned char can_buf3[8] = {0xAA, 0x03};
unsigned char can_buf4[8] = {0xAA, 0x04};
unsigned char can_buf5[8] = {0xAA, 0x05};
unsigned char can_buf6[8] = {0xAA, 0x06};
unsigned char can_buf7[8] = {0xAA, 0x07};


  // 按表中顺序写入 RAM，长度单位为字节。
  static const struct {
    uint16_t address;
    uint16_t value;
    uint8_t length;
  } settings[] = {
      {PowerConfig, 0x2D80, 2},           // 深度睡眠时保持 LDO 供电
      {REG0Config, 0x01, 1},              // 启用 REG0
      {REG12Config, 0x0D, 1},             // REG1 输出 3.3 V

      {DFETOFFPinConfig, 0x42, 1},        // 同时控制 CHG 和 DSG
      {ALERTPinConfig, 0x2A, 1},          // 高电平有效
      {TS1Config, 0x07, 1},               // 电芯温度
      {TS3Config, 0x0F, 1},               // FET 温度
      {HDQPinConfig, 0x00, 1},            // 未接热敏电阻

      {VCellMode, 0x0007, 2},             // 仅启用 VC1～VC3，避免空通道触发欠压
      {EnabledProtectionsA, 0xBC, 1},     // SCD、OCD1、OCC、COV、CUV
      {EnabledProtectionsB, 0xF7, 1},     // FET、芯片及充放电温度保护
      {DefaultAlarmMask, 0xF882, 2},      // 增加 FullScan 和 ADScan 告警
      {BalancingConfiguration, 0x03, 1},  // 静置或充电时自动均衡

      {CHGFETProtectionsA, 0x98, 1},
      {CHGFETProtectionsB, 0xD5, 1},
      {DSGFETProtectionsA, 0xE4, 1},
      {DSGFETProtectionsB, 0xE6, 1},
      {OCCThreshold, 0x05, 1},            // 充电过流 10 mV
      {OCD1Threshold, 0x0A, 1},           // 放电过流 20 mV
      {SCDThreshold, 0x05, 1},            // 短路 100 mV
      {SCDDelay, 0x03, 1},                // 短路延时 30 us
      {SCDLLatchLimit, 0x01, 1},          // 短路锁存后移除负载恢复

  };

// Calculates the checksum when writing to a RAM register. The checksum is the
// inverse of the sum of the bytes.
unsigned char Checksum(unsigned char *ptr, unsigned char len) {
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

/** @brief 提交 0x0097 禁止位，仅在两次写入成功后更新缓存。 */
bool BQ769x2_SetFETState(uint8_t off_mask) {
  uint8_t TX_Reg[3];
  uint8_t TX_Buffer[2];
  off_mask &= 0x0F;
  TX_Reg[0] = 0x97; // FET_CONTROL 子命令
  TX_Reg[1] = 0x00;
  TX_Reg[2] = off_mask; // 整字节写入（写0=释放强制关闭）
  if (IIC1_write_n_bytes(0x3E, TX_Reg, 3) != 0U) return false;
  Delay_us(1000);
  TX_Buffer[0] = Checksum(TX_Reg, 3);
  TX_Buffer[1] = 0x05; // 地址2字节+数据1字节+校验/长度2字节=5
  if (IIC1_write_n_bytes(0x60, TX_Buffer, 2) != 0U) return false;
  Delay_us(1000);
  s_FET_off_mask = off_mask;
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

  if (type == R) { // read
    IIC1_write_n_bytes(0x3E, TX_Reg, 2);
    Delay_us(2000);
    // I2C_ReadReg(0x40, RX_32Byte, 32); // RX_32Byte is a global variable
    I2C1_ReadByte(RX_32Byte, 32, 0x40,
                  DEV_ADDR); // RX_32Byte is a global variable
  } else if (type == W) {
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

static bool WriteVerified(uint16_t address, uint16_t value, uint8_t size) {
  uint8_t data[] = {address, address >> 8, value, value >> 8};
  uint8_t commit[] = {Checksum(data, size + 2U), size + 4U};
  if (IIC1_write_n_bytes(0x3E, data, size + 2U) != 0U) return false;
  Delay_ms(2);
  if (IIC1_write_n_bytes(0x60, commit, 2U) != 0U) return false;
  Delay_ms(5);
  return BQ769x2_ReadRegister(address, size) == value;
}

static bool WaitConfigMode(bool enabled) {
  for (unsigned i = 0; i < 20; ++i) {
    uint16_t status;
    if (BQ76952_ReadWord(BatteryStatus, &status) == BQ_STATUS_OK &&
        ((status & 1U) != 0U) == enabled) return true;
    Delay_ms(10);
  }
  return false;
}

bool BQ769x2_Init(uint8_t cuv, uint8_t cov) {
  if (!CommandSubcommands(SET_CFGUPDATE) || !WaitConfigMode(true)) return false;
  // 写入失败时不提交部分配置。由上层保持 BOTHOFF，下次启动先复位。
  for (unsigned i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
    if (!WriteVerified(settings[i].address, settings[i].value, settings[i].length)) {
      debug_printf("Config failed: 0x%04X\r\n", settings[i].address);
      return false;
    }
  }
  if (!WriteVerified(CUVThreshold, cuv, 1) ||
      !WriteVerified(COVThreshold, cov, 1)) return false;
  return CommandSubcommands(EXIT_CFGUPDATE) && WaitConfigMode(false);
}

uint8_t BQ769x2_GetFET_EN(void) {
  uint32_t status = BQ769x2_ReadRegister(MANUFACTURINGSTATUS, 2);
  return status == UINT32_MAX ? 0xFFU : (status >> 4) & 1U;
}
