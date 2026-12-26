#include "bq76952_Init.h"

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

static void BQ769x2_SetFETState(uint8_t off_mask) {
  uint8_t TX_Reg[3];
  uint8_t TX_Buffer[2];
  s_FET_off_mask = off_mask & 0x0F;
  TX_Reg[0] = 0x97; // FET_CONTROL 子命令
  TX_Reg[1] = 0x00;
  TX_Reg[2] = s_FET_off_mask; // 整字节写入（写0=释放强制关闭）
  IIC1_write_n_bytes(0x3E, TX_Reg, 3);
  Delay_us(1000);
  TX_Buffer[0] = Checksum(TX_Reg, 3);
  TX_Buffer[1] = 0x05; // 地址2字节+数据1字节+校验/长度2字节=5
  IIC1_write_n_bytes(0x60, TX_Buffer, 2);
  Delay_us(1000);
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

void BQ769x2_SetRegister(uint16_t reg_addr, uint32_t reg_data,
                         uint8_t datalen) {
  uint8_t TX_Buffer[2] = {0x00, 0x00};
  uint8_t TX_RegData[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

  // TX_RegData in little endian format
  TX_RegData[0] = reg_addr & 0xff;
  TX_RegData[1] = (reg_addr >> 8) & 0xff;
  TX_RegData[2] = reg_data & 0xff; // 1st byte of data

  switch (datalen) {
  case 1: // 1 byte datalength
    IIC1_write_n_bytes(0x3E, TX_RegData, 3);
    Delay_us(2000);
    TX_Buffer[0] = Checksum(TX_RegData, 3);
    TX_Buffer[1] = 0x05; // combined length of register address and data
    IIC1_write_n_bytes(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_us(2000);
    break;
  case 2: // 2 byte datalength
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    IIC1_write_n_bytes(0x3E, TX_RegData, 4);
    Delay_us(2000);
    TX_Buffer[0] = Checksum(TX_RegData, 4);
    TX_Buffer[1] = 0x06; // combined length of register address and data
    IIC1_write_n_bytes(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_us(2000);
    break;
  case 4: // 4 byte datalength, Only used for CCGain and Capacity Gain
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    TX_RegData[4] = (reg_data >> 16) & 0xff;
    TX_RegData[5] = (reg_data >> 24) & 0xff;
    IIC1_write_n_bytes(0x3E, TX_RegData, 6);
    Delay_us(2000);
    TX_Buffer[0] = Checksum(TX_RegData, 6);
    TX_Buffer[1] = 0x08; // combined length of register address and data
    IIC1_write_n_bytes(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_us(2000);
    break;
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
void BQ769x2_Init() {
  // Configures all parameters in device RAM

  // Enter CONFIGUPDATE mode (Subcommand 0x0090) - It is required to be in
  // CONFIG_UPDATE mode to program the device RAM settings See TRM for full
  // description of CONFIG_UPDATE mode
  CommandSubcommands(SET_CFGUPDATE);
  Delay_ms(100);

  // After entering CONFIG_UPDATE mode, RAM registers can be programmed. When
  // programming RAM, checksum and length must also be programmed for the change
  // to take effect. All of the RAM registers are described in detail in the
  // BQ769x2 TRM. An easier way to find the descriptions is in the BQStudio Data
  // Memory screen. When you move the mouse over the register name, a full
  // description of the register and the bits will pop up on the screen.

  // 'Power Config' - 0x9234 = 0x2D80
  // Setting the DSLP_LDO bit allows the LDOs to remain active when the device
  // goes into Deep Sleep mode Set wake speed bits to 00 for best performance
  BQ769x2_SetRegister(PowerConfig, 0x2D80, 2);
  Delay_ms(100);

  // 'REG0 Config' - set REG0_EN bit to enable pre-regulator
  BQ769x2_SetRegister(REG0Config, 0x01, 1);
  Delay_ms(100);

  // 'REG12 Config' - Enable REG1 with 3.3V output (0x0D for 3.3V, 0x0F for 5V)
  BQ769x2_SetRegister(REG12Config, 0x0D, 1);
  Delay_ms(100);

  // Set DFETOFF pin to control BOTH CHG and DSG FET - 0x92FB = 0x42 (set to
  // 0x00 to disable)
  BQ769x2_SetRegister(DFETOFFPinConfig, 0x42, 1);
  Delay_ms(100);

  // Set up ALERT Pin - 0x92FC = 0x2A
  // This configures the ALERT pin to drive high (REG1 voltage) when enabled.
  // The ALERT pin can be used as an interrupt to the MCU when a protection has
  // triggered or new measurements are available
  BQ769x2_SetRegister(ALERTPinConfig, 0x2A, 1);
  Delay_ms(100);

  // Set TS1 to measure Cell Temperature - 0x92FD = 0x07
  BQ769x2_SetRegister(TS1Config, 0x07, 1);
  Delay_ms(100);

  // Set TS3 to measure FET Temperature - 0x92FF = 0x0F
  BQ769x2_SetRegister(TS3Config, 0x0F, 1);
  Delay_ms(100);

  // Set HDQ to measure Cell Temperature - 0x9300 = 0x07
  BQ769x2_SetRegister(
      HDQPinConfig, 0x00,
      1); // No thermistor installed on EVM HDQ pin, so set to 0x00
  Delay_ms(100);

  // 'VCell Mode' - 0x9304; each bit enables that cell input for protection.
  // 0x0000 = all 16 cells enabled. For a 3-cell pack only cells 1..3 may be
  // enabled, otherwise the unused inputs (4..16) trip CUV/COV and the FETs are
  // held off.
  BQ769x2_SetRegister(VCellMode, 0x0007, 2);
  Delay_ms(100);

  // Enable protections in 'Enabled Protections A' 0x9261 = 0xBC
  // Enables SCD (short-circuit), OCD1 (over-current in discharge), OCC
  // (over-current in charge), COV (over-voltage), CUV (under-voltage)
  BQ769x2_SetRegister(EnabledProtectionsA, 0xBC, 1);
  Delay_ms(100);

  // Enable all protections in 'Enabled Protections B' 0x9262 = 0xF7
  // Enables OTF (over-temperature FET), OTINT (internal over-temperature), OTD
  // (over-temperature in discharge), OTC (over-temperature in charge), UTINT
  // (internal under-temperature), UTD (under-temperature in discharge), UTC
  // (under-temperature in charge)
  BQ769x2_SetRegister(EnabledProtectionsB, 0xF7, 1);
  Delay_ms(100);

  // 'Default Alarm Mask' - 0x..82 Enables the FullScan and ADScan bits, default
  // value = 0xF800
  BQ769x2_SetRegister(DefaultAlarmMask, 0xF882, 2);
  Delay_ms(100);

  // Set up Cell Balancing Configuration - 0x9335 = 0x03   -  Automated
  // balancing while in Relax or Charge modes Also see "Cell Balancing with
  // BQ769x2 Battery Monitors" document on ti.com
  BQ769x2_SetRegister(BalancingConfiguration, 0x03, 1);
  Delay_ms(100);

  // Set up CUV (under-voltage) Threshold - 0x9275 = 0x31 (2479 mV)
  // CUV Threshold is this value multiplied by 50.6mV
  BQ769x2_SetRegister(CUVThreshold, 0x31, 1);
  Delay_ms(100);

  // Set up COV (over-voltage) Threshold - 0x9278 = 0x55 (4301 mV)
  // COV Threshold is this value multiplied by 50.6mV
  BQ769x2_SetRegister(COVThreshold, 0x55, 1);
  Delay_ms(100);

  // Set up OCC (over-current in charge) Threshold - 0x9280 = 0x05 (10 mV = 10A
  // across 1mOhm sense resistor) Units in 2mV
  BQ769x2_SetRegister(OCCThreshold, 0x05, 1);
  Delay_ms(100);

  // Set up OCD1 Threshold - 0x9282 = 0x0A (20 mV = 20A across 1mOhm sense
  // resistor) units of 2mV
  BQ769x2_SetRegister(OCD1Threshold, 0x0A, 1);
  Delay_ms(100);

  // Set up SCD Threshold - 0x9286 = 0x05 (100 mV = 100A across 1mOhm sense
  // resistor)  0x05=100mV
  BQ769x2_SetRegister(SCDThreshold, 0x05, 1);
  Delay_ms(100);

  // Set up SCD Delay - 0x9287 = 0x03 (30 us) Enabled with a delay of (value -
  // 1) * 15 µs; min value of 1
  BQ769x2_SetRegister(SCDDelay, 0x03, 1);
  Delay_ms(100);

  // Set up SCDL Latch Limit to 1 to set SCD recovery only with load removal
  // 0x9295 = 0x01 If this is not set, then SCD will recover based on time (SCD
  // Recovery Time parameter).
  BQ769x2_SetRegister(SCDLLatchLimit, 0x01, 1);
  Delay_ms(100);

  // 'Mfg Status Init' - 0x9343 = 0x0001
  // bit0(FET_EN)=1：每次 RESET 后 FET
  // 直接进入正常控制，避免FET测试模式(MOS关闭)
  BQ769x2_SetRegister(MfgStatusInit, 0x0001, 1);
  Delay_ms(100);

  // Exit CONFIGUPDATE mode  - Subcommand 0x0092
  CommandSubcommands(EXIT_CFGUPDATE);
  Delay_ms(100);
}

// 读取 FET_EN 的函数
uint8_t BQ769x2_GetFET_EN(void) {
  uint16_t status;

  Subcommands(MANUFACTURINGSTATUS, 0x00, R);

  status = ((uint16_t)RX_32Byte[1] << 8) | RX_32Byte[0];

  return (status >> 4) & 0x01;
}