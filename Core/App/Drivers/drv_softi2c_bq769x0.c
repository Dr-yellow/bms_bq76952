#include "drv_softi2c_bq769x0.h"

#include "Com_debug.h"
#include "delay.h"

#include "i2c1.h"
#include "main.h"
#include <stdint.h>

#define CRC_Mode 0 // 0 for disabled, 1 for enabled

#define DEV_ADDR                                                               \
  0x10 // BQ769x2 address is 0x10 including R/W bit or 0x8 as 7-bit address
#define CRC_Mode 0 // 0 for disabled, 1 for enabled
#define MAX_BUFFER_SIZE 10
#define R 0  // Read; Used in DirectCommands and Subcommands functions
#define W 1  // Write; Used in DirectCommands and Subcommands functions
#define W2 2 // Write data with two bytes; Used in Subcommands function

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

typedef enum
{
    BQ_OK = 0,
    BQ_ERR_PARAM,
    BQ_ERR_START,
    BQ_ERR_ADDR_NACK,
    BQ_ERR_REG_NACK,
    BQ_ERR_DATA_NACK,
    BQ_ERR_TIMEOUT,
    BQ_ERR_CRC
} BQ_Status_t;
void BQ769x2_Init();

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

/********************************** write and read *
 * ****************************************/

uint8_t I2C_WriteReg(uint8_t reg_addr, uint8_t *reg_data, uint8_t count) {
#if CRC_Mode
  {
    uint8_t crc_count = 0;
    crc_count = count * 2;
    uint8_t crc1stByteBuffer[3] = {0x10, reg_addr, reg_data[0]};
    unsigned int j;
    unsigned int i;
    uint8_t temp_crc_buffer[3];
    uint8_t TX_Buffer[MAX_BUFFER_SIZE] = {0x00, 0x00, 0x00, 0x00, 0x00,
                                          0x00, 0x00, 0x00, 0x00, 0x00};

    TX_Buffer[0] = reg_data[0];
    TX_Buffer[1] = CRC8(crc1stByteBuffer, 3);

    j = 2;
    for (i = 1; i < count; i++) {
      TX_Buffer[j] = reg_data[i];
      j = j + 1;
      temp_crc_buffer[0] = reg_data[i];
      TX_Buffer[j] = CRC8(temp_crc_buffer, 1);
      j = j + 1;
    }
    HAL_I2C_Mem_Write(&hi2c1, DEV_ADDR, reg_addr, 1, TX_Buffer, crc_count,
                      1000);
    return 0;
  }
#else
  return IIC1_write_n_bytes(reg_addr, reg_data, count);
#endif
}
int I2C_ReadReg(uint8_t reg_addr, uint8_t *reg_data, uint8_t count) {
  unsigned int RX_CRC_Fail =
      0; // reset to 0. If in CRC Mode and CRC fails, this will be incremented.
  uint8_t RX_Buffer[MAX_BUFFER_SIZE] = {0x00, 0x00, 0x00, 0x00, 0x00,
                                        0x00, 0x00, 0x00, 0x00, 0x00};
  // uint8_t AA;
#if CRC_Mode
  {
    uint8_t crc_count = 0;
    uint8_t ReceiveBuffer[10] = {0x00, 0x00, 0x00, 0x00, 0x00,
                                 0x00, 0x00, 0x00, 0x00, 0x00};
    crc_count = count * 2;
    unsigned int j;
    unsigned int i;
    unsigned char CRCc = 0;
    uint8_t temp_crc_buffer[3];

    HAL_I2C_Mem_Read(&hi2c1, DEV_ADDR, reg_addr, 1, ReceiveBuffer, crc_count,
                     1000);
    uint8_t crc1stByteBuffer[4] = {0x10, reg_addr, 0x11, ReceiveBuffer[0]};
    CRCc = CRC8(crc1stByteBuffer, 4);
    if (CRCc != ReceiveBuffer[1]) {
      RX_CRC_Fail += 1;
    }
    RX_Buffer[0] = ReceiveBuffer[0];

    j = 2;
    for (i = 1; i < count; i++) {
      RX_Buffer[i] = ReceiveBuffer[j];
      temp_crc_buffer[0] = ReceiveBuffer[j];
      j = j + 1;
      CRCc = CRC8(temp_crc_buffer, 1);
      if (CRCc != ReceiveBuffer[j])
        RX_CRC_Fail += 1;
      j = j + 1;
    }
    CopyArray(RX_Buffer, reg_data, crc_count);
  }
#else
  I2C1_ReadByte(reg_data, count, reg_addr, DEV_ADDR);

#endif
  return 0;
}

// For Command only Subcommands
void CommandSubcommands(uint16_t command) {

  uint8_t TX_Reg[2] = {0x00, 0x00};

  // TX_Reg in little endian format
  TX_Reg[0] = command & 0xff;
  TX_Reg[1] = (command >> 8) & 0xff;

  uint8_t ret_1 = I2C_WriteReg(0x3E, TX_Reg, 2);
  debug_printf("ret_1=%d\r\n", ret_1);
  Delay_ms(2000);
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
    I2C_WriteReg(0x3E, TX_Reg, 2);
    Delay_us(2000);
    I2C_ReadReg(0x40, RX_32Byte, 32); // RX_32Byte is a global variable
  } else if (type == W) {
    // FET_Control, REG12_Control
    TX_Reg[2] = data & 0xff;
    I2C_WriteReg(0x3E, TX_Reg, 3);
    Delay_us(1000);
    TX_Buffer[0] = Checksum(TX_Reg, 3);
    TX_Buffer[1] = 0x05; // combined length of registers address and data
    I2C_WriteReg(0x60, TX_Buffer, 2);
    Delay_us(1000);
  } else if (type == W2) { // write data with 2 bytes
    // CB_Active_Cells, CB_SET_LVL
    TX_Reg[2] = data & 0xff;
    TX_Reg[3] = (data >> 8) & 0xff;
    I2C_WriteReg(0x3E, TX_Reg, 4);
    Delay_us(1000);
    TX_Buffer[0] = Checksum(TX_Reg, 4);
    TX_Buffer[1] = 0x06; // combined length of registers address and data
    I2C_WriteReg(0x60, TX_Buffer, 2);
    Delay_us(1000);
  }
}
void DirectCommands(uint8_t command, uint16_t data, uint8_t type)
// See the TRM or the BQ76952 header file for a full list of Direct Commands
{ // type: R = read, W = write
  uint8_t TX_data[2] = {0x00, 0x00};

  // little endian format
  TX_data[0] = data & 0xff;
  TX_data[1] = (data >> 8) & 0xff;

  if (type == R) {                    // Read
    I2C_ReadReg(command, RX_data, 2); // RX_data is a global variable
    Delay_ms(2000);
  }
  if (type == W) { // write
    // Control_status, alarm_status, alarm_enable all 2 bytes long
    I2C_WriteReg(command, TX_data, 2);
    Delay_ms(2000);
  }
}
void BQ769x2_ReadFETStatus() {
  // Read FET Status to see which FETs are enabled
  DirectCommands(FETStatus, 0x00, R);
  FET_Status = (RX_data[1] * 256 + RX_data[0]);
  DSG = ((0x4 & RX_data[0]) >> 2);  // discharge FET state
  CHG = (0x1 & RX_data[0]);         // charge FET state
  PCHG = ((0x2 & RX_data[0]) >> 1); // pre-charge FET state
  PDSG = ((0x8 & RX_data[0]) >> 3); // pre-discharge FET state
  debug_printf("DSG: %x\r\n", DSG);
  debug_printf("CHG: %x\r\n", CHG);
  debug_printf("PCHG: %x\r\n", PCHG);
  debug_printf("PDSG: %x\r\n", PDSG);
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
  I2C_WriteReg(0x3E, TX_Reg, 3);
  Delay_ms(1000);
  TX_Buffer[0] = Checksum(TX_Reg, 3);
  TX_Buffer[1] = 0x05; // 地址2字节+数据1字节+校验/长度2字节=5
  I2C_WriteReg(0x60, TX_Buffer, 2);
  Delay_ms(1000);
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

void BQ769x2_PrintStatus() {
  uint16_t ms, ctrl;
  // CONTROL_STATUS(0x00): bit6=FET_TEST_MODE, bit0=SHUTDOWN
  DirectCommands(ControlStatus, 0x00, R);
  ctrl = RX_data[1] * 256 + RX_data[0];
  printf("CTRL=%04X FET_TEST=%d SHUTDOWN=%d\r\n", ctrl, (ctrl >> 6) & 1,
         ctrl & 1);
  // BATTERY_STATUS(0x12): bit5=OVERCURRENT, bit4=UV, bit3=OV, bit2=SC, bit0=DSG
  DirectCommands(BatteryStatus, 0x00, R);
  printf("BATT=%04X OC=%d UV=%d OV=%d SC=%d DSG=%d\r\n",
         RX_data[1] * 256 + RX_data[0], (RX_data[0] >> 5) & 1,
         (RX_data[0] >> 4) & 1, (RX_data[0] >> 3) & 1, (RX_data[0] >> 2) & 1,
         RX_data[0] & 1);
  // FET_STATUS(0x7F): bit0=CHG bit2=DSG
  BQ769x2_ReadFETStatus();
  // SAFETY_STATUS A/B/C - 已触发的保护
  DirectCommands(SafetyStatusA, 0x00, R);
  debug_printf("SFA=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  DirectCommands(SafetyStatusB, 0x00, R);
  debug_printf("SFB=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  DirectCommands(SafetyStatusC, 0x00, R);
  debug_printf("SFC=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  // PERMANENT FAIL A/B/C
  DirectCommands(PFStatusA, 0x00, R);
  debug_printf("PFA=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  DirectCommands(PFStatusB, 0x00, R);
  debug_printf("PFB=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  DirectCommands(PFStatusC, 0x00, R);
  debug_printf("PFC=%04X\r\n", RX_data[1] * 256 + RX_data[0]);
  // MANUFACTURING_STATUS(0x0057)
  Subcommands(MANUFACTURINGSTATUS, 0x00, R);
  ms = RX_32Byte[1] * 256 + RX_32Byte[0];
  debug_printf("MFGS=%04X BIT4=%d\r\n", ms, (ms >> 4) & 1);
  // 回读已写入的配置，确认写寄存器是否真正生效
  Subcommands(VCellMode, 0x00, R);
  debug_printf("VCellMode=%04X\r\n", RX_32Byte[1] * 256 + RX_32Byte[0]);
  Subcommands(PowerConfig, 0x00, R);
  debug_printf("PowerConfig=%04X\r\n", RX_32Byte[1] * 256 + RX_32Byte[0]);
  Subcommands(MfgStatusInit, 0x00, R);
  debug_printf("MfgStatusInit=%04X\r\n", RX_32Byte[1] * 256 + RX_32Byte[0]);
}

// 唤醒BQ芯片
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
    I2C_WriteReg(0x3E, TX_RegData, 3);
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    TX_Buffer[0] = Checksum(TX_RegData, 3);
    TX_Buffer[1] = 0x05; // combined length of register address and data
    I2C_WriteReg(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    break;
  case 2: // 2 byte datalength
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    I2C_WriteReg(0x3E, TX_RegData, 4);
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    TX_Buffer[0] = Checksum(TX_RegData, 4);
    TX_Buffer[1] = 0x06; // combined length of register address and data
    I2C_WriteReg(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    break;
  case 4: // 4 byte datalength, Only used for CCGain and Capacity Gain
    TX_RegData[3] = (reg_data >> 8) & 0xff;
    TX_RegData[4] = (reg_data >> 16) & 0xff;
    TX_RegData[5] = (reg_data >> 24) & 0xff;
    I2C_WriteReg(0x3E, TX_RegData, 6);
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    TX_Buffer[0] = Checksum(TX_RegData, 6);
    TX_Buffer[1] = 0x08; // combined length of register address and data
    I2C_WriteReg(0x60, TX_Buffer, 2); // Write the checksum and length
    Delay_ms(2000);
    // vTaskDelay(pdMS_TO_TICKS(2000));

    break;
  }
}

void BQ769x2_Init() {

  CommandSubcommands(BQ769x2_RESET);
  Delay_ms(100);

  CommandSubcommands(SET_CFGUPDATE);
  Delay_ms(100);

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

// ********************************* BQ769x2 Status and Fault Commands
// *****************************************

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
uint16_t BQ769x2_ReadCurrent()
// Reads PACK current
{
  DirectCommands(CC2Current, 0x00, R);
  return (RX_data[1] * 256 + RX_data[0]); // current is reported in mA
}
float BQ769x2_ReadTemperature(uint8_t command) {
  DirectCommands(command, 0x00, R);
  // RX_data is a global var
  return (0.1 * (float)(RX_data[1] * 256 + RX_data[0])) -
         273.15; // converts from 0.1K to Celcius
}
uint16_t BQ769x2_ReadVoltage(uint8_t command)
// This function can be used to read a specific cell voltage or stack / pack /
// LD voltage
{
  // RX_data is global var
  DirectCommands(command, 0x00, R);
  if (command >= Cell1Voltage &&
      command <= Cell16Voltage) {           // Cells 1 through 16 (0x14 to 0x32)
    return (RX_data[1] * 256 + RX_data[0]); // voltage is reported in mV
  } else {                                  // stack, Pack, LD
    return 10 * (RX_data[1] * 256 +
                 RX_data[0]); // voltage is reported in 0.01V units
  }
}

// Reads all cell voltages, Stack voltage, PACK pin voltage, and LD pin voltage
void BQ769x2_ReadAllVoltages() {
  unsigned char Cell[10];
  int x;
  int cellvoltageholder = Cell1Voltage; // Cell1Voltage is 0x14
  for (x = 0; x < 3; x++) {             // Reads all cell voltages
    CellVoltage[x] = BQ769x2_ReadVoltage(cellvoltageholder);
    cellvoltageholder = cellvoltageholder + 2;
  }

  Stack_Voltage = BQ769x2_ReadVoltage(StackVoltage);
  //	printf("Stack_Voltage: %d\r\n", Stack_Voltage);

  shang1[2] = (char)(CellVoltage[0] >> 8);
  shang1[3] = (char)(CellVoltage[0] & 0x00FF);
  shang1[4] = (char)(CellVoltage[1] >> 8);
  shang1[5] = (char)(CellVoltage[1] & 0x00FF);
  shang1[6] = (char)(CellVoltage[2] >> 8);
  shang1[7] = (char)(CellVoltage[2] & 0x00FF);
  // Cell4-Cell9 (不存在，填0)
  shang1[8] = 0x00;
  shang1[9] = 0x00;
  shang1[10] = 0x00;
  shang1[11] = 0x00;
  shang1[12] = 0x00;
  shang1[13] = 0x00;
  shang1[14] = 0x00;
  shang1[15] = 0x00;
  shang1[16] = 0x00;
  shang1[17] = 0x00;
  shang1[18] = 0x00;
  shang1[19] = 0x00;
  // shang2: 包头0xAA 0x03, Cell10-Cell15(填0), 总电压, SOC, 电流
  shang2[0] = 0xAA;
  shang2[1] = 0x03;
  shang2[2] = 0x00;
  shang2[3] = 0x00; // Cell10
  shang2[4] = 0x00;
  shang2[5] = 0x00; // Cell11
  shang2[6] = 0x00;
  shang2[7] = 0x00; // Cell12
  shang2[8] = 0x00;
  shang2[9] = 0x00; // Cell13
  shang2[10] = 0x00;
  shang2[11] = 0x00; // Cell14
  shang2[12] = 0x00;
  shang2[13] = 0x00; // Cell15
  // 总电压 = CellVoltage[3] (3节之和)
  CellVoltage[3] = CellVoltage[0] + CellVoltage[1] + CellVoltage[2];
  shang2[14] = (char)(CellVoltage[3] >> 8);
  shang2[15] = (char)(CellVoltage[3] & 0x00FF);
  // SOC计算：基于平均单节电压，范围2800-4200mV
  {
    uint16_t avg_voltage = CellVoltage[3] / 3;
    uint8_t soc_val = 0;
    if (avg_voltage >= 4200) {
      soc_val = 100;
    } else if (avg_voltage <= 2800) {
      soc_val = 0;
    } else {
      soc_val = (uint8_t)(((avg_voltage - 2800) * 100) / (4200 - 2800));
    }
    shang2[16] = 0x00;
    shang2[17] = soc_val;
  }
  // 电流
  shang2[18] = (char)(Pack_Current >> 8);
  shang2[19] = (char)(Pack_Current & 0x00FF);
  // shang3: 包头0xAA 0x04, 温度(1字节)
  shang3[0] = 0xAA;
  shang3[1] = 0x04;
  shang3[2] = (char)((int)Temperature[0]);
  // CAN总线同步
  can_buf1[2] = shang1[2];
  can_buf1[3] = shang1[3];
  can_buf1[4] = shang1[4];
  can_buf1[5] = shang1[5];
  can_buf1[6] = shang1[6];
  can_buf1[7] = shang1[7];
  can_buf6[2] = shang2[14];
  can_buf6[3] = shang2[15];
}
//	printf("num1: %d\r\n", CellVoltage[0]);
//	printf("num2: %d\r\n", CellVoltage[1]);
//	printf("num3: %d\r\n", CellVoltage[2]);

uint16_t BQ769x2_ReadAlarmStatus() {
  // Read this register to find out why the ALERT pin was asserted
  DirectCommands(AlarmStatus, 0x00, R);
  return (RX_data[1] * 256 + RX_data[0]);
}
void BQ769x2_ReadSafetyStatus() { // good example functions
  // Read Safety Status A/B/C and find which bits are set
  // This shows which primary protections have been triggered
  DirectCommands(SafetyStatusA, 0x00, R);
  value_SafetyStatusA = (RX_data[1] * 256 + RX_data[0]);
  // Example Fault Flags
  UV_Fault = ((0x4 & RX_data[0]) >> 2);
  OV_Fault = ((0x8 & RX_data[0]) >> 3);
  SCD_Fault = ((0x8 & RX_data[1]) >> 3);
  OCD_Fault = ((0x2 & RX_data[1]) >> 1);
  printf("UV_Fault: %x\r\n", UV_Fault);
  printf("OV_Fault: %x\r\n", OV_Fault);
  printf("SCD_Fault: %x\r\n", SCD_Fault);
  printf("OCD_Fault: %x\r\n", OCD_Fault);
  BQ769x2_ReadFETStatus();

  DirectCommands(SafetyStatusB, 0x00, R);
  value_SafetyStatusB = (RX_data[1] * 256 + RX_data[0]);
  DirectCommands(SafetyStatusC, 0x00, R);
  value_SafetyStatusC = (RX_data[1] * 256 + RX_data[0]);
  if ((value_SafetyStatusA + value_SafetyStatusB + value_SafetyStatusC) > 1) {
    ProtectionsTriggered = 1;
  } else {
    ProtectionsTriggered = 0;
  }
}

// ********************************* End of BQ769x2 Measurement Commands
// *****************************************

// Reads Cell, Stack, Pack, LD Voltages, Pack Current and TS1/TS3 Temperatures
// in a loop This basic example polls the Alarm Status register to see if
// protections have triggered or new measurements are ready The ALERT pin can
// also be used as an interrupt to the microcontroller for fastest response
// time instead of polling In this example the LED on the microcontroller
// board will be turned on to indicate a protection has triggered and will be
// turned off if the protection condition has cleared.
void BQ76952_GETDATA() {
  char NEW[50] = {0};
  AlarmBits = BQ769x2_ReadAlarmStatus();

  if (AlarmBits & 0x82) { // Check if FULLSCAN or ADSCAN is complete. If set,
                          // new measurements are available
    BQ769x2_ReadAllVoltages();

    Pack_Current = BQ769x2_ReadCurrent();
    if (((0 < Pack_Current) && (Pack_Current <= 30)) ||
        ((65500 < Pack_Current) && (Pack_Current <= 65535))) {
      Pack_Current = 0;
    }

    Temperature[0] = BQ769x2_ReadTemperature(TS1Temperature);
    shang3[2] = Temperature[0];
    can_buf7[2] = shang3[2];
    Temperature[1] = BQ769x2_ReadTemperature(TS3Temperature);

    // 读取充放电MOS管状态（FET Status寄存器 0x7F）
    DirectCommands(FETStatus, 0x00, R);
    FET_Status = (RX_data[1] * 256 + RX_data[0]);
    DSG = ((0x4 & RX_data[0]) >> 2);  // 放电FET状态
    CHG = (0x1 & RX_data[0]);         // 充电FET状态
    PCHG = ((0x2 & RX_data[0]) >> 1); // 预充电FET状态
    PDSG = ((0x8 & RX_data[0]) >> 3); // 预放电FET状态

    // 组包shang4[]：包头0x55 0x58 + 3节电压 + 2路温度 + MOS状态 + 总电压 +
    // 电流
    // + SOC
    shang4[0] = 0x55;
    shang4[1] = 0x58;
    shang4[2] = (char)(CellVoltage[0] >> 8);
    shang4[3] = (char)(CellVoltage[0] & 0x00FF);
    shang4[4] = (char)(CellVoltage[1] >> 8);
    shang4[5] = (char)(CellVoltage[1] & 0x00FF);
    shang4[6] = (char)(CellVoltage[2] >> 8);
    shang4[7] = (char)(CellVoltage[2] & 0x00FF);
    // 温度：float转int，乘以10保留一位小数
    shang4[8] = (char)((int)(Temperature[0] * 10) >> 8);
    shang4[9] = (char)((int)(Temperature[0] * 10) & 0x00FF);
    shang4[10] = (char)((int)(Temperature[1] * 10) >> 8);
    shang4[11] = (char)((int)(Temperature[1] * 10) & 0x00FF);
    // MOS状态字节：bit0=CHG, bit1=PCHG, bit2=DSG, bit3=PDSG, bit4=充电中,
    // bit5=放电中
    shang4[12] = (CHG << 0) | (PCHG << 1) | (DSG << 2) | (PDSG << 3) |
                 ((Pack_Current > 0) ? (1 << 4) : 0) |
                 ((Pack_Current > 0x8000) ? (1 << 5) : 0);
    // 总电压 = CellVoltage[3] (3节之和)
    shang4[13] = (char)(CellVoltage[3] >> 8);
    shang4[14] = (char)(CellVoltage[3] & 0x00FF);
    // 电流 (Pack_Current)
    shang4[15] = (char)(Pack_Current >> 8);
    shang4[16] = (char)(Pack_Current & 0x00FF);
    // SOC计算：基于平均单节电压，范围2800-4200mV
    {
      uint16_t avg_voltage = CellVoltage[3] / 3;
      uint8_t soc_val = 0;
      if (avg_voltage >= 4200) {
        soc_val = 100;
      } else if (avg_voltage <= 2800) {
        soc_val = 0;
      } else {
        soc_val = (uint8_t)(((avg_voltage - 2800) * 100) / (4200 - 2800));
        if (soc_val > 100)
          soc_val = 100;
      }
      shang4[17] = soc_val;
    }

    DirectCommands(
        AlarmStatus, 0x0082,
        W); // Clear both FULLSCAN and ADSCAN bits (matches TI reference)
  }

  // USART2_Printf(shang1, 20, ASCII_CODE);
  // Delay_ms(100);
  // USART2_Printf(shang2, 20, ASCII_CODE);
  // Delay_ms(100);
  // USART2_Printf(shang3, 3, ASCII_CODE);

  // 通过串口1发送shang4包：包头0x55 0x58 + 3节电压 + 2路温度 + MOS状态 +
  // 总电压
  // + 电流 + SOC（共18字节）
  // USART1_Printf(shang4, 18, ASCII_CODE);

  // Can_Send_Msg(can_buf1, 8, 0x0001);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf2, 8, 0x0002);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf3, 8, 0x0003);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf4, 8, 0x0004);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf5, 8, 0x0005);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf6, 8, 0x0006);
  // Delay_ms(2);
  // Can_Send_Msg(can_buf7, 8, 0x0007);
  // Delay_ms(2);

  // UartSend("CLR(61);\r\n");
  // Delay_ms(200);
  // UartSend("CLR(61);\r\n");
  // Delay_ms(200);
  // UartSend("DIR(1);\r\n");

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,0,'%s%d%s',3);\r\n", "num_1:", CellVoltage[0], "mV");
  // UartSend(NEW);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,20,'%s%d%s',3);\r\n", "num_2:", CellVoltage[1], "mV");
  // UartSend(NEW);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,40,'%s%d%s',3);\r\n", "num_3:", CellVoltage[2], "mV");
  // UartSend(NEW);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,60,'%s%d%s',3);\r\n", "num_all:", CellVoltage[3], "mV");
  // UartSend(NEW);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,80,'%s%.2f%s',3);\r\n", "temp:", Temperature[0], " ");
  // UartSend(NEW);

  Delay_ms(100);

  //					 	     delay_ms(1000); //
  // 重要，否则会出现采样错误

  //		if (AlarmBits & 0xC000) {  // If Safety Status bits are showing
  // in AlarmStatus register
  if (AlarmBits & 0xC000) {
    BQ769x2_ReadSafetyStatus(); // Read the Safety Status registers to find
                                // which protections have triggered
    if (ProtectionsTriggered & 1) {
      DirectCommands(AlarmStatus, 0xF800,
                     W); // Clear the Safety Status Alarm bits.
    }
  }
}
