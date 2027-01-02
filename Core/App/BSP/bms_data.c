#include "bms_data.h"
#include "bq76952_Init.h"

#define DEV_ADDR                                                               \
  0x10 // BQ769x2 address is 0x10 including R/W bit or 0x8 as 7-bit address

uint16_t AlarmBits = 0x00;
uint16_t Pack_Current = 0x00;
uint16_t Stack_Voltage = 0x00;

uint8_t FET_Status; // FET Status register contents  - Shows states of FETs
uint8_t ProtectionsTriggered = 0; // Set to 1 if any protection triggers
uint8_t UV_Fault = 0;             // under-voltage fault state
uint8_t OV_Fault = 0;             // over-voltage fault state
uint8_t SCD_Fault = 0;            // short-circuit fault state
uint8_t OCD_Fault = 0;            // over-current fault state
uint8_t value_SafetyStatusA;      // Safety Status Register A
uint8_t value_SafetyStatusB;      // Safety Status Register B
uint8_t value_SafetyStatusC;      // Safety Status Register C

// used in Subcommands read function
// Global Variables for cell voltages, temperatures, Stack voltage, PACK Pin
// voltage, LD Pin voltage, CC2 current
uint16_t CellVoltage[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

unsigned char shang1[50] = {0xAA, 0x02};//电池电压数据
unsigned char shang2[50] = {0xAA, 0x03};//总电压/SOC/电流
unsigned char shang3[50] = {0xAA, 0x04};//温度
unsigned char shang4[50] = {0x55, 0x58}; // MOS状态数据包头 USART1_Printf() 发送，包含电压/温度/MOS/SOC/电流综合信息

unsigned char can_buf4[8] = {0xAA, 0x04};

unsigned char can_buf7[8] = {0xAA, 0x07};

float Temperature[3] = {0, 0, 0};

uint8_t LD_ON = 0; // Load Detect status bit
uint8_t DSG = 0;   // discharge FET state
uint8_t CHG = 0;   // charge FET state
uint8_t PCHG = 0;  // pre-charge FET state
uint8_t PDSG = 0;  // pre-discharge FET state

uint8_t RX_data[2] = {
    0x00, 0x00}; // used in several functions to store data read from BQ769x2

static uint8_t read_failed;

static void DirectCommands(uint8_t command, uint16_t data, uint8_t type) {
  if (type == W) {
    if (BQ76952_WriteWord(command, data) != BQ_STATUS_OK)
      debug_printf("I2C write failed reg=0x%02X\r\n", (unsigned)command);
    return;
  }

  // Direct commands use the command byte itself, not the 0x3E/0x40 buffer.
  RX_data[0] = RX_data[1] = 0;
  const uint16_t length = (command == FETStatus || command == SafetyStatusA ||
                           command == SafetyStatusB || command == SafetyStatusC)
                              ? 1U
                              : 2U;
  if (I2C1_ReadByte(RX_data, length, command, DEV_ADDR) != ENABLE) {
    BQ_I2C_Stage_t stage;
    BQ_I2C_Status_t error = BQ_I2C_GetReadError(&stage);
    read_failed = 1;
    debug_printf("I2C read failed reg=0x%02X err=%d stage=%d\r\n",
                 (unsigned)command, (int)error, (int)stage);
  }
}

uint16_t BQ769x2_ReadAlarmStatus() {
  // Read this register to find out why the ALERT pin was asserted
  DirectCommands(AlarmStatus, 0x00, R);
  return (RX_data[1] * 256 + RX_data[0]);
}

// This function can be used to read a specific cell voltage or stack / pack /
// LD voltage
uint16_t BQ769x2_ReadVoltage(uint8_t command) {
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
// Reads PACK current
uint16_t BQ769x2_ReadCurrent() {
  DirectCommands(CC2Current, 0x00, R);
  return (RX_data[1] * 256 + RX_data[0]); // current is reported in mA
}

float BQ769x2_ReadTemperature(uint8_t command) {
  DirectCommands(command, 0x00, R);
  // RX_data is a global var
  return (0.1 * (float)(RX_data[1] * 256 + RX_data[0])) -
         273.15; // converts from 0.1K to Celcius
}
// good example functions
//  Read Safety Status A/B/C and find which bits are set
//  This shows which primary protections have been triggered
// Read FET Status to see which FETs are enabled
void BQ769x2_ReadFETStatus() {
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

void BQ769x2_ReadSafetyStatus() {
  DirectCommands(SafetyStatusA, 0x00, R);
  value_SafetyStatusA = (RX_data[1] * 256 + RX_data[0]);
  // Example Fault Flags
  UV_Fault = ((0x4 & RX_data[0]) >> 2);
  OV_Fault = ((0x8 & RX_data[0]) >> 3);
  SCD_Fault = (value_SafetyStatusA >> 7) & 1U;
  OCD_Fault = (value_SafetyStatusA & 0x60U) != 0U;
  debug_printf("UV_Fault: %x\r\n", UV_Fault);
  debug_printf("OV_Fault: %x\r\n", OV_Fault);
  debug_printf("SCD_Fault: %x\r\n", SCD_Fault);
  debug_printf("OCD_Fault: %x\r\n", OCD_Fault);
  BQ769x2_ReadFETStatus();

  DirectCommands(SafetyStatusB, 0x00, R);
  value_SafetyStatusB = (RX_data[1] * 256 + RX_data[0]);
  DirectCommands(SafetyStatusC, 0x00, R);
  value_SafetyStatusC = (RX_data[1] * 256 + RX_data[0]);
  ProtectionsTriggered = (value_SafetyStatusA | value_SafetyStatusB |
                          value_SafetyStatusC) != 0;
}
// Reads all cell voltages, Stack voltage, PACK pin voltage, and LD pin voltage
void BQ769x2_ReadAllVoltages() {
  //   unsigned char Cell[10];
  int x;
  int cellvoltageholder = Cell1Voltage; // Cell1Voltage is 0x14
  for (x = 0; x < 3; x++) {             // Reads all cell voltages
    CellVoltage[x] = BQ769x2_ReadVoltage(cellvoltageholder);
    cellvoltageholder = cellvoltageholder + 2;
  }
  //	printf("num1: %d\r\n", CellVoltage[0]);
  //	printf("num2: %d\r\n", CellVoltage[1]);
  //	printf("num3: %d\r\n", CellVoltage[2]);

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

  shang3[0] = 0xAA;
  shang3[1] = 0x04;
  shang3[2] = (char)((int)Temperature[0]);
}

#if DEBUG_LOG_ENABLE
// 单独读取诊断数据，不让诊断读失败影响采样或清除保护告警。
static void LogChargeDiagnostics(void) {
  uint16_t battery, pack, vc16;
  uint8_t a, b, c, fet;
  if (BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK ||
      BQ76952_ReadWord(PACKPinVoltage, &pack) != BQ_STATUS_OK ||
      BQ76952_ReadWord(Cell16Voltage, &vc16) != BQ_STATUS_OK ||
      I2C1_ReadByte(&fet, 1, FETStatus, DEV_ADDR) != ENABLE ||
      I2C1_ReadByte(&a, 1, SafetyStatusA, DEV_ADDR) != ENABLE ||
      I2C1_ReadByte(&b, 1, SafetyStatusB, DEV_ADDR) != ENABLE ||
      I2C1_ReadByte(&c, 1, SafetyStatusC, DEV_ADDR) != ENABLE) {
    debug_printf("[CHG] diagnostic read failed\r\n");
    return;
  }
  debug_printf("[CHG] Battery=0x%04X FET=0x%02X CHG=%u Safety=%02X/%02X/%02X "
               "FETOFF_PB3=%d PACK=%d mV VC16=%d mV\r\n",
               (unsigned)battery, (unsigned)fet, fet & 1U,
               (unsigned)a, (unsigned)b, (unsigned)c,
               (int)HAL_GPIO_ReadPin(GPIOB_PORT, FETOFF),
               (int16_t)pack * 10, (int16_t)vc16);
}

// 从实际组包结果解码，便于和串口中的原始字节逐项核对。
static uint16_t Shang4Word(unsigned offset) {
  return ((uint16_t)shang4[offset] << 8) | shang4[offset + 1];
}

static void LogShang4(void) {
  const int ts1 = (int16_t)Shang4Word(8);
  const int ts3 = (int16_t)Shang4Word(10);
  const int current = (int16_t)Shang4Word(15);
  const unsigned flags = shang4[12];
  const int t1 = ts1 < 0 ? -ts1 : ts1;
  const int t3 = ts3 < 0 ? -ts3 : ts3;

  debug_printf("Cell1=%d mV Cell2=%d mV Cell3=%d mV Total=%d mV\r\n",
               Shang4Word(2), Shang4Word(4), Shang4Word(6), Shang4Word(13));
  debug_printf("TS1=%s%d.%d C TS3=%s%d.%d C Current=%d mA SOC=%d%%\r\n",
               ts1 < 0 ? "-" : "", t1 / 10, t1 % 10,
               ts3 < 0 ? "-" : "", t3 / 10, t3 % 10, current, shang4[17]);
  debug_printf("MOS=0x%02X CHG=%u PCHG=%u DSG=%u PDSG=%u Charging=%u Discharging=%u\r\n",
               flags, flags & 1U, (flags >> 1) & 1U, (flags >> 2) & 1U,
               (flags >> 3) & 1U, (flags >> 4) & 1U, (flags >> 5) & 1U);

//   enum { FRAME_LEN = 18 };
//   static const char hex[] = "0123456789ABCDEF";
//   char raw[FRAME_LEN * 3];
//   for (unsigned i = 0; i < FRAME_LEN; ++i) {
//     raw[3 * i] = hex[shang4[i] >> 4];
//     raw[3 * i + 1] = hex[shang4[i] & 0x0F];
//     raw[3 * i + 2] = ' ';
//   }
//   raw[sizeof(raw) - 1] = '\0';
//   debug_printf("shang4: %s\r\n", raw);
}
#endif

void BQ76952_GETDATA(void) {
  //   char NEW[50] = {0};
  read_failed = 0;
  AlarmBits = BQ769x2_ReadAlarmStatus();
  if (read_failed)
    return;
  debug_printf("BMS alarm=0x%04X\r\n", (unsigned)AlarmBits);
  if (AlarmBits & 0x82) { // Check if FULLSCAN or ADSCAN is complete. If set,
                          // new measurements are available
    BQ769x2_ReadAllVoltages();

    // CC2 是有符号数；保留原组包的零点死区，同时输出未过滤的读数。
    const int16_t raw_current = (int16_t)BQ769x2_ReadCurrent();
    const int16_t current = (raw_current >= -35 && raw_current <= 30)
                                ? 0 : raw_current;
    Pack_Current = (uint16_t)current;

    Temperature[0] = BQ769x2_ReadTemperature(TS1Temperature);
    shang3[2] = Temperature[0];
    can_buf7[2] = shang3[2];
    Temperature[1] = BQ769x2_ReadTemperature(TS3Temperature);

    // 读取充放电MOS管状态（FET Status寄存器 0x7F）
    DirectCommands(FETStatus, 0x00, R);
    if (read_failed)
      goto check_safety;
    FET_Status = (RX_data[1] * 256 + RX_data[0]);
    DSG = ((0x4 & RX_data[0]) >> 2);  // 放电FET状态
    CHG = (0x1 & RX_data[0]);         // 充电FET状态
    PCHG = ((0x2 & RX_data[0]) >> 1); // 预充电FET状态
    PDSG = ((0x8 & RX_data[0]) >> 3); // 预放电FET状态

    // 组包shang4[]：包头0x55 0x58 + 3节电压 + 2路温度 + MOS状态 + 总电压 + 电流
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
                 ((current > 0) ? (1 << 4) : 0) |
                 ((current < 0) ? (1 << 5) : 0);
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
        AlarmStatus, AlarmBits & 0x0082,
        W); // Clear both FULLSCAN and ADSCAN bits (matches TI reference)
    debug_printf("[CHG] CC2_raw=%d mA Stack=%d mV\r\n", raw_current, Stack_Voltage);
  } else {
    debug_printf("No new scan\r\n");
    goto check_safety;
  }
#if DEBUG_LOG_ENABLE
  LogShang4();
#endif
  LEDXToggle(5);

check_safety:
#if DEBUG_LOG_ENABLE
  LogChargeDiagnostics();
#endif
  //		if (AlarmBits & 0xC000) {  // If Safety Status bits are showing
  // in AlarmStatus register
  if (AlarmBits & 0xC000) {
    BQ769x2_ReadSafetyStatus(); // Read the Safety Status registers to find
                                // which protections have triggered
    if (!read_failed && (ProtectionsTriggered & 1)) {
      DirectCommands(AlarmStatus, AlarmBits & 0xC000,
                     W); // Clear the Safety Status Alarm bits.
    }
  }
}
