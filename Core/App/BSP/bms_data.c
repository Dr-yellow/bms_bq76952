#include "bms_data.h"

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

unsigned char shang1[50] = {0xAA, 0x02};
unsigned char shang2[50] = {0xAA, 0x03};
unsigned char shang3[50] = {0xAA, 0x04};
unsigned char shang4[50] = {0x55, 0x58}; // MOS状态数据包头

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

uint8_t RX_32Byte[32] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                         0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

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
// 读取 FET_EN 的函数
uint8_t BQ769x2_GetFET_EN(void) {
  uint16_t status;

  DirectCommands(MANUFACTURINGSTATUS, 0x00, R);

  status = ((uint16_t)RX_32Byte[1] << 8) | RX_32Byte[0];

  return (status >> 4) & 0x01;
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
  if ((value_SafetyStatusA + value_SafetyStatusB + value_SafetyStatusC) > 1) {
    ProtectionsTriggered = 1;
  } else {
    ProtectionsTriggered = 0;
  }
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
        AlarmStatus, AlarmBits & 0x0082,
        W); // Clear both FULLSCAN and ADSCAN bits (matches TI reference)
  } else {
    debug_printf("No new scan\r\n");
    goto check_safety;
  }

  //   USART2_Printf(shang1, 20, ASCII_CODE);
  //   Delay_ms(100);
  //   USART2_Printf(shang2, 20, ASCII_CODE);
  //   Delay_ms(100);
  //   USART2_Printf(shang3, 3, ASCII_CODE);

  // 通过串口1发送shang4包：包头0x55 0x58 + 3节电压 + 2路温度 + MOS状态 + 总电压
  // + 电流 + SOC（共18字节）
  //   USART1_Printf(shang4, 18, ASCII_CODE);

  // Can_Send_Msg(can_buf1,8,0x0001);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf2,8,0x0002);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf3,8,0x0003);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf4,8,0x0004);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf5,8,0x0005);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf6,8,0x0006);
  // 	Delay_ms(2);
  // 	Can_Send_Msg(can_buf7,8,0x0007);
  //   Delay_ms(2);

  // 	UartSend("CLR(61);\r\n");
  //   Delay_ms(200);
  // 	UartSend("CLR(61);\r\n");
  //   Delay_ms(200);
  //   UartSend("DIR(1);\r\n");

  debug_printf("num_1:%dmv\r\n", CellVoltage[0]);
  debug_printf("num_2:%dmv\r\n", CellVoltage[1]);
  debug_printf("num_3:%dmv\r\n", CellVoltage[2]);
  debug_printf("num_all:%dmv\r\n", CellVoltage[3]);
  debug_printf("temp:%d°C\r\n", (int)Temperature[0]);
check_safety:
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
