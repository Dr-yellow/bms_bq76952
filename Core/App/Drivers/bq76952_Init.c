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

// 通用 I2C 写事务: 失败(地址 NACK / START 失败 / 数据 NACK)时恢复总线 +
// 唤醒芯片, 最多重试 3 次。返回 0=成功。label 仅用于日志定位。
static uint8_t BQ769x2_WriteRaw(uint8_t cmd, const uint8_t *data, uint8_t len,
                                const char *label) {
  uint8_t ret = 0U;
  uint8_t attempt;
  for (attempt = 0U; attempt < 3U; attempt++) {
    ret = IIC1_write_n_bytes(cmd, data, len);
    if (ret == 0U) {
      return 0U;
    }
    debug_printf("[I2C] %s fail=%d (try %u), recover & wake\r\n", label, ret,
                 attempt + 1U);
    BQ_I2C_RecoverBus();
    (void)BQ76952_Wakeup();
    Delay_ms(50U);
  }
  debug_printf("[I2C] %s GIVE UP ret=%d\r\n", label, ret);
  return ret;
}

// 含首次读取共尝试最多 3 次，失败时恢复总线并发送唤醒脉冲。
static uint8_t BQ769x2_ReadRaw(uint8_t cmd, uint8_t *buf, uint16_t len) {
  uint8_t attempt;
  BQ_I2C_Stage_t stage;
  for (attempt = 0U; attempt < 3U; attempt++) {
    if (I2C1_ReadByte(buf, len, cmd, DEV_ADDR) == ENABLE) {
      if (attempt > 0U) {
        debug_printf("[I2C-RD] cmd=0x%02X retry success (try %u)\r\n",
                     cmd, attempt + 1U);
      }
      return 0U;
    }
    BQ_I2C_Status_t err = BQ_I2C_GetReadError(&stage);
    // 读取函数返回后、恢复总线前的电平。
    uint32_t pins = GPIOB->IDR;
    debug_printf(
        "[I2C-RD] cmd=0x%02X fail stage=%s err=%s SCL=%u SDA=%u "
        "(try %u), recover & wake\r\n", cmd,
        BQ76952_I2CStageString(stage), BQ76952_I2CStatusString(err),
        (unsigned)((pins & GPIO_PIN_8) != 0U),
        (unsigned)((pins & GPIO_PIN_9) != 0U), attempt + 1U);
    BQ_I2C_RecoverBus();
    (void)BQ76952_Wakeup();
    Delay_ms(50U);
  }
  debug_printf("[I2C-RD] cmd=0x%02X GIVE UP\r\n", cmd);
  return 1U;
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

static void LogFETBus(const char *label) {
  int scl = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
  int sda = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);
  debug_printf("[FET] %s SCL=%d SDA=%d\r\n", label, scl, sda);
}

// 仅在启动诊断时读状态，不在两个写阶段之间插入其他 I2C 事务。
static void LogFETStatus(const char *label) {
  uint16_t value;
  uint8_t fet;
  LogFETBus(label);
  if (BQ76952_ReadWord(AlarmStatus, &value) == BQ_STATUS_OK) {
    debug_printf("[FET] %s AlarmStatus=0x%04X\r\n", label, value);
  } else {
    debug_printf("[FET] %s AlarmStatus read failed\r\n", label);
  }
  if (BQ76952_ReadWord(AlarmRawStatus, &value) == BQ_STATUS_OK) {
    debug_printf("[FET] %s AlarmRawStatus=0x%04X\r\n", label, value);
  } else {
    debug_printf("[FET] %s AlarmRawStatus read failed\r\n", label);
  }
  if (I2C1_ReadByte(&fet, 1U, FETStatus, DEV_ADDR) == ENABLE) {
    debug_printf("[FET] %s FETStatus=0x%02X DSG=%u CHG=%u\r\n",
                 label, fet, (fet >> 2) & 1U, fet & 1U);
  } else {
    debug_printf("[FET] %s FETStatus read failed\r\n", label);
  }
}

static bool CheckStartupState(const char *label);
static bool CheckProtectionStatus(void);

static bool BQ769x2_SetFETState(uint8_t off_mask, bool startup) {
  const uint8_t max_attempts = 3U;
  off_mask &= 0x0FU;
  uint8_t payload[] = {(uint8_t)FET_CONTROL, (uint8_t)(FET_CONTROL >> 8), off_mask};
  const uint8_t commit[] = {Checksum(payload, sizeof(payload)), 0x05U};

  // 总线恢复后 0x3E 的暂存数据不一定有效，必须从第一阶段重新开始。
  for (uint8_t attempt = 1U; attempt <= max_attempts; ++attempt) {
    if (startup && (!CheckProtectionStatus() || !CheckStartupState("pre-write"))) {
      return false;
    }
    uint8_t phase = 1U;
    uint8_t ret = IIC1_write_n_bytes(0x3E, payload, sizeof(payload));
    if (ret == 0U) {
      Delay_ms(2U);
      phase = 2U;
      ret = IIC1_write_n_bytes(0x60, commit, sizeof(commit));
      if (ret == 0U) {
        s_FET_off_mask = off_mask;
        Delay_us(1000U);
        debug_printf("[FET] write ACK attempt=%u mask=0x%02X\r\n", attempt, off_mask);
        return true;
      }
    }
    LogFETBus("before recovery");
    debug_printf("[FET-%u] attempt=%u/%u ret=%u error=%s\r\n", phase, attempt,
                 max_attempts, ret, BQ76952_I2CStatusString(BQ76952_GetLastI2CError()));
    BQ_I2C_RecoverBus();
    if (attempt < max_attempts) {
      (void)BQ76952_Wakeup();
      Delay_ms(50U);
    }
  }
  debug_printf("[FET] FET_CONTROL failed after %u attempts\r\n", max_attempts);
  return false;
}

void BQ769x2_OpenDSG(void) // 打开放电MOS管（清除DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask & ~0x01, false);
}

void BQ769x2_CloseDSG(void) // 关闭放电MOS管（置位DSG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x01, false);
}

void BQ769x2_OpenCHG(void) // 打开充电MOS管（清除CHG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask & ~0x04, false);
}

void BQ769x2_CloseCHG(void) // 关闭充电MOS管（置位CHG_OFF）
{
  BQ769x2_SetFETState(s_FET_off_mask | 0x04, false);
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

void DirectCommands(uint8_t command, uint16_t data, uint8_t type)
// See the TRM or the BQ76952 header file for a full list of Direct Commands
{ // type: R = read, W = write
  uint8_t TX_data[2] = {0x00, 0x00};

  // little endian format
  TX_data[0] = data & 0xff;
  TX_data[1] = (data >> 8) & 0xff;

  if (type == R) {                              // Read
    (void)BQ769x2_ReadRaw(command, RX_data, 2); // RX_data is a global variable
    Delay_us(2000);
  } else if (type == W) { // write
    // Control_status, alarm_status, alarm_enable all 2 bytes long
    (void)BQ769x2_WriteRaw(command, TX_data, 2, "DC-W");
    Delay_us(2000);
  }
}
void Subcommands(uint16_t command, uint16_t data, uint8_t type,
                 uint16_t read_len)
// See the TRM or the BQ76952 header file for a full list of Subcommands.
// read_len: 读模式从 0x40 读取的字节数。单寄存器读传实际宽度(1/2);
// 块读(DASTATUS 等)才传 32。bitbang 下读 32 字节易超时/丢数据, 勿滥用。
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
    // 先把寄存器/子命令地址写到 0x3E, 再从 0x40 读回最多 32 字节。
    // 芯片睡死时 WriteRaw/ReadRaw 会自动唤醒重试, 避免读到全 0。
    if (read_len == 0U) {
      read_len = 2U;
    }
    if (read_len > 32U) {
      read_len = 32U;
    }
    if (BQ769x2_WriteRaw(0x3E, TX_Reg, 2, "SUB-R-addr") == 0U) {
      Delay_us(2000);
      (void)BQ769x2_ReadRaw(0x40, RX_32Byte, read_len);
    }
  } else if (type == W) {
    // FET_Control, REG12_Control
    TX_Reg[2] = data & 0xff;
    if (BQ769x2_WriteRaw(0x3E, TX_Reg, 3, "SUB-W-1") == 0U) {
      Delay_us(2000);
      TX_Buffer[0] = Checksum(TX_Reg, 3);
      TX_Buffer[1] = 0x05; // combined length of registers address and data
      (void)BQ769x2_WriteRaw(0x60, TX_Buffer, 2, "SUB-W-2");
      Delay_us(2000);
    }
  } else if (type == W2) { // write data with 2 bytes
    // CB_Active_Cells, CB_SET_LVL
    TX_Reg[2] = data & 0xff;
    TX_Reg[3] = (data >> 8) & 0xff;
    if (BQ769x2_WriteRaw(0x3E, TX_Reg, 4, "SUB-W2-1") == 0U) {
      Delay_us(2000);
      TX_Buffer[0] = Checksum(TX_Reg, 4);
      TX_Buffer[1] = 0x06; // combined length of registers address and data
      (void)BQ769x2_WriteRaw(0x60, TX_Buffer, 2, "SUB-W2-2");
      Delay_us(2000);
    }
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
    Delay_us(2000);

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

#define MFG_FET_EN (1U << 4)
#define BAT_CFGUPDATE (1U << 0)

// 使用局部缓冲区，确认 0x3E 回显匹配后才使用 0x40 的数据。
static bool ReadConfigWord(uint16_t address, uint16_t *value) {
  const uint8_t addr[] = {(uint8_t)address, (uint8_t)(address >> 8)};
  // 重试整个只读事务，不能沿用上次的 0x40 缓冲区。
  for (unsigned attempt = 1; attempt <= 3; ++attempt) {
    uint16_t echo, data;
    const char *phase = "select";
    if (IIC1_write_n_bytes(0x3E, addr, 2U) == 0U) {
      Delay_ms(2U);
      phase = "echo";
      if (BQ76952_ReadWord(0x3E, &echo) == BQ_STATUS_OK) {
        if (echo != address) {
          debug_printf("[READ] %04X echo=%04X try=%u\r\n", address, echo, attempt);
          Delay_ms(5U);
          continue;
        }
        phase = "data";
        if (BQ76952_ReadWord(0x40, &data) == BQ_STATUS_OK) {
          if (address != MANUFACTURINGSTATUS || data != 0xFFFFU) {
            *value = data;
            return true;
          }
          debug_printf("[READ] invalid MFGS=FFFF try=%u\r\n", attempt);
          Delay_ms(5U);
          continue;
        }
      }
    }
    debug_printf("[READ] %04X %s try=%u stage=%s error=%s\r\n", address, phase,
                 attempt, BQ76952_I2CStageString(BQ76952_GetLastI2CStage()),
                 BQ76952_I2CStatusString(BQ76952_GetLastI2CError()));
    if (attempt == 3U) break;
    BQ_I2C_RecoverBus();
    // 只在运行状态读取连续失败时唤醒，配置过程中不主动唤醒。
    if (attempt == 2U && address == MANUFACTURINGSTATUS) {
      debug_printf("[READ] MFGS recover + wake\r\n");
      (void)BQ76952_Wakeup();
    }
    Delay_ms(10U);
  }
  return false;
}

// 只读启动诊断。保留有符号电压，失败的通道不能当作 0 mV。
static void PrintVoltageConfig(void) {
  uint16_t value;
  if (ReadConfigWord(VCellMode, &value)) {
    debug_printf("[VOLT] VCellMode=0x%04X\r\n", value);
  } else {
    debug_printf("[VOLT] VCellMode=ERR\r\n");
  }
  if (ReadConfigWord(ShutdownStackVoltage, &value)) {
    debug_printf("[VOLT] ShutdownStackVoltage=%d mV\r\n", (int16_t)value * 10);
  } else {
    debug_printf("[VOLT] ShutdownStackVoltage=ERR\r\n");
  }
  if (ReadConfigWord(CUVThreshold, &value)) {
    unsigned tenths = (value & 0xFFU) * 506U;
    debug_printf("[VOLT] CUVThreshold=0x%02X (%u.%u mV)\r\n",
                 value & 0xFFU, tenths / 10U, tenths % 10U);
  } else {
    debug_printf("[VOLT] CUVThreshold=ERR\r\n");
  }
}

void BQ769x2_VoltageDiagnostics(void) {
  const uint8_t pins[] = {StackVoltage, PACKPinVoltage, LDPinVoltage};
  const char *const names[] = {"Stack", "PACK", "LD"};
  const unsigned rounds = 5U;
  const uint32_t period_ms = 200U;
  PrintVoltageConfig();
  uint32_t first = HAL_GetTick();
  for (unsigned round = 1U; round <= rounds; ++round) {
    uint32_t start = HAL_GetTick();
    uint16_t da, raw[19], battery, alarm;
    bool valid[19];
    // 每轮重新确认 USER_VOLTS_CV，防止复位后沿用之前的量纲。
    bool scaled = ReadConfigWord(DAConfiguration, &da);
    for (unsigned i = 0; i < 19U; ++i) {
      uint8_t reg = i < 16U ? (uint8_t)(Cell1Voltage + 2U * i) : pins[i - 16U];
      valid[i] = BQ76952_ReadWord(reg, &raw[i]) == BQ_STATUS_OK;
    }
    bool bat_ok = BQ76952_ReadWord(BatteryStatus, &battery) == BQ_STATUS_OK;
    bool alarm_ok = BQ76952_ReadWord(AlarmRawStatus, &alarm) == BQ_STATUS_OK;
    debug_printf("[VOLT] %u/%u t=%lu ms\r\n", round, rounds,
                 (unsigned long)(start - first));
    for (unsigned i = 0; i < 16U; ++i) {
      if (valid[i]) {
        debug_printf("[VOLT] Cell%02u=%d mV\r\n", i + 1U, (int16_t)raw[i]);
      } else {
        debug_printf("[VOLT] Cell%02u=ERR\r\n", i + 1U);
      }
    }
    int scale = scaled && (da & 0x04U) ? 10 : 1;
    if (!scaled) debug_printf("[VOLT] DAConfiguration=ERR, units unknown\r\n");
    for (unsigned i = 0; i < 3U; ++i) {
      if (!valid[16U + i]) {
        debug_printf("[VOLT] %s=ERR\r\n", names[i]);
      } else {
        debug_printf("[VOLT] %s=%d %s\r\n", names[i],
                     (int16_t)raw[16U + i] * scale, scaled ? "mV" : "raw");
      }
    }
    if (bat_ok) {
      debug_printf("[VOLT] BAT=%04X POR=%u\r\n", battery, (battery >> 3) & 1U);
    } else {
      debug_printf("[VOLT] BAT=ERR\r\n");
    }
    if (alarm_ok) {
      debug_printf("[VOLT] RAW=%04X SHUTV=%u FUSE=%u\r\n", alarm,
                   (alarm >> 4) & 1U, (alarm >> 3) & 1U);
    } else {
      debug_printf("[VOLT] RAW=ERR\r\n");
    }
    // 采集和串口输出计入周期。若已超时，不再额外等待。
    uint32_t elapsed = HAL_GetTick() - start;
    if (round < rounds && elapsed < period_ms) {
      Delay_ms(period_ms - elapsed);
    }
  }
}

static bool ReadManufacturingStatus(uint16_t *status) {
  if (!ReadConfigWord(MANUFACTURINGSTATUS, status)) {
    debug_printf("[FET] MFGS read failed after 3 attempts\r\n");
    return false;
  }
  debug_printf("MFGS=%04X BIT4=%d\r\n", *status, (*status & MFG_FET_EN) != 0U);
  return true;
}

#define BAT_POR (1U << 3)
#define BAT_FUSE (1U << 10)
#define RAW_SHUTV (1U << 4)
#define RAW_FUSE (1U << 3)

// 仅用于退出 CONFIG_UPDATE 之后。恢复通信不代表原来的 RAM 配置仍有效。
static bool CheckStartupState(const char *label) {
  uint16_t battery, raw;
  if (BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK) {
    debug_printf("[STATE] %s BatteryStatus read failed\r\n", label);
    return false;
  }
  debug_printf("[STATE] %s BAT=%04X POR=%u CFG=%u SLEEP_EN=%u FUSE=%u\r\n",
               label, battery, (battery >> 3) & 1U, battery & 1U,
               (battery >> 2) & 1U, (battery >> 10) & 1U);
  if (battery & BAT_POR) {
    debug_printf("[STATE] POR set: RAM configuration unverified\r\n");
  }
  if (BQ76952_ReadWord(AlarmRawStatus, &raw) != BQ_STATUS_OK) {
    debug_printf("[STATE] %s AlarmRawStatus read failed\r\n", label);
    return false;
  }
  debug_printf("[STATE] %s RAW=%04X SHUTV=%u FUSE=%u SFALERT=%u\r\n",
               label, raw, (raw >> 4) & 1U, (raw >> 3) & 1U, (raw >> 12) & 1U);
  return !(battery & (BAT_POR | BAT_CFGUPDATE | BAT_FUSE)) &&
         !(raw & (RAW_SHUTV | RAW_FUSE)) &&
         HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_RESET;
}

static bool CheckProtectionStatus(void) {
  const uint8_t regs[] = {SafetyStatusA, SafetyStatusB, SafetyStatusC,
                          PFStatusA, PFStatusB, PFStatusC, PFStatusD};
  for (size_t i = 0; i < sizeof(regs); ++i) {
    uint8_t status = 0U;
    if (BQ769x2_ReadRaw(regs[i], &status, 1U) != 0U || status != 0U) {
      debug_printf("[FET] protection check failed reg=%02X value=%02X\r\n",
                   regs[i], status);
      return false;
    }
  }
  return true;
}

bool BQ769x2_EnableFETs(void) {
  uint16_t status;
  if (!ReadManufacturingStatus(&status) || !CheckProtectionStatus() ||
      !CheckStartupState("pre-enable")) {
    return false;
  }
  if ((status & MFG_FET_EN) == 0U) {
    // 0x0022 是翻转命令。即使未收到 ACK 也只回读，不重发。
    bool ack = CommandSubcommands(FET_ENABLE);
    if (!ReadManufacturingStatus(&status) || !ack || !(status & MFG_FET_EN)) {
      return false;
    }
  }
  // 同时解除 CHG_OFF 和 DSG_OFF，实际导通仍由器件保护逻辑决定。
  LogFETStatus("before");
  bool written = BQ769x2_SetFETState(s_FET_off_mask & ~0x05U, true);
  LogFETStatus("after");
  return written;
}

bool BQ769x2_PrintStatus(void) {
  uint16_t value;
  bool ready = ReadManufacturingStatus(&value) && (value & MFG_FET_EN);
  if (ReadConfigWord(MfgStatusInit, &value)) {
    debug_printf("MfgStatusInit=%04X\r\n", value);
    if (value == 0xFFFFU || !(value & MFG_FET_EN)) ready = false;
  } else {
    debug_printf("[STATUS] MfgStatusInit read failed\r\n");
    ready = false;
  }
  const uint8_t regs[] = {ControlStatus, FETStatus, SafetyAlertA, SafetyAlertB,
                          SafetyAlertC, SafetyStatusA,
                          SafetyStatusB, SafetyStatusC, PFStatusA, PFStatusB,
                          PFStatusC, PFStatusD};
  for (size_t i = 0; i < sizeof(regs); ++i) {
    uint8_t data[2];
    uint8_t len = regs[i] == ControlStatus ? 2U : 1U;
    if (BQ769x2_ReadRaw(regs[i], data, len) != 0U) {
      ready = false;
      break;
    }
    if (regs[i] == FETStatus) {
      if ((data[0] & 0x05U) != 0x05U) ready = false;
      debug_printf("FETStatus=%02X DSG=%u CHG=%u\r\n", data[0],
                   (data[0] >> 2) & 1U, data[0] & 1U);
    } else {
      value = len == 2U ? (uint16_t)(data[0] | (data[1] << 8)) : data[0];
      if (regs[i] != ControlStatus && value != 0U) ready = false;
      debug_printf("[STATUS] reg=%02X value=%04X\r\n", regs[i], value);
    }
  }
  return CheckStartupState("post-read") && ready;
}

static const struct {
  uint16_t address;
  uint16_t value;
  uint8_t width;
} initSettings[] = {
  // Setting the DSLP_LDO bit allows the LDOs to remain active when the device
  // goes into Deep Sleep mode Set wake speed bits to 00 for best performance
  {PowerConfig, 0x2D80, 2},

  // 'REG0 Config' - set REG0_EN bit to enable pre-regulator
  {REG0Config, 0x01, 1},

  // 'REG12 Config' - Enable REG1 with 3.3V output (0x0D for 3.3V, 0x0F for
  // 5V)
  {REG12Config, 0x0D, 1},

  // Set DFETOFF pin to control BOTH CHG and DSG FET - 0x92FB = 0x42 (set to
  // 0x00 to disable)
  {DFETOFFPinConfig, 0x42, 1},

  // Set up ALERT Pin - 0x92FC = 0x2A
  // This configures the ALERT pin to drive high (REG1 voltage) when enabled.
  // The ALERT pin can be used as an interrupt to the MCU when a protection
  // has triggered or new measurements are available
  {ALERTPinConfig, 0x2A, 1},

  // Set TS1 to measure Cell Temperature - 0x92FD = 0x07
  {TS1Config, 0x07, 1},

  // Set TS3 to measure FET Temperature - 0x92FF = 0x0F
  {TS3Config, 0x0F, 1},

  // No thermistor installed on HDQ.
  {HDQPinConfig, 0x00, 1},

  // 'VCell Mode' - 0x9304; each bit enables that cell input for protection.
  // 0x0000 = all 16 cells enabled. For a 3-cell pack only cells 1..3 may be
  // enabled, otherwise the unused inputs (4..16) trip CUV/COV and the FETs
  // are held off.
  {VCellMode, 0x0007, 2},

  // Enable protections in 'Enabled Protections A' 0x9261 = 0xBC
  // Enables SCD (short-circuit), OCD1 (over-current in discharge), OCC
  // (over-current in charge), COV (over-voltage), CUV (under-voltage)
  {EnabledProtectionsA, 0xBC, 1},

  // Enable all protections in 'Enabled Protections B' 0x9262 = 0xF7
  // Enables OTF (over-temperature FET), OTINT (internal over-temperature),
  // OTD (over-temperature in discharge), OTC (over-temperature in charge),
  // UTINT (internal under-temperature), UTD (under-temperature in discharge),
  // UTC (under-temperature in charge)
  {EnabledProtectionsB, 0xF7, 1},

  // 'Default Alarm Mask' - 0x..82 Enables the FullScan and ADScan bits,
  // default value = 0xF800
  {DefaultAlarmMask, 0xF882, 2},

  // Set up Cell Balancing Configuration - 0x9335 = 0x03   -  Automated
  // balancing while in Relax or Charge modes Also see "Cell Balancing with
  // BQ769x2 Battery Monitors" document on ti.com
  {BalancingConfiguration, 0x03, 1},

  // Set up CUV (under-voltage) Threshold - 0x9275 = 0x31 (2479 mV)
  // CUV Threshold is this value multiplied by 50.6mV
  {CUVThreshold, 0x31, 1},

  // Set up COV (over-voltage) Threshold - 0x9278 = 0x55 (4301 mV)
  // COV Threshold is this value multiplied by 50.6mV
  {COVThreshold, 0x55, 1},

  // Set up OCC (over-current in charge) Threshold - 0x9280 = 0x05 (10 mV =
  // 10A across 1mOhm sense resistor) Units in 2mV
  {OCCThreshold, 0x05, 1},

  // Set up OCD1 Threshold - 0x9282 = 0x0A (20 mV = 20A across 1mOhm sense
  // resistor) units of 2mV
  {OCD1Threshold, 0x0A, 1},

  // Set up SCD Threshold - 0x9286 = 0x05 (100 mV = 100A across 1mOhm sense
  // resistor)  0x05=100mV
  {SCDThreshold, 0x05, 1},

  // Set up SCD Delay - 0x9287 = 0x03 (30 us) Enabled with a delay of (value -
  // 1) * 15 µs; min value of 1
  {SCDDelay, 0x03, 1},

  // Set up SCDL Latch Limit to 1 to set SCD recovery only with load removal
  // 0x9295 = 0x01 If this is not set, then SCD will recover based on time
  // (SCD Recovery Time parameter).
  {SCDLLatchLimit, 0x01, 1},

};

static bool WriteAndVerify(uint16_t address, uint16_t value, uint8_t width) {
  if (BQ769x2_SetRegister(address, value, width) != 0U) {
    return false;
  }
  Delay_ms(1000U);
  uint16_t actual;
  if (!ReadConfigWord(address, &actual)) {
    debug_printf("[VERIFY] reg=%04X read failed\r\n", address);
    return false;
  }
  if (width == 1U) {
    actual &= 0xFFU;
  }
  if (actual != value) {
    debug_printf("[VERIFY] reg=%04X expected=%04X got=%04X\r\n",
                 address, value, actual);
    return false;
  }
  return true;
}

static bool ConfigureRAM(void) {
  for (size_t i = 0; i < sizeof(initSettings) / sizeof(initSettings[0]); ++i) {
    if (!WriteAndVerify(initSettings[i].address, initSettings[i].value,
                        initSettings[i].width)) {
      return false;
    }
  }
  // 0x9343 是两个字节，保留原 PF_EN、OTPW_EN 等位，仅设置 Bit4。
  uint16_t initial;
  return ReadConfigWord(MfgStatusInit, &initial) && initial != 0xFFFFU &&
         WriteAndVerify(MfgStatusInit, initial | MFG_FET_EN, 2U);
}

bool BQ769x2_Init(void) {
  uint16_t battery;
  if (!BQ769x2_WaitReadyAfterReset(5000U)) {
    (void)BQ76952_Wakeup();
    if (!BQ769x2_WaitReadyAfterReset(3000U)) {
      return false;
    }
  }
  bool entered = CommandSubcommands(SET_CFGUPDATE);
  Delay_ms(1000U);
  bool configured = entered &&
      BQ76952_ReadWord(BatteryStatus, &battery) == BQ_STATUS_OK &&
      (battery & BAT_CFGUPDATE) && ConfigureRAM();

  // 即使中途失败也尝试退出配置模式，避免持续暂停正常保护。
  bool exited = CommandSubcommands(EXIT_CFGUPDATE);
  Delay_ms(1000U);
  if (!exited || BQ76952_ReadWord(BatteryStatus, &battery) != BQ_STATUS_OK ||
      (battery & BAT_CFGUPDATE)) {
    debug_printf("[INIT] EXIT_CFGUPDATE not confirmed\r\n");
    return false;
  }
  debug_printf("[STATE] exit BAT=%04X POR=%u\r\n", battery, (battery >> 3) & 1U);
  return configured && !(battery & BAT_POR);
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

  //  Pack_Voltage = BQ769x2_ReadVoltage(PACKPinVoltage);

  //  LD_Voltage = BQ769x2_ReadVoltage(LDPinVoltage);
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
        AlarmStatus, 0x0082,
        W); // Clear both FULLSCAN and ADSCAN bits (matches TI reference)
  }

  //   USART2_Printf(shang1, 20, ASCII_CODE);
  //   delay_ms(100);
  //   USART2_Printf(shang2, 20, ASCII_CODE);
  //   delay_ms(100);
  //   USART2_Printf(shang3, 3, ASCII_CODE);

  // 通过串口1发送shang4包：包头0x55 0x58 + 3节电压 + 2路温度 + MOS状态 + 总电压
  // + 电流 + SOC（共18字节）
  //   USART1_Printf(shang4, 18, ASCII_CODE);

  //   Can_Send_Msg(can_buf1, 8, 0x0001);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf2, 8, 0x0002);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf3, 8, 0x0003);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf4, 8, 0x0004);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf5, 8, 0x0005);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf6, 8, 0x0006);
  //   delay_ms(2);
  //   Can_Send_Msg(can_buf7, 8, 0x0007);
  //   delay_ms(2);

  //   UartSend("CLR(61);\r\n");
  //   delay_ms(200);
  //   UartSend("CLR(61);\r\n");
  //   delay_ms(200);
  //   UartSend("DIR(1);\r\n");

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,0,'%s%d%s',3);\r\n", "num_1:", CellVoltage[0], "mV");
  debug_printf("%s", NEW);
  debug_printf("num_0: %d mV\r\n", CellVoltage[0]);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,20,'%s%d%s',3);\r\n", "num_2:", CellVoltage[1], "mV");
  debug_printf("%s", NEW);
  debug_printf("num_1: %d mV\r\n", CellVoltage[1]);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,40,'%s%d%s',3);\r\n", "num_3:", CellVoltage[2], "mV");
  debug_printf("%s", NEW);
  debug_printf("num_2: %d mV\r\n", CellVoltage[2]);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,60,'%s%d%s',3);\r\n", "num_all:", CellVoltage[3], "mV");
  debug_printf("%s", NEW);
  debug_printf("num_all: %d mV\r\n", CellVoltage[3]);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,80,'%s%.2f%s',3);\r\n", "temp:", Temperature[0], " ");
  debug_printf("%s", NEW);
  debug_printf("temp: %.2f C\r\n", Temperature[0]);

  Delay_ms(200);
  sprintf(NEW, "DCV16(0,100,'%s%.2f%s',3);\r\n", "temp:", Temperature[1], " ");
  debug_printf("%s", NEW);
  debug_printf("temp: %.2f C\r\n", Temperature[1]);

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
