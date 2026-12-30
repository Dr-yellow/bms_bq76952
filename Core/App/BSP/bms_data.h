#ifndef __BMS_DATA_H__
#define __BMS_DATA_H__

#include "Com_debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bq76952.h"
#include "bq76952_i2c.h"
#include "delay.h"
#include "bms_utlis.h"


#define R 0  // Read; Used in DirectCommands and Subcommands functions
#define W 1  // Write; Used in DirectCommands and Subcommands functions


#define AlarmStatus 0x62
#define Cell1Voltage 0x14
#define Cell16Voltage 0x32
#define CC2Current 0x3A
#define StackVoltage 0x34


// Direct Commands
#define ControlStatus 0x00
#define SafetyAlertA 0x02
#define SafetyStatusA 0x03
#define SafetyAlertB 0x04
#define SafetyStatusB 0x05
#define SafetyAlertC 0x06
#define SafetyStatusC 0x07
#define TS1Temperature 0x70
#define TS3Temperature 0x74
#define FETStatus 0x7F

// Subcommands
#define MANUFACTURINGSTATUS 0x0057

void BQ76952_GETDATA(void);
uint8_t BQ769x2_GetFET_EN(void);


#endif // __BMS_DATA_H__
