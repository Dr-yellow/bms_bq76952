#ifndef BQ76952_DIAG_H
#define BQ76952_DIAG_H

#include <stdint.h>

typedef enum {
    BQ_DIAG_OK = 0,
    BQ_DIAG_ERR_PARAM,
    BQ_DIAG_ERR_TIMER,
    BQ_DIAG_ERR_WAKE,
    BQ_DIAG_ERR_SCL_LOW,
    BQ_DIAG_ERR_SDA_LOW,
    BQ_DIAG_ERR_ADDR_WRITE_NACK,
    BQ_DIAG_ERR_REG_NACK,
    BQ_DIAG_ERR_ADDR_READ_NACK
} BQ_DiagStatus;

BQ_DiagStatus BQ_Diag_Init(void);
BQ_DiagStatus BQ_Diag_ReadBatteryStatus(uint16_t *out);
/* cell is the physical AFE channel (1..16), not pack sequence. */
BQ_DiagStatus BQ_Diag_ReadCellVoltage(uint8_t cell, uint16_t *out);
BQ_DiagStatus BQ_Diag_ReadStackVoltage(uint16_t *out);
BQ_DiagStatus BQ_Diag_ReadAlarmRawStatus(uint16_t *out);
const char *BQ_Diag_Error(BQ_DiagStatus result);

#endif
