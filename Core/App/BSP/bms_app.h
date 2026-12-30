#ifndef __BMS_APP_H__
#define __BMS_APP_H__

#include "Com_debug.h"
#include "gpio.h"   
#include "delay.h"
#include "bq76952_Init.h"


typedef enum
{
	BQ_SCD_DELAY_50us  = 0x00,
	BQ_SCD_DELAY_100us = 0x01,
	BQ_SCD_DELAY_200us = 0x02,
	BQ_SCD_DELAY_400us = 0x03,	
}BQ769X0_SCDDelayTypedef;

typedef enum
{
	BQ_OCD_DEALY_10ms	= 0x00,
	BQ_OCD_DELAY_20ms	= 0x01,
	BQ_OCD_DELAY_40ms	= 0x02,
	BQ_OCD_DELAY_80ms	= 0x03,
	BQ_OCD_DELAY_160ms	= 0x04,
	BQ_OCD_DELAY_320ms	= 0x05,
	BQ_OCD_DELAY_640ms	= 0x06,
	BQ_OCD_DELAY_1280ms	= 0x07,
}BQ769X0_OCDDelayTypedef;


typedef enum
{
	BQ_OV_DELAY_1s	= 0x00,
	BQ_OV_DELAY_2s	= 0x01,
	BQ_OV_DELAY_4s	= 0x02,
	BQ_OV_DELAY_8s	= 0x03,
}BQ769X0_OVDelayTypedef;

typedef enum
{
	BQ_UV_DELAY_1s	= 0x00,
	BQ_UV_DELAY_4s	= 0x01,
	BQ_UV_DELAY_8s	= 0x02,
	BQ_UV_DELAY_16s	= 0x03,
}BQ769X0_UVDelayTypedef;



typedef struct
{
	BQ769X0_SCDDelayTypedef SCDDelayTime;
	BQ769X0_OCDDelayTypedef OCDDelayTime;
	BQ769X0_UVDelayTypedef UVDelayTime;
	BQ769X0_OVDelayTypedef OVDelayTime;
	uint16_t UVPThreshold;
	uint16_t OVPThreshold;
}BQ769X0_ConfigDataTypedef;


// BQ硬件报警回调接口
typedef struct
{
	void (*ocd)(void);		// BQ769X0 充电过流硬件报警
	void (*scd)(void);		// BQ769X0 放电电路硬件报警
	void (*ov)(void);		// BQ769X0 充电过压硬件报警
	void (*uv)(void);		// BQ769X0 放电欠压硬件报警
	void (*ovrd)(void);		// BQ769X0 报警引脚由用户外围电路强行触发
	void (*device)(void);	// BQ769X0 设备故障报警
	void (*cc)(void);		// BQ769X0 库仑计采样完成
}BQ769X0_AlertOpsTypedf;

// 初始化数据结构体
typedef struct
{
	BQ769X0_AlertOpsTypedf AlertOps;
	BQ769X0_ConfigDataTypedef ConfigData;
}BQ769X0_InitDataTypedef;

typedef struct
{
	float CellVoltage; 		// 电芯电压
	uint32_t CellNumber;	// 电芯的编号
}BMS_CellDataTypedef;




extern BQ769X0_InitDataTypedef InitData;

void bms_app_init(void);


#endif // __BMS_APP_H__

