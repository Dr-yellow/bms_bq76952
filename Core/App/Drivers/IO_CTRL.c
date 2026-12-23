/******************** (C) COPYRIGHT  源点工作室 ********************************
  * 文件名  ：IO_CTRL.c
  * 功能    ：BQ76952 控制 GPIO（HAL 库版本）
  **********************************************************************************/
#include "IO_CTRL.h"

/**
  * @brief  关闭 JTAG、保留 SWD，初始化 BQ76952 控制引脚
  */
void IO_CTRL_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIOA_RCC();
  GPIOB_RCC();
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();   /* 关闭 JTAG，保留 SWD 调试 */

  /* 先设置默认电平，再配置输出模式 */
  SHUT_ONOFF(0);      /* PA8: RST_SHUT 保持低电平 */
  DDSG_ONOFF(0);      /* PB0 */
  DCHG_ONOFF(0);      /* PB1 */
  FETOFF_ONOFF(0);    /* PB3: DFETOFF 低电平，FET 保持使能 */
  WAKEUP_ONOFF(1);    /* PB5: 开漏输出写 1，释放 WAKE 引脚 */
  PB15_ONOFF(0);      /* PB15: 指示灯关闭 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);

  /* PA8: SHUT / RST_SHUT */
  GPIO_InitStruct.Pin = SHUT;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA_PORT, &GPIO_InitStruct);

  /* PB0: DDSG, PB1: DCHG, PB3: FETOFF, PB15: 指示灯 */
  GPIO_InitStruct.Pin = DDSG | DCHG | FETOFF | PB15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB_PORT, &GPIO_InitStruct);

  /* PB5: WAKEUP，开漏输出：拉低唤醒，写 1 释放 */
  GPIO_InitStruct.Pin = WAKEUP;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB_PORT, &GPIO_InitStruct);

  /* PB8/PB9: 软件 I2C，开漏 + 上拉 */
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}
