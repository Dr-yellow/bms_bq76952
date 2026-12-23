#ifndef __WDG_H
#define __WDG_H

#include <stdint.h>
#include <sys/types.h>
void IWDG_Init(u_int8_t prer, uint16_t rlr);
void IWDG_Feed(void);

#endif
