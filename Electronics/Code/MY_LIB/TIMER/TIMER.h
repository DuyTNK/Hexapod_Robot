#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"
#include <stdint.h>

void TIMER_Init(void);
uint32_t TIMER_GetMs(void);
void TIMER_DelayMs(uint32_t ms);

#endif
