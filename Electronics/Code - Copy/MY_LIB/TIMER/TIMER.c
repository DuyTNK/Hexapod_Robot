#include "TIMER.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"

void TIMER_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&TIM_InitStructure);

    /* TIM2 clock = 72 MHz */
    TIM_InitStructure.TIM_Prescaler = 71U;
    TIM_InitStructure.TIM_Period = 999U;
    TIM_InitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_InitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

    TIM_TimeBaseInit(TIM2, &TIM_InitStructure);

    TIM_SetCounter(TIM2, 0U);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    TIM_Cmd(TIM2, ENABLE);
}

void TIMER_DelayMs(uint32_t ms)
{
    while (ms--)
    {
        TIM_SetCounter(TIM2, 0U);
        TIM_ClearFlag(TIM2, TIM_FLAG_Update);

        while (TIM_GetFlagStatus(TIM2, TIM_FLAG_Update) == RESET)
        {
        }
    }
}