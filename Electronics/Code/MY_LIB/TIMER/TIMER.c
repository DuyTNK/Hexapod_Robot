#include "TIMER.h"

static volatile uint32_t g_timer_ms = 0U;

void SysTick_Handler(void)
{
    g_timer_ms++;
}

void TIMER_Init(void)
{
    SystemCoreClockUpdate();
    g_timer_ms = 0U;

    /* Configure SysTick for a 1 ms timebase so TIM2/TIM3 remain free. */
    (void)SysTick_Config(SystemCoreClock / 1000U);
}

uint32_t TIMER_GetMs(void)
{
    return g_timer_ms;
}

void TIMER_DelayMs(uint32_t ms)
{
    uint32_t start = TIMER_GetMs();

    while ((uint32_t)(TIMER_GetMs() - start) < ms)
    {
    }
}
