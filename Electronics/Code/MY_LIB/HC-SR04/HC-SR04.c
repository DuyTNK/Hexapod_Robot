#include "HC-SR04.h"
#include "TIMER.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "misc.h"

#define HCSR04_TIMEOUT_US       30000U
#define HCSR04_MIN_PULSE_US     100U
#define HCSR04_MAX_PULSE_US     25000U

typedef enum
{
    ECHO_STATE_IDLE = 0U,
    ECHO_STATE_WAIT_RISE = 1U,
    ECHO_STATE_WAIT_FALL = 2U
} EchoState_t;

static volatile EchoState_t s_echo_state = ECHO_STATE_IDLE;
static volatile uint16_t s_rise_us = 0U;
static volatile float s_last_distance_cm = -1.0f;
static volatile uint8_t s_ready = 0U;
static uint32_t s_trigger_ms = 0U;
static uint32_t s_last_ping_ms = 0U;

static uint32_t HCSR04_GetTIM3ClockHz(void)
{
    uint32_t ppre1 = (RCC->CFGR >> 8) & 0x7U;
    uint32_t pclk1 = SystemCoreClock;

    if (ppre1 >= 4U)
    {
        static const uint8_t apb_div[4] = {2U, 4U, 8U, 16U};
        pclk1 = SystemCoreClock / apb_div[ppre1 - 4U];
        return pclk1 * 2U;
    }

    return pclk1;
}

static void HCSR04_DelayUs(uint16_t us)
{
    uint16_t start = (uint16_t)TIM3->CNT;
    while ((uint16_t)((uint16_t)TIM3->CNT - start) < us)
    {
    }
}

static void HCSR04_SetCapturePolarity(uint16_t polarity)
{
    TIM_OC4PolarityConfig(TIM3, polarity);
}

void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_CC4) != RESET)
    {
        uint16_t cap = TIM_GetCapture4(TIM3);
        TIM_ClearITPendingBit(TIM3, TIM_IT_CC4);

        if (s_echo_state == ECHO_STATE_WAIT_RISE)
        {
            s_rise_us = cap;
            s_echo_state = ECHO_STATE_WAIT_FALL;
            HCSR04_SetCapturePolarity(TIM_ICPolarity_Falling);
        }
        else if (s_echo_state == ECHO_STATE_WAIT_FALL)
        {
            uint16_t width_us = (uint16_t)(cap - s_rise_us);
            s_echo_state = ECHO_STATE_IDLE;
            HCSR04_SetCapturePolarity(TIM_ICPolarity_Rising);

            if ((width_us >= HCSR04_MIN_PULSE_US) &&
                (width_us <= HCSR04_MAX_PULSE_US))
            {
                s_last_distance_cm = (float)width_us / 58.0f;
            }
            else
            {
                s_last_distance_cm = -1.0f;
            }

            s_ready = 1U;
        }
    }
}

void HCSR04_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_ICInitTypeDef ic;
    NVIC_InitTypeDef nvic;
    uint32_t timerClock;
    uint16_t prescaler;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* PB0 = TRIG (Push-Pull Output) */
    gpio.GPIO_Pin = HCSR04_TRIG_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(HCSR04_TRIG_PORT, &gpio);
    GPIO_ResetBits(HCSR04_TRIG_PORT, HCSR04_TRIG_PIN);

    /* PB1 = ECHO (TIM3_CH4 Input Capture, Floating Input) */
    gpio.GPIO_Pin = HCSR04_ECHO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(HCSR04_ECHO_PORT, &gpio);

    timerClock = HCSR04_GetTIM3ClockHz();
    prescaler = (uint16_t)((timerClock / 1000000U) - 1U);

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = prescaler;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = 0xFFFFU;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &timer);

    TIM_ICStructInit(&ic);
    ic.TIM_Channel = TIM_Channel_4;
    ic.TIM_ICPolarity = TIM_ICPolarity_Rising;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 0x04U;
    TIM_ICInit(TIM3, &ic);

    TIM_ClearITPendingBit(TIM3, TIM_IT_CC4);
    TIM_ITConfig(TIM3, TIM_IT_CC4, ENABLE);

    nvic.NVIC_IRQChannel = TIM3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    s_echo_state = ECHO_STATE_IDLE;
    s_last_distance_cm = -1.0f;
    s_ready = 0U;
    s_trigger_ms = 0U;
    s_last_ping_ms = 0U;

    TIM_SetCounter(TIM3, 0U);
    TIM_Cmd(TIM3, ENABLE);
}

static void HCSR04_StartPing(uint32_t now_ms)
{
    /* Do not trigger if ECHO line is still high */
    if (GPIO_ReadInputDataBit(HCSR04_ECHO_PORT, HCSR04_ECHO_PIN) != Bit_RESET)
    {
        return;
    }

    TIM_ITConfig(TIM3, TIM_IT_CC4, DISABLE);
    s_echo_state = ECHO_STATE_WAIT_RISE;
    s_ready = 0U;
    HCSR04_SetCapturePolarity(TIM_ICPolarity_Rising);
    TIM_ClearITPendingBit(TIM3, TIM_IT_CC4);
    TIM_ITConfig(TIM3, TIM_IT_CC4, ENABLE);

    GPIO_SetBits(HCSR04_TRIG_PORT, HCSR04_TRIG_PIN);
    HCSR04_DelayUs(12U);
    GPIO_ResetBits(HCSR04_TRIG_PORT, HCSR04_TRIG_PIN);

    s_trigger_ms = now_ms;
}

void HCSR04_Update(uint32_t now_ms)
{
    if (s_echo_state != ECHO_STATE_IDLE)
    {
        if ((uint32_t)(now_ms - s_trigger_ms) >= HCSR04_ECHO_TIMEOUT_MS)
        {
            TIM_ITConfig(TIM3, TIM_IT_CC4, DISABLE);
            s_echo_state = ECHO_STATE_IDLE;
            HCSR04_SetCapturePolarity(TIM_ICPolarity_Rising);
            TIM_ClearITPendingBit(TIM3, TIM_IT_CC4);
            TIM_ITConfig(TIM3, TIM_IT_CC4, ENABLE);

            s_last_distance_cm = -1.0f;
            s_ready = 1U;
        }
        return;
    }

    if ((uint32_t)(now_ms - s_last_ping_ms) >= HCSR04_PING_INTERVAL_MS)
    {
        s_last_ping_ms = now_ms;
        HCSR04_StartPing(now_ms);
    }
}

uint8_t HCSR04_IsReady(void)
{
    return s_ready;
}

float HCSR04_GetLastDistanceCm(void)
{
    return s_last_distance_cm;
}

float HCSR04_ReadDistanceCm(void)
{
    uint32_t start_ms = TIMER_GetMs();

    if (s_echo_state == ECHO_STATE_IDLE)
    {
        HCSR04_StartPing(start_ms);
    }

    while (s_echo_state != ECHO_STATE_IDLE)
    {
        if ((uint32_t)(TIMER_GetMs() - start_ms) >= HCSR04_ECHO_TIMEOUT_MS)
        {
            HCSR04_Update(TIMER_GetMs());
            return -1.0f;
        }
    }

    return s_last_distance_cm;
}
