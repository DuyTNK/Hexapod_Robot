#include "SERVO.h"
#include "PCA9685.h"

/* Servo pulse configuration */
#define SERVO_MIN_US       500U
#define SERVO_MAX_US       2500U
#define SERVO_PERIOD_US    20000U
#define SERVO_INVALID_TICK 0xFFFFU

static uint16_t s_cached_ticks[2][PCA9685_CHANNELS];

static int8_t SERVO_GetBusIndex(I2C_TypeDef *I2Cx)
{
    if (I2Cx == I2C1)
    {
        return 0;
    }
    if (I2Cx == I2C2)
    {
        return 1;
    }
    return -1;
}

void SERVO_InvalidateCache(I2C_TypeDef *I2Cx)
{
    int8_t idx = SERVO_GetBusIndex(I2Cx);
    uint8_t ch;

    if (idx < 0)
    {
        return;
    }

    for (ch = 0U; ch < PCA9685_CHANNELS; ch++)
    {
        s_cached_ticks[idx][ch] = SERVO_INVALID_TICK;
    }
}

uint8_t SERVO_Init(I2C_TypeDef *I2Cx)
{
    SERVO_InvalidateCache(I2Cx);
    return PCA9685_Init(I2Cx);
}

uint8_t SERVO_SetAngle(
    I2C_TypeDef *I2Cx,
    uint8_t channel,
    float angle
)
{
    int8_t idx;
    uint32_t pulse_us;
    uint16_t ticks;
    uint8_t ok;

    idx = SERVO_GetBusIndex(I2Cx);
    if ((idx < 0) || (channel >= PCA9685_CHANNELS))
    {
        return 0U;
    }

    /* Validate angle */
    if ((angle < 0.0f) || (angle > 180.0f))
    {
        return 0U;
    }

    /* Convert angle to pulse width with rounding */
    pulse_us = SERVO_MIN_US +
        (uint32_t)(
            ((angle / 180.0f) * (float)(SERVO_MAX_US - SERVO_MIN_US)) + 0.5f
        );

    /* Convert pulse width to 12-bit PCA9685 ticks with rounding */
    ticks = (uint16_t)(
        ((pulse_us * PCA9685_PWM_RES) + (SERVO_PERIOD_US / 2U)) /
        SERVO_PERIOD_US
    );

    if (ticks >= PCA9685_PWM_RES)
    {
        ticks = (uint16_t)(PCA9685_PWM_RES - 1U);
    }

    /* Skip redundant I2C write if PWM value has not changed */
    if (s_cached_ticks[idx][channel] == ticks)
    {
        return 1U;
    }

    ok = PCA9685_SetPWM(I2Cx, channel, 0U, ticks);
    if (ok != 0U)
    {
        s_cached_ticks[idx][channel] = ticks;
    }

    return ok;
}
