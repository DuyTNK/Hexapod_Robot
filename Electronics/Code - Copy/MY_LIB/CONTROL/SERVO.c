#include "SERVO.h"
#include "PCA9685.h"

/* Servo pulse configuration */
#define SERVO_MIN_US       500U
#define SERVO_MAX_US       2500U
#define SERVO_PERIOD_US    20000U

uint8_t SERVO_Init(I2C_TypeDef *I2Cx)
{
    return PCA9685_Init(I2Cx);
}

uint8_t SERVO_SetAngle(
    I2C_TypeDef *I2Cx,
    uint8_t channel,
    float angle
)
{
    uint32_t pulse_us;
    uint16_t ticks;

    /* Validate angle */
    if ((angle < 0.0f) || (angle > 180.0f))
    {
        return 0U;
    }

    /* Convert angle to pulse width */
    pulse_us = SERVO_MIN_US +
        (uint32_t)(
            (angle / 180.0f) *
            (SERVO_MAX_US - SERVO_MIN_US)
        );

    /* Convert pulse width to 12-bit PCA9685 ticks */
    ticks = (uint16_t)(
        (pulse_us * PCA9685_PWM_RES) /
        SERVO_PERIOD_US
    );

    return PCA9685_SetPWM(
        I2Cx,
        channel,
        0U,
        ticks
    );
}