#ifndef __PCA9685_H
#define __PCA9685_H

#include "stm32f10x.h"
#include <stdint.h>

/* PCA9685 configuration */
#define PCA9685_ADDR          0x40U
#define PCA9685_CHANNELS      16U
#define PCA9685_PWM_FREQ      50U
#define PCA9685_PWM_RES       4096U

/*
 * Return:
 * 1 = success
 * 0 = failure
 */
uint8_t PCA9685_Init(I2C_TypeDef *I2Cx);

uint8_t PCA9685_SetPWM(
    I2C_TypeDef *I2Cx,
    uint8_t channel,
    uint16_t on,
    uint16_t off
);

uint8_t PCA9685_RecoverBus(I2C_TypeDef *I2Cx);

#endif
