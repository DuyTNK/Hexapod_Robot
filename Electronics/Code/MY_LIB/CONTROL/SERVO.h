#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f10x.h"
#include <stdint.h>

uint8_t SERVO_Init(I2C_TypeDef *I2Cx);

uint8_t SERVO_SetAngle(
    I2C_TypeDef *I2Cx,
    uint8_t channel,
    float angle
);

void SERVO_InvalidateCache(I2C_TypeDef *I2Cx);

#endif
