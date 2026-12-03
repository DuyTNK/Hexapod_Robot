#ifndef HC_SR04_H
#define HC_SR04_H

#include "stm32f10x.h"
#include <stdint.h>

/*
 * HC-SR04 wiring for STM32F103C8T6:
 *   PB0 -> TRIG
 *   PB1 <- ECHO (TIM3_CH4 input capture, through 5 V -> 3.3 V divider)
 *   VCC -> 5 V, GND -> common GND
 */

#define HCSR04_TRIG_PORT        GPIOB
#define HCSR04_TRIG_PIN         GPIO_Pin_0
#define HCSR04_ECHO_PORT        GPIOB
#define HCSR04_ECHO_PIN         GPIO_Pin_1

#define HCSR04_PING_INTERVAL_MS 80U
#define HCSR04_ECHO_TIMEOUT_MS  35U

void HCSR04_Init(void);

/*
 * Non-blocking periodic measurement manager.
 * Triggers a ping every HCSR04_PING_INTERVAL_MS and captures ECHO on PB1 via TIM3_CH4.
 */
void HCSR04_Update(uint32_t now_ms);

/* Returns 1 if a new sample (valid or timeout) has completed since last check. */
uint8_t HCSR04_IsReady(void);

/*
 * Returns the latest measured distance in centimeters (>= 0.0f),
 * or -1.0f on timeout / out-of-range / disconnected sensor.
 */
float HCSR04_GetLastDistanceCm(void);

/* Blocking single measurement (kept for standalone diagnostic tests). */
float HCSR04_ReadDistanceCm(void);

#endif
