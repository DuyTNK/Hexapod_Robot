#ifndef CH340G_H
#define CH340G_H

#include "stm32f10x.h"
#include <stdint.h>

/*
 * CH340G USB-UART bridge
 * STM32F103C8T6:
 *   PA9  (USART1_TX) -> RXD of CH340G
 *   PA10 (USART1_RX) <- TXD of CH340G (optional for receive)
 *   GND              <-> GND
 *
 * UART settings: 115200 baud, 8 data bits, no parity, 1 stop bit.
 * CH340G is a USB-UART bridge; it does not need firmware in this module.
 */

void CH340G_Init(uint32_t baudrate);
void CH340G_SendChar(char c);
void CH340G_SendString(const char *str);
void CH340G_SendFloat2(float value);
void CH340G_SendDistance(float distance_cm);
uint8_t CH340G_ReceiveChar(uint8_t *data);

#endif
