#include "CH340G.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include <stdio.h>

void CH340G_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;

    /* Enable GPIOA and USART1 clocks */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX, alternate-function push-pull */
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    /* PA10 = USART1_RX, floating input */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = baudrate;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;

    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);
}

void CH340G_SendChar(char c)
{
    USART_SendData(USART1, (uint16_t)(uint8_t)c);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
    }
}

void CH340G_SendString(const char *str)
{
    if (str == 0) {
        return;
    }

    while (*str != '\0') {
        CH340G_SendChar(*str++);
    }

    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
}

void CH340G_SendFloat2(float value)
{
    char buffer[24];
    (void)snprintf(buffer, sizeof(buffer), "%.2f", (double)value);
    CH340G_SendString(buffer);
}

void CH340G_SendDistance(float distance_cm)
{
    char buffer[40];

    if (distance_cm < 0.0f) {
        CH340G_SendString("DIST,ERR\r\n");
        return;
    }

    (void)snprintf(buffer, sizeof(buffer), "DIST,%.2f\r\n",
                   (double)distance_cm);
    CH340G_SendString(buffer);
}

/* Non-blocking receive: returns 1 if one byte was received, otherwise 0. */
uint8_t CH340G_ReceiveChar(uint8_t *data)
{
    if (data == 0) {
        return 0;
    }

    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET) {
        *data = (uint8_t)USART_ReceiveData(USART1);
        return 1;
    }

    return 0;
}
