#include "ESP_CAM.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "misc.h"

#define ESPCAM_RX_BUF_SIZE  64U

static volatile uint8_t s_rx_buf[ESPCAM_RX_BUF_SIZE];
static volatile uint8_t s_rx_head = 0U;
static volatile uint8_t s_rx_tail = 0U;

static ESPCAM_Cmd_t s_cmd = ESPCAM_CMD_STOP;
static uint8_t s_speed = 0U;
static uint8_t s_connected = 0U;
static uint32_t s_last_rx_ms = 0U;
static uint32_t s_packet_count = 0U;

static void ESPCAM_PushByte(uint8_t byte)
{
    uint8_t next = (uint8_t)((s_rx_head + 1U) % ESPCAM_RX_BUF_SIZE);
    if (next != s_rx_tail)
    {
        s_rx_buf[s_rx_head] = byte;
        s_rx_head = next;
    }
}

static uint8_t ESPCAM_Available(void)
{
    return (uint8_t)((ESPCAM_RX_BUF_SIZE + s_rx_head - s_rx_tail) % ESPCAM_RX_BUF_SIZE);
}

static uint8_t ESPCAM_Peek(uint8_t offset)
{
    uint8_t idx = (uint8_t)((s_rx_tail + offset) % ESPCAM_RX_BUF_SIZE);
    return s_rx_buf[idx];
}

static void ESPCAM_Consume(uint8_t count)
{
    s_rx_tail = (uint8_t)((s_rx_tail + count) % ESPCAM_RX_BUF_SIZE);
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)(USART_ReceiveData(USART2) & 0xFFU);
        ESPCAM_PushByte(data);
    }

    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART2);
    }
}

void ESPCAM_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 = USART2_TX */
    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    /* PA3 = USART2_RX (pull-up avoids floating noise if ESP-CAM is disconnected) */
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = baudrate;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART2, &uart);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_cmd = ESPCAM_CMD_STOP;
    s_speed = 0U;
    s_connected = 0U;
    s_last_rx_ms = 0U;
    s_packet_count = 0U;
}

static void ESPCAM_SendByte(uint8_t byte)
{
    USART_SendData(USART2, (uint16_t)byte);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
    {
    }
}

void ESPCAM_SendDistance(float distance_cm)
{
    uint16_t raw;
    uint8_t hi;
    uint8_t lo;
    uint8_t chk;

    if ((distance_cm >= 0.0f) && (distance_cm <= 500.0f))
    {
        raw = (uint16_t)((distance_cm * 10.0f) + 0.5f);
    }
    else
    {
        raw = 0xFFFFU;
    }

    hi  = (uint8_t)((raw >> 8) & 0xFFU);
    lo  = (uint8_t)(raw & 0xFFU);
    chk = (uint8_t)((hi + lo) & 0xFFU);

    ESPCAM_SendByte(ESPCAM_DIST_HEADER);
    ESPCAM_SendByte(hi);
    ESPCAM_SendByte(lo);
    ESPCAM_SendByte(chk);
}

void ESPCAM_Update(uint32_t now_ms)
{
    while (ESPCAM_Available() >= 4U)
    {
        uint8_t header = ESPCAM_Peek(0U);

        if (header != ESPCAM_PACKET_HEADER)
        {
            ESPCAM_Consume(1U);
            continue;
        }

        {
            uint8_t cmd = ESPCAM_Peek(1U);
            uint8_t speed = ESPCAM_Peek(2U);
            uint8_t chk = ESPCAM_Peek(3U);
            uint8_t expected = (uint8_t)((cmd + speed) & 0xFFU);

            if ((chk == expected) &&
                (cmd <= (uint8_t)ESPCAM_CMD_TURN_RIGHT) &&
                (speed <= 100U))
            {
                s_cmd = (ESPCAM_Cmd_t)cmd;
                s_speed = speed;
                s_last_rx_ms = now_ms;
                s_connected = 1U;
                s_packet_count++;
                ESPCAM_Consume(4U);
            }
            else
            {
                /* False header in text stream; advance one byte to resync */
                ESPCAM_Consume(1U);
            }
        }
    }

    if ((s_connected != 0U) &&
        ((uint32_t)(now_ms - s_last_rx_ms) >= ESPCAM_CMD_TIMEOUT_MS))
    {
        s_connected = 0U;
        s_cmd = ESPCAM_CMD_STOP;
        s_speed = 0U;
    }
}

ESPCAM_Cmd_t ESPCAM_GetCommand(void)
{
    return s_cmd;
}

uint8_t ESPCAM_GetSpeed(void)
{
    return s_speed;
}

uint8_t ESPCAM_IsConnected(void)
{
    return s_connected;
}

uint32_t ESPCAM_GetPacketCount(void)
{
    return s_packet_count;
}
