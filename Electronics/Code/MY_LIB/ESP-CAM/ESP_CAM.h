#ifndef __ESP_CAM_H
#define __ESP_CAM_H

#include "stm32f10x.h"
#include <stdint.h>

/*
 * ESP32-CAM UART2 interface on STM32F103C8T6:
 *   PA2 (USART2_TX) -> ESP-CAM U0R (RX)
 *   PA3 (USART2_RX) <- ESP-CAM U0T (TX)
 *   Baudrate: 115200 (8N1)
 *
 * 4-byte command packet from MATLAB -> ESP-CAM (UDP 4210) -> STM32 (UART2):
 *   [0xAA][cmd][speed][checksum]
 *   checksum = (cmd + speed) & 0xFF
 */

#define ESPCAM_DEFAULT_BAUD      115200U
#define ESPCAM_PACKET_HEADER     0xAAU
#define ESPCAM_DIST_HEADER       0xBBU
#define ESPCAM_CMD_TIMEOUT_MS    1000U

typedef enum
{
    ESPCAM_CMD_STOP       = 0U,
    ESPCAM_CMD_FORWARD    = 1U,
    ESPCAM_CMD_BACKWARD   = 2U,
    ESPCAM_CMD_TURN_LEFT  = 3U,
    ESPCAM_CMD_TURN_RIGHT = 4U
} ESPCAM_Cmd_t;

void ESPCAM_Init(uint32_t baudrate);
void ESPCAM_Update(uint32_t now_ms);
void ESPCAM_SendDistance(float distance_cm);

ESPCAM_Cmd_t ESPCAM_GetCommand(void);
uint8_t ESPCAM_GetSpeed(void);
uint8_t ESPCAM_IsConnected(void);
uint32_t ESPCAM_GetPacketCount(void);

#endif
