#include "stm32f10x.h"
#include "misc.h"
#include "TIMER.h"
#include "CH340G.h"
#include "HC-SR04.h"
#include "ESP_CAM.h"
#include "HEXAPOD.h"
#include <stdint.h>

#define ESPCAM_DIST_PERIOD_MS   1000U
#define TELEMETRY_PERIOD_MS     1000U
#define INIT_RETRY_PERIOD_MS    1000U

/* Diagnostic variables for Keil Watch */
volatile uint8_t gait_init_ok = 0U;
volatile uint8_t gait_error = 0U;
volatile uint8_t g_dbg_cmd = 0U;
volatile uint8_t g_dbg_speed = 0U;
volatile uint8_t g_dbg_obstacle = 0U;
volatile float g_dbg_distance_cm = -1.0f;
volatile uint32_t g_dbg_packets = 0U;
volatile uint32_t g_dbg_i2c_errors = 0U;

int main(void)
{
    uint32_t last_gait_ms;
    uint32_t last_espcam_dist_ms;
    uint32_t last_telemetry_ms;
    uint32_t last_init_retry_ms;

    SystemInit();
    SystemCoreClockUpdate();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    TIMER_Init();
    CH340G_Init(115200U);
    ESPCAM_Init(ESPCAM_DEFAULT_BAUD);
    HCSR04_Init();

    gait_init_ok = HEXAPOD_Init();
    gait_error = (gait_init_ok == 0U) ? 1U : 0U;

    CH340G_SendString("HEXAPOD_READY\r\n");

    last_gait_ms = TIMER_GetMs();
    last_espcam_dist_ms = last_gait_ms;
    last_telemetry_ms = last_gait_ms;
    last_init_retry_ms = last_gait_ms;

    while (1)
    {
        uint32_t now_ms = TIMER_GetMs();

        /* 1. Poll ESP32-CAM commands arriving on USART2 (PA2/PA3) */
        ESPCAM_Update(now_ms);

        /* 2. Run non-blocking HC-SR04 ultrasonic ranging (PB0 TRIG / PB1 ECHO) */
        HCSR04_Update(now_ms);

        /* 3. Forward HC-SR04 distance to ESP-CAM over USART2 every 100 ms */
        if ((uint32_t)(now_ms - last_espcam_dist_ms) >= ESPCAM_DIST_PERIOD_MS)
        {
            last_espcam_dist_ms = now_ms;
            ESPCAM_SendDistance(HCSR04_GetLastDistanceCm());
        }

        /* 4. Optional CH340G serial telemetry for MATLAB read_HCSR04.m */
        if ((uint32_t)(now_ms - last_telemetry_ms) >= TELEMETRY_PERIOD_MS)
        {
            last_telemetry_ms = now_ms;
            CH340G_SendDistance(HCSR04_GetLastDistanceCm());
        }

        /* Retry PCA9685 initialization if servo power turned on after MCU boot */
        if (gait_init_ok == 0U)
        {
            if ((uint32_t)(now_ms - last_init_retry_ms) >= INIT_RETRY_PERIOD_MS)
            {
                last_init_retry_ms = now_ms;
                gait_init_ok = HEXAPOD_Init();
                gait_error = (gait_init_ok == 0U) ? 1U : 0U;
                last_gait_ms = TIMER_GetMs();
            }
            continue;
        }

        /* 5. Update hexapod tripod gait on a phase-locked 50 Hz (20 ms) cadence */
        if ((uint32_t)(now_ms - last_gait_ms) >= HEXAPOD_UPDATE_MS)
        {
            ESPCAM_Cmd_t cmd = ESPCAM_GetCommand();
            uint8_t speed = ESPCAM_GetSpeed();
            float dist_cm = HCSR04_GetLastDistanceCm();

            if ((uint32_t)(now_ms - last_gait_ms) > 100U)
            {
                last_gait_ms = now_ms;
            }
            else
            {
                last_gait_ms += HEXAPOD_UPDATE_MS;
            }

            if (HEXAPOD_Update(now_ms, cmd, speed, dist_cm) == 0U)
            {
                gait_error = 1U;
            }
            else
            {
                gait_error = 0U;
            }

            g_dbg_cmd = (uint8_t)HEXAPOD_GetActiveCommand();
            g_dbg_speed = speed;
            g_dbg_distance_cm = dist_cm;
            g_dbg_obstacle = HEXAPOD_IsObstacleBlocked();
            g_dbg_packets = ESPCAM_GetPacketCount();
            g_dbg_i2c_errors = HEXAPOD_GetI2CErrorCount();
        }
    }
}
