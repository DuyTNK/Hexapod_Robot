#ifndef __HEXAPOD_H
#define __HEXAPOD_H

#include "stm32f10x.h"
#include "ESP_CAM.h"
#include <stdint.h>

/*
 * Hexapod 18-DOF hardware mapping:
 *   Right legs (0, 1, 2) -> I2C1 (PB6=SCL, PB7=SDA)
 *   Left  legs (3, 4, 5) -> I2C2 (PB10=SCL, PB11=SDA)
 *
 *   Channels on each PCA9685:
 *     Tibia : 0, 1, 2   (Front, Mid, Rear)
 *     Femur : 4, 5, 6   (Front, Mid, Rear)
 *     Coxa  : 8, 9, 10  (Front, Mid, Rear)
 */

#define HEXAPOD_LEG_COUNT           6U
#define HEXAPOD_UPDATE_MS           20U

/* Gait timing & amplitude parameters (degrees, ms) */
#define HEXAPOD_PERIOD_MIN_MS       1000.0f
#define HEXAPOD_PERIOD_MAX_MS       2600.0f
#define HEXAPOD_BLEND_TIME_MS       300.0f

/* Per-joint smoothing (exponential filter + max step per 20 ms tick) */
#define HEXAPOD_SMOOTH_ALPHA        0.55f
#define HEXAPOD_MAX_STEP_DEG        3.0f

#define HEXAPOD_COXA_NEUTRAL        90.0f
#define HEXAPOD_FEMUR_NEUTRAL       90.0f
#define HEXAPOD_TIBIA_NEUTRAL       90.0f

#define HEXAPOD_COXA_SWING_DEG      18.0f
#define HEXAPOD_FEMUR_LIFT_DEG      18.0f
#define HEXAPOD_TIBIA_FLEX_DEG      15.0f

/* Middle legs (legs 1 & 4) restricted to < 15 deg to avoid touching front legs */
#define HEXAPOD_MID_COXA_SWING_DEG  12.0f
#define HEXAPOD_MID_FEMUR_LIFT_DEG  14.0f
#define HEXAPOD_MID_TIBIA_FLEX_DEG  14.0f

/* Obstacle avoidance thresholds (cm) */
#define HEXAPOD_OBSTACLE_STOP_CM    20.0f
#define HEXAPOD_OBSTACLE_CLEAR_CM   25.0f

typedef enum
{
    HEXAPOD_LEG_RIGHT_FRONT = 0U,
    HEXAPOD_LEG_RIGHT_MID   = 1U,
    HEXAPOD_LEG_RIGHT_REAR  = 2U,
    HEXAPOD_LEG_LEFT_FRONT  = 3U,
    HEXAPOD_LEG_LEFT_MID    = 4U,
    HEXAPOD_LEG_LEFT_REAR   = 5U
} HexapodLeg_t;

uint8_t HEXAPOD_Init(void);

/*
 * Non-blocking 50 Hz gait update.
 * Computes tripod gait with soft leg placement deceleration, blends smoothly
 * on start/stop/direction changes, and blocks forward motion if HC-SR04 sees
 * an obstacle closer than HEXAPOD_OBSTACLE_STOP_CM.
 */
uint8_t HEXAPOD_Update(
    uint32_t now_ms,
    ESPCAM_Cmd_t cmd,
    uint8_t speed,
    float distance_cm
);

uint8_t HEXAPOD_StandNeutral(void);
uint8_t HEXAPOD_IsObstacleBlocked(void);
ESPCAM_Cmd_t HEXAPOD_GetActiveCommand(void);
uint32_t HEXAPOD_GetI2CErrorCount(void);

#endif
