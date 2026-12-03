#include "HEXAPOD.h"
#include "SERVO.h"
#include "PCA9685.h"
#include "TIMER.h"
#include <math.h>

#define HEXAPOD_PI                  3.14159265f
#define HEXAPOD_OBS_CONFIRM_COUNT   2U
#define HEXAPOD_RECOVERY_COOLDOWN   500U

/*
 * PCA9685 channel assignment on BOTH I2C1 (Right) and I2C2 (Left):
 *   local leg 0 (Front): Tibia=0, Femur=4, Coxa=8
 *   local leg 1 (Mid)  : Tibia=1, Femur=5, Coxa=9
 *   local leg 2 (Rear) : Tibia=2, Femur=6, Coxa=10
 */
static const uint8_t s_tibia_channel[3] = {0U, 1U, 2U};
static const uint8_t s_femur_channel[3] = {4U, 5U, 6U};
static const uint8_t s_coxa_channel[3]  = {8U, 9U, 10U};

/*
 * Physical servo mounting direction signs:
 *   coxa_dir  : +1 means positive angle offset swings foot FORWARD.
 *   femur_dir : +1 means positive angle offset lifts femur UPWARD.
 *   tibia_dir : +1 means positive angle offset tucks/lifts tibia UPWARD.
 * Flip any individual leg's sign if its servo horn rotates opposite on hardware.
 */
static const float s_coxa_dir[HEXAPOD_LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,   /* Right: Front, Mid, Rear (I2C1) */
    -1.0f, -1.0f, -1.0f    /* Left : Front, Mid, Rear (I2C2) */
};

static const float s_femur_dir[HEXAPOD_LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,
    -1.0f, -1.0f, -1.0f
};

static const float s_tibia_dir[HEXAPOD_LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,
    -1.0f, -1.0f, -1.0f
};

/*
 * Per-servo mechanical neutral trim (degrees).
 * Leg 0 (Right Front) offset +20 deg forward along +s_coxa_dir[0].
 */
static const float s_coxa_trim[HEXAPOD_LEG_COUNT]  = {+43.0f, +5.0f, +5.0f, +15.0f, +5.0f, 0.0f};
static const float s_femur_trim[HEXAPOD_LEG_COUNT] = {+18.0f, -10.0f, +10.0f, -18.0f, -8.0f, +23.0f};
static const float s_tibia_trim[HEXAPOD_LEG_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

/* Per-leg motion amplitudes (middle legs 1 & 4 capped < 15 deg) */
static const float s_coxa_swing_deg[HEXAPOD_LEG_COUNT] =
{
    HEXAPOD_COXA_SWING_DEG,
    HEXAPOD_MID_COXA_SWING_DEG,
    HEXAPOD_COXA_SWING_DEG,
    HEXAPOD_COXA_SWING_DEG,
    HEXAPOD_MID_COXA_SWING_DEG,
    HEXAPOD_COXA_SWING_DEG
};

static const float s_femur_lift_deg[HEXAPOD_LEG_COUNT] =
{
    HEXAPOD_FEMUR_LIFT_DEG,
    HEXAPOD_MID_FEMUR_LIFT_DEG,
    HEXAPOD_FEMUR_LIFT_DEG,
    HEXAPOD_FEMUR_LIFT_DEG,
    HEXAPOD_MID_FEMUR_LIFT_DEG,
    HEXAPOD_FEMUR_LIFT_DEG
};

static const float s_tibia_flex_deg[HEXAPOD_LEG_COUNT] =
{
    HEXAPOD_TIBIA_FLEX_DEG,
    HEXAPOD_MID_TIBIA_FLEX_DEG,
    HEXAPOD_TIBIA_FLEX_DEG,
    HEXAPOD_TIBIA_FLEX_DEG,
    HEXAPOD_MID_TIBIA_FLEX_DEG,
    HEXAPOD_TIBIA_FLEX_DEG
};

/* Gait state */
static float s_gait_phase = 0.0f;
static float s_stride_blend = 0.0f;
static uint8_t s_last_speed = 50U;
static ESPCAM_Cmd_t s_active_cmd = ESPCAM_CMD_STOP;
static uint32_t s_last_update_ms = 0U;

/* Current smoothed joint angles (degrees) */
static float s_cur_coxa[HEXAPOD_LEG_COUNT];
static float s_cur_femur[HEXAPOD_LEG_COUNT];
static float s_cur_tibia[HEXAPOD_LEG_COUNT];

/* Obstacle state */
static uint8_t s_obs_hits = 0U;
static uint8_t s_obs_clear_hits = 0U;
static uint8_t s_obstacle_blocked = 0U;

/* Diagnostics & recovery */
static uint32_t s_i2c_error_count = 0U;
static uint32_t s_last_recovery_ms = 0U;

static float HEXAPOD_ClampAngle(float angle)
{
    if (angle < 0.0f)
    {
        return 0.0f;
    }
    if (angle > 180.0f)
    {
        return 180.0f;
    }
    return angle;
}

static uint8_t HEXAPOD_SetLegAngles(
    uint8_t leg,
    float coxa_deg,
    float femur_deg,
    float tibia_deg
)
{
    I2C_TypeDef *bus;
    uint8_t local_leg;
    uint8_t ok;

    if (leg < 3U)
    {
        bus = I2C1;
        local_leg = leg;
    }
    else
    {
        bus = I2C2;
        local_leg = (uint8_t)(leg - 3U);
    }

    ok = SERVO_SetAngle(bus, s_tibia_channel[local_leg], HEXAPOD_ClampAngle(tibia_deg));
    if (ok == 0U)
    {
        return 0U;
    }

    ok = SERVO_SetAngle(bus, s_femur_channel[local_leg], HEXAPOD_ClampAngle(femur_deg));
    if (ok == 0U)
    {
        return 0U;
    }

    ok = SERVO_SetAngle(bus, s_coxa_channel[local_leg], HEXAPOD_ClampAngle(coxa_deg));
    return ok;
}

static void HEXAPOD_HandleI2CFault(uint32_t now_ms)
{
    s_i2c_error_count++;

    if ((uint32_t)(now_ms - s_last_recovery_ms) >= HEXAPOD_RECOVERY_COOLDOWN)
    {
        s_last_recovery_ms = now_ms;
        (void)PCA9685_RecoverBus(I2C1);
        SERVO_InvalidateCache(I2C1);
        (void)PCA9685_RecoverBus(I2C2);
        SERVO_InvalidateCache(I2C2);
    }
}

static void HEXAPOD_UpdateObstacleState(float distance_cm)
{
    if ((distance_cm > 0.0f) && (distance_cm < HEXAPOD_OBSTACLE_STOP_CM))
    {
        s_obs_clear_hits = 0U;
        if (s_obs_hits < HEXAPOD_OBS_CONFIRM_COUNT)
        {
            s_obs_hits++;
        }
        if (s_obs_hits >= HEXAPOD_OBS_CONFIRM_COUNT)
        {
            s_obstacle_blocked = 1U;
        }
    }
    else if ((distance_cm < 0.0f) || (distance_cm > HEXAPOD_OBSTACLE_CLEAR_CM))
    {
        s_obs_hits = 0U;
        if (s_obs_clear_hits < HEXAPOD_OBS_CONFIRM_COUNT)
        {
            s_obs_clear_hits++;
        }
        if (s_obs_clear_hits >= HEXAPOD_OBS_CONFIRM_COUNT)
        {
            s_obstacle_blocked = 0U;
        }
    }
}

static float HEXAPOD_SmoothAngle(float current, float target, float dt_ms)
{
    float scale = dt_ms / (float)HEXAPOD_UPDATE_MS;
    float alpha = HEXAPOD_SMOOTH_ALPHA * scale;
    float max_step = HEXAPOD_MAX_STEP_DEG * scale;
    float delta;

    if (alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    delta = (target - current) * alpha;

    if (delta > max_step)
    {
        delta = max_step;
    }
    else if (delta < -max_step)
    {
        delta = -max_step;
    }

    return current + delta;
}

/*
 * Compute continuous C-infinity tripod leg trajectory offsets for phase in [0.0, 1.0):
 *   Coxa : -cos(2*pi*phase) -> zero horizontal velocity at lift-off (0.0) and
 *          touch-down (0.5), eliminating swing/stance acceleration discontinuities.
 *   Lift : sin^2(pi*2*phase) during swing [0.0, 0.5) -> smooth bell profile with
 *          zero vertical velocity at lift-off and soft-landing deceleration at contact.
 */
static void HEXAPOD_EvaluateTrajectory(
    float phase,
    float *coxa_norm,
    float *lift_norm
)
{
    *coxa_norm = -cosf(2.0f * HEXAPOD_PI * phase);

    if (phase < 0.5f)
    {
        float s = phase * 2.0f;
        float half = sinf(HEXAPOD_PI * s);
        *lift_norm = half * half;
    }
    else
    {
        *lift_norm = 0.0f;
    }
}

static float HEXAPOD_GetMotionSign(ESPCAM_Cmd_t cmd, uint8_t leg)
{
    uint8_t is_right = (leg < 3U) ? 1U : 0U;

    switch (cmd)
    {
        case ESPCAM_CMD_FORWARD:
            return +1.0f;

        case ESPCAM_CMD_BACKWARD:
            return -1.0f;

        case ESPCAM_CMD_TURN_LEFT:
            return (is_right != 0U) ? +1.0f : -1.0f;

        case ESPCAM_CMD_TURN_RIGHT:
            return (is_right != 0U) ? -1.0f : +1.0f;

        case ESPCAM_CMD_STOP:
        default:
            return 0.0f;
    }
}

static float HEXAPOD_ComputePeriodMs(uint8_t speed)
{
    float clamped;

    if (speed == 0U)
    {
        return HEXAPOD_PERIOD_MAX_MS;
    }

    clamped = (speed > 100U) ? 100.0f : (float)speed;
    return HEXAPOD_PERIOD_MAX_MS -
           (((clamped - 1.0f) / 99.0f) *
            (HEXAPOD_PERIOD_MAX_MS - HEXAPOD_PERIOD_MIN_MS));
}

uint8_t HEXAPOD_StandNeutral(void)
{
    uint8_t leg;
    uint8_t all_ok = 1U;

    for (leg = 0U; leg < HEXAPOD_LEG_COUNT; leg++)
    {
        s_cur_coxa[leg]  = HEXAPOD_COXA_NEUTRAL + s_coxa_trim[leg];
        s_cur_femur[leg] = HEXAPOD_FEMUR_NEUTRAL + s_femur_trim[leg];
        s_cur_tibia[leg] = HEXAPOD_TIBIA_NEUTRAL + s_tibia_trim[leg];

        if (HEXAPOD_SetLegAngles(
                leg,
                s_cur_coxa[leg],
                s_cur_femur[leg],
                s_cur_tibia[leg]) == 0U)
        {
            all_ok = 0U;
        }
    }

    return all_ok;
}

uint8_t HEXAPOD_Init(void)
{
    uint8_t ok_right;
    uint8_t ok_left;

    ok_right = SERVO_Init(I2C1);
    ok_left  = SERVO_Init(I2C2);

    s_gait_phase = 0.0f;
    s_stride_blend = 0.0f;
    s_active_cmd = ESPCAM_CMD_STOP;
    s_last_update_ms = TIMER_GetMs();
    s_obs_hits = 0U;
    s_obs_clear_hits = 0U;
    s_obstacle_blocked = 0U;
    s_i2c_error_count = 0U;
    s_last_recovery_ms = 0U;

    if ((ok_right == 0U) || (ok_left == 0U))
    {
        return 0U;
    }

    if (HEXAPOD_StandNeutral() == 0U)
    {
        return 0U;
    }

    TIMER_DelayMs(600U);
    s_last_update_ms = TIMER_GetMs();

    return 1U;
}

uint8_t HEXAPOD_Update(
    uint32_t now_ms,
    ESPCAM_Cmd_t cmd,
    uint8_t speed,
    float distance_cm
)
{
    uint32_t dt_ms;
    ESPCAM_Cmd_t target_cmd;
    float blend_step;
    uint8_t leg;
    uint8_t all_ok = 1U;

    dt_ms = (uint32_t)(now_ms - s_last_update_ms);
    if (dt_ms == 0U)
    {
        return 1U;
    }
    if (dt_ms > 100U)
    {
        dt_ms = 100U;
    }
    s_last_update_ms = now_ms;

    HEXAPOD_UpdateObstacleState(distance_cm);

    target_cmd = cmd;
    if (speed == 0U)
    {
        target_cmd = ESPCAM_CMD_STOP;
    }
    if ((s_obstacle_blocked != 0U) && (target_cmd == ESPCAM_CMD_FORWARD))
    {
        target_cmd = ESPCAM_CMD_STOP;
    }

    blend_step = (float)dt_ms / HEXAPOD_BLEND_TIME_MS;

    if (s_active_cmd == ESPCAM_CMD_STOP)
    {
        if (target_cmd != ESPCAM_CMD_STOP)
        {
            s_active_cmd = target_cmd;
            s_gait_phase = 0.0f;
        }
        else
        {
            s_stride_blend = 0.0f;
        }
    }
    else if (target_cmd == s_active_cmd)
    {
        s_stride_blend += blend_step;
        if (s_stride_blend > 1.0f)
        {
            s_stride_blend = 1.0f;
        }
    }
    else
    {
        /* Smoothly ramp stride to 0 before stopping or reversing direction */
        s_stride_blend -= blend_step;
        if (s_stride_blend <= 0.0f)
        {
            s_stride_blend = 0.0f;
            s_active_cmd = target_cmd;
            if (s_active_cmd != ESPCAM_CMD_STOP)
            {
                s_gait_phase = 0.0f;
            }
        }
    }

    if ((s_active_cmd != ESPCAM_CMD_STOP) && (s_stride_blend > 0.0f))
    {
        float period_ms;
        if (speed > 0U)
        {
            s_last_speed = speed;
        }
        period_ms = HEXAPOD_ComputePeriodMs(s_last_speed);
        s_gait_phase += (float)dt_ms / period_ms;
        if (s_gait_phase >= 1.0f)
        {
            s_gait_phase -= floorf(s_gait_phase);
        }
    }

    for (leg = 0U; leg < HEXAPOD_LEG_COUNT; leg++)
    {
        float leg_phase;
        float coxa_norm = 0.0f;
        float lift_norm = 0.0f;
        float motion_sign;
        float coxa_deg;
        float femur_deg;
        float tibia_deg;

        /*
         * Tripod A: legs 0, 2, 4 (Right-Front, Right-Rear, Left-Mid)
         * Tripod B: legs 1, 3, 5 (Right-Mid, Left-Front, Left-Rear)
         */
        if ((leg == 0U) || (leg == 2U) || (leg == 4U))
        {
            leg_phase = s_gait_phase;
        }
        else
        {
            leg_phase = s_gait_phase + 0.5f;
            if (leg_phase >= 1.0f)
            {
                leg_phase -= 1.0f;
            }
        }

        if ((s_active_cmd != ESPCAM_CMD_STOP) && (s_stride_blend > 0.0f))
        {
            HEXAPOD_EvaluateTrajectory(leg_phase, &coxa_norm, &lift_norm);
        }

        motion_sign = HEXAPOD_GetMotionSign(s_active_cmd, leg);

        coxa_deg = HEXAPOD_COXA_NEUTRAL + s_coxa_trim[leg] +
                   (s_coxa_dir[leg] * motion_sign * s_stride_blend *
                    s_coxa_swing_deg[leg] * coxa_norm);

        femur_deg = HEXAPOD_FEMUR_NEUTRAL + s_femur_trim[leg] +
                    (s_femur_dir[leg] * s_stride_blend *
                     s_femur_lift_deg[leg] * lift_norm);

        tibia_deg = HEXAPOD_TIBIA_NEUTRAL + s_tibia_trim[leg] +
                    (s_tibia_dir[leg] * s_stride_blend *
                     s_tibia_flex_deg[leg] * lift_norm);

        s_cur_coxa[leg]  = HEXAPOD_SmoothAngle(s_cur_coxa[leg],  coxa_deg,  (float)dt_ms);
        s_cur_femur[leg] = HEXAPOD_SmoothAngle(s_cur_femur[leg], femur_deg, (float)dt_ms);
        s_cur_tibia[leg] = HEXAPOD_SmoothAngle(s_cur_tibia[leg], tibia_deg, (float)dt_ms);

        if (HEXAPOD_SetLegAngles(
                leg,
                s_cur_coxa[leg],
                s_cur_femur[leg],
                s_cur_tibia[leg]) == 0U)
        {
            all_ok = 0U;
        }
    }

    if (all_ok == 0U)
    {
        HEXAPOD_HandleI2CFault(now_ms);
    }

    return all_ok;
}

uint8_t HEXAPOD_IsObstacleBlocked(void)
{
    return s_obstacle_blocked;
}

ESPCAM_Cmd_t HEXAPOD_GetActiveCommand(void)
{
    return s_active_cmd;
}

uint32_t HEXAPOD_GetI2CErrorCount(void)
{
    return s_i2c_error_count;
}
