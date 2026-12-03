#include "stm32f10x.h"
#include "TIMER.h"
#include "SERVO.h"
#include <stdint.h>

/* ================= THAM SO GAIT ================= */

#define GAIT_PERIOD_MS       2000U
#define GAIT_UPDATE_MS         20U
#define GAIT_HALF_MS         (GAIT_PERIOD_MS / 2U)

/* Goc trung tinh: can hieu chinh theo co khi thuc te */
#define COXA_NEUTRAL          90.0f
#define FEMUR_NEUTRAL         90.0f
#define TIBIA_NEUTRAL         90.0f

/* Bien do chuyen dong thu nghiem */
#define COXA_SWING_DEG        15.0f
#define FEMUR_LIFT_DEG        10.0f
#define TIBIA_FLEX_DEG        15.0f

#define LEG_COUNT              6U
#define SERVO_COUNT_PER_DRIVER 16U

/*
 * Mapping tren MOI PCA9685:
 * Femur: channel 0,1,2
 * Coxa : channel 8,9,10
 * Tibia: channel 12,13,14
 *
 * I2C1: chan 0,1,2 cua robot
 * I2C2: chan 3,4,5 cua robot
 *
 * Gia dinh thu tu chan:
 * 0: trai truoc
 * 1: trai giua
 * 2: trai sau
 * 3: phai truoc
 * 4: phai giua
 * 5: phai sau
 *
 * Tripod A: chan 0,2,4
 * Tripod B: chan 1,3,5
 */

/* ================= TRANG THAI ================= */

volatile uint8_t gait_init_ok = 0U;
volatile uint8_t gait_error = 0U;

static const uint8_t femur_channel[3] = {0U, 1U, 2U};
static const uint8_t coxa_channel[3]  = {8U, 9U, 10U};
static const uint8_t tibia_channel[3] = {12U, 13U, 14U};

/*
 * Dau chuyen dong phu thuoc cach lap servo.
 * Mac dinh +1; can dao dau cho cac chan lap doi xung
 * neu chieu quay thuc te bi nguoc.
 */
static const float coxa_direction[LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,
    -1.0f, -1.0f, -1.0f
};

static const float femur_direction[LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,
    -1.0f, -1.0f, -1.0f
};

static const float tibia_direction[LEG_COUNT] =
{
    +1.0f, +1.0f, +1.0f,
    -1.0f, -1.0f, -1.0f
};

/* ================= HAM HO TRO ================= */

static float ClampAngle(float angle)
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

static uint8_t SetLegAngle(
    uint8_t leg,
    float femur,
    float coxa,
    float tibia)
{
    I2C_TypeDef *bus;
    uint8_t local_leg;
    uint8_t result;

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

    result = SERVO_SetAngle(
        bus,
        femur_channel[local_leg],
        ClampAngle(femur));

    if (result == 0U)
    {
        return 0U;
    }

    result = SERVO_SetAngle(
        bus,
        coxa_channel[local_leg],
        ClampAngle(coxa));

    if (result == 0U)
    {
        return 0U;
    }

    result = SERVO_SetAngle(
        bus,
        tibia_channel[local_leg],
        ClampAngle(tibia));

    return result;
}

/* ================= KHOI TAO ================= */

static uint8_t Gait_Init(void)
{
    uint8_t result;

    result = SERVO_Init(I2C1);

    if (result == 0U)
    {
        return 0U;
    }

    result = SERVO_Init(I2C2);

    if (result == 0U)
    {
        return 0U;
    }

    /*
     * Dua ca 6 chan ve vi tri trung tinh.
     * Chua bat dau di chuyen cho den khi hoan tat.
     */
    for (uint8_t leg = 0U; leg < LEG_COUNT; leg++)
    {
        result = SetLegAngle(
            leg,
            FEMUR_NEUTRAL,
            COXA_NEUTRAL,
            TIBIA_NEUTRAL);

        if (result == 0U)
        {
            return 0U;
        }
    }

    TIMER_DelayMs(1000U);

    return 1U;
}

/* ================= TRIPOD GAIT ================= */

static uint8_t Gait_Update(uint32_t time_ms)
{
    uint32_t phase_time;
    uint8_t leg;
    uint8_t tripod_a;
    float phase;
    float coxa_offset;
    float femur_lift;
    float tibia_flex;

    /*
     * Chu ky lap lai tu 0 den GAIT_PERIOD_MS - 1.
     */
    phase_time = time_ms % GAIT_PERIOD_MS;

    for (leg = 0U; leg < LEG_COUNT; leg++)
    {
        /*
         * Tripod A: chan 0, 2, 4
         * Tripod B: chan 1, 3, 5
         */
        tripod_a = ((leg == 0U) ||
                    (leg == 2U) ||
                    (leg == 4U)) ? 1U : 0U;

        /*
         * Hai nhom lech pha 180 do.
         */
        if (tripod_a != 0U)
        {
            phase = (float)phase_time /
                    (float)GAIT_PERIOD_MS;
        }
        else
        {
            phase = (float)((phase_time + GAIT_HALF_MS)
                            % GAIT_PERIOD_MS) /
                    (float)GAIT_PERIOD_MS;
        }

        /*
         * Pha 0.0 -> 0.5: swing
         * Pha 0.5 -> 1.0: stance
         *
         * Dung quy dao tam giac de thu nghiem.
         * Chuyen dong chua duoc toi uu theo IK.
         */
        if (phase < 0.5f)
        {
            float swing_phase = phase * 2.0f;

            coxa_offset =
                COXA_SWING_DEG *
                (1.0f - 2.0f * swing_phase);

            /*
             * Nang chan trong swing:
             * nang len o giua pha, ha xuong o hai dau.
             */
            if (swing_phase < 0.5f)
            {
                femur_lift =
                    FEMUR_LIFT_DEG * swing_phase * 2.0f;

                tibia_flex =
                    TIBIA_FLEX_DEG * swing_phase * 2.0f;
            }
            else
            {
                femur_lift =
                    FEMUR_LIFT_DEG * (2.0f - swing_phase * 2.0f);

                tibia_flex =
                    TIBIA_FLEX_DEG * (2.0f - swing_phase * 2.0f);
            }
        }
        else
        {
            float stance_phase = (phase - 0.5f) * 2.0f;

            /*
             * Chan dang chong dat:
             * dua coxa ve theo chieu nguoc lai.
             */
            coxa_offset =
                COXA_SWING_DEG *
                (-1.0f + 2.0f * stance_phase);

            femur_lift = 0.0f;
            tibia_flex = 0.0f;
        }

        if (SetLegAngle(
                leg,
                FEMUR_NEUTRAL +
                    femur_direction[leg] * femur_lift,
                COXA_NEUTRAL +
                    coxa_direction[leg] * coxa_offset,
                TIBIA_NEUTRAL +
                    tibia_direction[leg] * tibia_flex) == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

/* ================= MAIN ================= */

int main(void)
{
    uint32_t elapsed_ms = 0U;

    TIMER_Init();

    gait_init_ok = Gait_Init();

    if (gait_init_ok == 0U)
    {
        gait_error = 1U;

        while (1)
        {
            /* Loi khoi tao PCA9685 hoac servo */
        }
    }

    while (1)
    {
        if (Gait_Update(elapsed_ms) == 0U)
        {
            gait_error = 1U;

            while (1)
            {
                /* Loi giao tiep I2C */
            }
        }

        TIMER_DelayMs(GAIT_UPDATE_MS);
        elapsed_ms += GAIT_UPDATE_MS;
    }
}