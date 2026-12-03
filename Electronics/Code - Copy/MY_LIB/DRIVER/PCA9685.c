#include "PCA9685.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_i2c.h"
#include "TIMER.h"

/* PCA9685 registers */
#define REG_MODE1           0x00U
#define REG_MODE2           0x01U
#define REG_LED0_ON_L       0x06U
#define REG_PRESCALE        0xFEU

/* MODE1 bits */
#define MODE1_SLEEP         0x10U
#define MODE1_AI            0x20U
#define MODE1_RESTART       0x80U

/* MODE2 bits */
#define MODE2_OUTDRV        0x04U

#define PCA_OSC_CLOCK       25000000UL
#define I2C_TIMEOUT         100000UL

/* Diagnostic variables for Keil Watch */
volatile uint8_t pca_error_step = 0U;
volatile uint8_t pca_error_reg = 0U;
volatile uint8_t pca_debug_i2c_stage = 0U;
volatile uint8_t pca_debug_bus = 0U;

/*
 * Error codes:
 * 0  = no error
 * 1  = invalid I2C peripheral
 * 2  = bus busy timeout
 * 3  = START timeout
 * 4  = address NACK / address timeout
 * 5  = register transmission timeout
 * 6  = data transmission timeout
 * 7  = invalid channel or PWM value
 * 10 = invalid prescaler
 * 11 = PCA9685 initialization write failed
 */

static uint8_t PCA9685_IsValidI2C(I2C_TypeDef *I2Cx)
{
    if ((I2Cx == I2C1) || (I2Cx == I2C2))
    {
        return 1U;
    }

    return 0U;
}

static void PCA9685_GPIO_Init(I2C_TypeDef *I2Cx)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOB,
        ENABLE
    );

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    if (I2Cx == I2C1)
    {
        RCC_APB1PeriphClockCmd(
            RCC_APB1Periph_I2C1,
            ENABLE
        );

        GPIO_InitStructure.GPIO_Pin =
            GPIO_Pin_6 | GPIO_Pin_7;
    }
    else
    {
        RCC_APB1PeriphClockCmd(
            RCC_APB1Periph_I2C2,
            ENABLE
        );

        GPIO_InitStructure.GPIO_Pin =
            GPIO_Pin_10 | GPIO_Pin_11;
    }

    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

static void PCA9685_I2C_Init(I2C_TypeDef *I2Cx)
{
    I2C_InitTypeDef I2C_InitStructure;

    PCA9685_GPIO_Init(I2Cx);

    I2C_Cmd(I2Cx, DISABLE);
    I2C_DeInit(I2Cx);

    I2C_InitStructure.I2C_ClockSpeed = 100000U;
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00U;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress =
        I2C_AcknowledgedAddress_7bit;

    I2C_Init(I2Cx, &I2C_InitStructure);
    I2C_Cmd(I2Cx, ENABLE);
}

/*
 * Wait for a standard SPL I2C flag.
 * Return 1 when flag reaches expected state.
 */
static uint8_t PCA9685_WaitFlag(
    I2C_TypeDef *I2Cx,
    uint32_t flag,
    FlagStatus expected
)
{
    uint32_t timeout = I2C_TIMEOUT;

    while (I2C_GetFlagStatus(I2Cx, flag) != expected)
    {
        if (I2C_GetFlagStatus(I2Cx, I2C_FLAG_AF) != RESET)
        {
            I2C_ClearFlag(I2Cx, I2C_FLAG_AF);
            return 0U;
        }

        if (--timeout == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

/*
 * Write one register to PCA9685 using SPL APIs only.
 */
static uint8_t PCA9685_WriteReg(
    I2C_TypeDef *I2Cx,
    uint8_t reg,
    uint8_t data
)
{
    uint32_t timeout;

    pca_error_reg = reg;
    pca_debug_i2c_stage = 0U;

    if (!PCA9685_IsValidI2C(I2Cx))
    {
        pca_error_step = 1U;
        return 0U;
    }

    pca_debug_bus = (I2Cx == I2C1) ? 1U : 2U;

    /* Stage 1: wait until bus is idle */
    pca_debug_i2c_stage = 1U;
    timeout = I2C_TIMEOUT;

    while (I2C_GetFlagStatus(I2Cx, I2C_FLAG_BUSY) != RESET)
    {
        if (--timeout == 0U)
        {
            pca_error_step = 2U;
            return 0U;
        }
    }

    /* Stage 2: generate START */
    pca_debug_i2c_stage = 2U;
    I2C_GenerateSTART(I2Cx, ENABLE);

    if (!PCA9685_WaitFlag(
            I2Cx, I2C_FLAG_SB, SET))
    {
        pca_error_step = 3U;
        I2C_GenerateSTOP(I2Cx, ENABLE);
        return 0U;
    }

    /* Stage 3: send 7-bit address in SPL format */
    pca_debug_i2c_stage = 3U;

    I2C_Send7bitAddress(
        I2Cx,
        (uint8_t)(PCA9685_ADDR << 1),
        I2C_Direction_Transmitter
    );

    /*
     * I2C_CheckEvent uses the SPL event-check mechanism,
     * which also clears ADDR when the address is accepted.
     */
    timeout = I2C_TIMEOUT;

    while (!I2C_CheckEvent(
        I2Cx,
        I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if (I2C_GetFlagStatus(I2Cx, I2C_FLAG_AF) != RESET)
        {
            I2C_ClearFlag(I2Cx, I2C_FLAG_AF);
            pca_error_step = 4U;
            I2C_GenerateSTOP(I2Cx, ENABLE);
            return 0U;
        }

        if (--timeout == 0U)
        {
            pca_error_step = 4U;
            I2C_GenerateSTOP(I2Cx, ENABLE);
            return 0U;
        }
    }

    /* Stage 4: send register address */
    pca_debug_i2c_stage = 4U;
    I2C_SendData(I2Cx, reg);

    if (!PCA9685_WaitFlag(
            I2Cx, I2C_FLAG_TXE, SET))
    {
        pca_error_step = 5U;
        I2C_GenerateSTOP(I2Cx, ENABLE);
        return 0U;
    }

    /* Stage 5: send register data */
    pca_debug_i2c_stage = 5U;
    I2C_SendData(I2Cx, data);

    if (!PCA9685_WaitFlag(
            I2Cx, I2C_FLAG_BTF, SET))
    {
        pca_error_step = 6U;
        I2C_GenerateSTOP(I2Cx, ENABLE);
        return 0U;
    }

    /* Stage 6: generate STOP */
    I2C_GenerateSTOP(I2Cx, ENABLE);
    pca_debug_i2c_stage = 6U;

    return 1U;
}

uint8_t PCA9685_Init(I2C_TypeDef *I2Cx)
{
    uint32_t prescale;

    if (!PCA9685_IsValidI2C(I2Cx))
    {
        pca_error_step = 1U;
        return 0U;
    }

    pca_error_step = 0U;
    pca_error_reg = 0U;
    pca_debug_i2c_stage = 0U;
    pca_debug_bus = (I2Cx == I2C1) ? 1U : 2U;

    PCA9685_I2C_Init(I2Cx);

    /*
     * PCA9685 prescaler:
     * round(25 MHz / (4096 * 50 Hz)) - 1
     * Approximately 121 for 50 Hz.
     */
    prescale =
        (PCA_OSC_CLOCK + ((PCA9685_PWM_RES *
                           PCA9685_PWM_FREQ) / 2U)) /
        (PCA9685_PWM_RES * PCA9685_PWM_FREQ);

    if (prescale == 0U)
    {
        pca_error_step = 10U;
        return 0U;
    }

    prescale--;

    if (prescale > 255U)
    {
        pca_error_step = 10U;
        return 0U;
    }

    /* Sleep before changing prescaler */
    if (!PCA9685_WriteReg(
            I2Cx, REG_MODE1,
            MODE1_SLEEP | MODE1_AI))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Configure output driver */
    if (!PCA9685_WriteReg(
            I2Cx, REG_MODE2, MODE2_OUTDRV))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Set PWM prescaler */
    if (!PCA9685_WriteReg(
            I2Cx, REG_PRESCALE, (uint8_t)prescale))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Wake oscillator and enable auto-increment */
    if (!PCA9685_WriteReg(
            I2Cx, REG_MODE1, MODE1_AI))
    {
        pca_error_step = 11U;
        return 0U;
    }

    TIMER_DelayMs(5U);

    /* Restart PWM */
    if (!PCA9685_WriteReg(
            I2Cx, REG_MODE1,
            MODE1_RESTART | MODE1_AI))
    {
        pca_error_step = 11U;
        return 0U;
    }

    TIMER_DelayMs(1U);

    pca_error_step = 0U;

    return 1U;
}

uint8_t PCA9685_SetPWM(
    I2C_TypeDef *I2Cx,
    uint8_t channel,
    uint16_t on,
    uint16_t off
)
{
    uint8_t reg;

    if (!PCA9685_IsValidI2C(I2Cx))
    {
        pca_error_step = 1U;
        return 0U;
    }

    if ((channel >= PCA9685_CHANNELS) ||
        (on >= PCA9685_PWM_RES) ||
        (off >= PCA9685_PWM_RES))
    {
        pca_error_step = 7U;
        return 0U;
    }

    reg = (uint8_t)(
        REG_LED0_ON_L + (4U * channel)
    );

    if (!PCA9685_WriteReg(
            I2Cx, reg, (uint8_t)(on & 0xFFU)))
    {
        return 0U;
    }

    if (!PCA9685_WriteReg(
            I2Cx, (uint8_t)(reg + 1U),
            (uint8_t)((on >> 8) & 0x0FU)))
    {
        return 0U;
    }

    if (!PCA9685_WriteReg(
            I2Cx, (uint8_t)(reg + 2U),
            (uint8_t)(off & 0xFFU)))
    {
        return 0U;
    }

    if (!PCA9685_WriteReg(
            I2Cx, (uint8_t)(reg + 3U),
            (uint8_t)((off >> 8) & 0x0FU)))
    {
        return 0U;
    }

    pca_error_step = 0U;

    return 1U;
}