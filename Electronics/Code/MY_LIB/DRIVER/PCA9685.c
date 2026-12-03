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
#define I2C_TIMEOUT         15000UL

/* Diagnostic variables for Keil Watch */
volatile uint8_t pca_error_step = 0U;
volatile uint8_t pca_error_reg = 0U;
volatile uint8_t pca_debug_i2c_stage = 0U;
volatile uint8_t pca_debug_bus = 0U;

static uint8_t PCA9685_IsValidI2C(I2C_TypeDef *I2Cx)
{
    if ((I2Cx == I2C1) || (I2Cx == I2C2))
    {
        return 1U;
    }

    return 0U;
}

static void PCA9685_BusPulseDelay(void)
{
    volatile uint32_t i;
    for (i = 0U; i < 100U; i++)
    {
        __NOP();
    }
}

/*
 * Release a stuck I2C slave holding SDA low by clocking up to 9 SCL pulses
 * followed by a STOP condition before enabling the hardware I2C peripheral.
 */
static void PCA9685_ClearStuckBus(I2C_TypeDef *I2Cx)
{
    GPIO_InitTypeDef gpio;
    uint16_t scl_pin;
    uint16_t sda_pin;
    uint8_t i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    if (I2Cx == I2C1)
    {
        scl_pin = GPIO_Pin_6;
        sda_pin = GPIO_Pin_7;
    }
    else
    {
        scl_pin = GPIO_Pin_10;
        sda_pin = GPIO_Pin_11;
    }

    gpio.GPIO_Pin = (uint16_t)(scl_pin | sda_pin);
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    GPIO_SetBits(GPIOB, sda_pin);
    GPIO_SetBits(GPIOB, scl_pin);
    PCA9685_BusPulseDelay();

    for (i = 0U; i < 9U; i++)
    {
        if (GPIO_ReadInputDataBit(GPIOB, sda_pin) != Bit_RESET)
        {
            break;
        }
        GPIO_ResetBits(GPIOB, scl_pin);
        PCA9685_BusPulseDelay();
        GPIO_SetBits(GPIOB, scl_pin);
        PCA9685_BusPulseDelay();
    }

    /* Generate STOP condition: SDA low -> SCL high -> SDA high */
    GPIO_ResetBits(GPIOB, scl_pin);
    PCA9685_BusPulseDelay();
    GPIO_ResetBits(GPIOB, sda_pin);
    PCA9685_BusPulseDelay();
    GPIO_SetBits(GPIOB, scl_pin);
    PCA9685_BusPulseDelay();
    GPIO_SetBits(GPIOB, sda_pin);
    PCA9685_BusPulseDelay();
}

static void PCA9685_GPIO_Init(I2C_TypeDef *I2Cx)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    if (I2Cx == I2C1)
    {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    }
    else
    {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    }

    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

static void PCA9685_I2C_Init(I2C_TypeDef *I2Cx)
{
    I2C_InitTypeDef I2C_InitStructure;

    I2C_Cmd(I2Cx, DISABLE);
    I2C_DeInit(I2Cx);

    PCA9685_ClearStuckBus(I2Cx);
    PCA9685_GPIO_Init(I2Cx);

    I2C_SoftwareResetCmd(I2Cx, ENABLE);
    I2C_SoftwareResetCmd(I2Cx, DISABLE);

    I2C_InitStructure.I2C_ClockSpeed = 200000U;
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00U;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;

    I2C_Init(I2Cx, &I2C_InitStructure);
    I2C_Cmd(I2Cx, ENABLE);
}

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

static uint8_t PCA9685_WriteRegs(
    I2C_TypeDef *I2Cx,
    uint8_t start_reg,
    const uint8_t *data,
    uint8_t len
)
{
    uint32_t timeout;
    uint8_t i;

    pca_error_reg = start_reg;
    pca_debug_i2c_stage = 0U;

    if (!PCA9685_IsValidI2C(I2Cx) || (data == 0) || (len == 0U))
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

    if (!PCA9685_WaitFlag(I2Cx, I2C_FLAG_SB, SET))
    {
        pca_error_step = 3U;
        I2C_GenerateSTOP(I2Cx, ENABLE);
        return 0U;
    }

    /* Stage 3: send 7-bit address */
    pca_debug_i2c_stage = 3U;
    I2C_Send7bitAddress(
        I2Cx,
        (uint8_t)(PCA9685_ADDR << 1),
        I2C_Direction_Transmitter
    );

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

    /* Stage 4: send starting register address */
    pca_debug_i2c_stage = 4U;
    I2C_SendData(I2Cx, start_reg);

    if (!PCA9685_WaitFlag(I2Cx, I2C_FLAG_TXE, SET))
    {
        pca_error_step = 5U;
        I2C_GenerateSTOP(I2Cx, ENABLE);
        return 0U;
    }

    /* Stage 5: burst write payload bytes using PCA9685 auto-increment */
    pca_debug_i2c_stage = 5U;

    for (i = 0U; i < len; i++)
    {
        I2C_SendData(I2Cx, data[i]);

        if (i == (uint8_t)(len - 1U))
        {
            if (!PCA9685_WaitFlag(I2Cx, I2C_FLAG_BTF, SET))
            {
                pca_error_step = 6U;
                I2C_GenerateSTOP(I2Cx, ENABLE);
                return 0U;
            }
        }
        else
        {
            if (!PCA9685_WaitFlag(I2Cx, I2C_FLAG_TXE, SET))
            {
                pca_error_step = 6U;
                I2C_GenerateSTOP(I2Cx, ENABLE);
                return 0U;
            }
        }
    }

    /* Stage 6: generate STOP */
    I2C_GenerateSTOP(I2Cx, ENABLE);
    pca_debug_i2c_stage = 6U;

    return 1U;
}

static uint8_t PCA9685_WriteReg(
    I2C_TypeDef *I2Cx,
    uint8_t reg,
    uint8_t data
)
{
    return PCA9685_WriteRegs(I2Cx, reg, &data, 1U);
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
     * round(25 MHz / (4096 * 50 Hz)) - 1 = 121
     */
    prescale =
        (PCA_OSC_CLOCK + ((PCA9685_PWM_RES * PCA9685_PWM_FREQ) / 2U)) /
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
    if (!PCA9685_WriteReg(I2Cx, REG_MODE1, MODE1_SLEEP | MODE1_AI))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Configure output driver */
    if (!PCA9685_WriteReg(I2Cx, REG_MODE2, MODE2_OUTDRV))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Set PWM prescaler */
    if (!PCA9685_WriteReg(I2Cx, REG_PRESCALE, (uint8_t)prescale))
    {
        pca_error_step = 11U;
        return 0U;
    }

    /* Wake oscillator and enable auto-increment */
    if (!PCA9685_WriteReg(I2Cx, REG_MODE1, MODE1_AI))
    {
        pca_error_step = 11U;
        return 0U;
    }

    TIMER_DelayMs(5U);

    /* Restart PWM */
    if (!PCA9685_WriteReg(I2Cx, REG_MODE1, MODE1_RESTART | MODE1_AI))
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
    uint8_t payload[4];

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

    reg = (uint8_t)(REG_LED0_ON_L + (4U * channel));
    payload[0] = (uint8_t)(on & 0xFFU);
    payload[1] = (uint8_t)((on >> 8) & 0x0FU);
    payload[2] = (uint8_t)(off & 0xFFU);
    payload[3] = (uint8_t)((off >> 8) & 0x0FU);

    if (!PCA9685_WriteRegs(I2Cx, reg, payload, 4U))
    {
        return 0U;
    }

    pca_error_step = 0U;
    return 1U;
}

uint8_t PCA9685_RecoverBus(I2C_TypeDef *I2Cx)
{
    return PCA9685_Init(I2Cx);
}
