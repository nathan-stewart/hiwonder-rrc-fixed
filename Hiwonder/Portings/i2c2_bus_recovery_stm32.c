#include "i2c2_bus_recovery_stm32.h"
#include "i2c.h"
#include "gpio.h"
#include "stm32f4xx_hal.h"

#define I2C2_BUS_PINS (GPIO_PIN_10 | GPIO_PIN_11)
#define I2C2_CR2_FEATURES (I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | \
                           I2C_CR2_ITERREN | I2C_CR2_DMAEN | I2C_CR2_LAST)

static void configure_bus_gpio(uint32_t mode)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = I2C2_BUS_PINS;
    gpio.Mode = mode;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    if(mode == GPIO_MODE_AF_OD) gpio.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void capture(void *context, I2c2RecoverySnapshot *snapshot)
{
    (void)context;
    snapshot->lines = (uint8_t)((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET ? 1u : 0u) |
        (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET ? 2u : 0u));
    snapshot->hal_state = (uint8_t)hi2c2.State;
    snapshot->hal_mode = (uint8_t)hi2c2.Mode;
    snapshot->hal_error = HAL_I2C_GetError(&hi2c2);
    snapshot->cr1 = (uint16_t)hi2c2.Instance->CR1;
    snapshot->cr2 = (uint16_t)hi2c2.Instance->CR2;
    /* Reading SR1 then SR2 clears ADDR on STM32F4. Record that side effect. */
    snapshot->sr1 = (uint16_t)hi2c2.Instance->SR1;
    snapshot->sr2 = (uint16_t)hi2c2.Instance->SR2;
    snapshot->addr_flag_cleared = (uint8_t)((snapshot->sr1 & I2C_SR1_ADDR) != 0u);
    snapshot->ccr = (uint16_t)hi2c2.Instance->CCR;
    snapshot->trise = (uint16_t)hi2c2.Instance->TRISE;
}

static int begin_gpio_clear(void *context)
{
    (void)context;
    __HAL_I2C_DISABLE(&hi2c2);
    /* On open-drain outputs, setting ODR high releases each line. */
    GPIOB->BSRR = I2C2_BUS_PINS;
    configure_bus_gpio(GPIO_MODE_OUTPUT_OD);
    return 0;
}

static void drive_scl_low(void *context)
{
    (void)context;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
}

static void release_scl(void *context)
{
    (void)context;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
}

static void drive_sda_low(void *context)
{
    (void)context;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
}

static void release_sda(void *context)
{
    (void)context;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
}

static uint8_t read_scl(void *context)
{
    (void)context;
    return (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET);
}

static uint8_t read_sda(void *context)
{
    (void)context;
    return (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET);
}

static void delay_ms(void *context, uint32_t delay)
{
    (void)context;
    HAL_Delay(delay);
}

static int restore_and_reinitialize(void *context)
{
    (void)context;
    uint32_t cr2_features = hi2c2.Instance->CR2 & I2C2_CR2_FEATURES;
    configure_bus_gpio(GPIO_MODE_AF_OD);
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_I2C2_FORCE_RESET();
    __DSB();
    __HAL_RCC_I2C2_RELEASE_RESET();

    /* Preserve handle links and DMA stream setup; the I2C2 reset is local. */
    hi2c2.State = HAL_I2C_STATE_READY;
    hi2c2.Mode = HAL_I2C_MODE_NONE;
    hi2c2.PreviousState = HAL_I2C_MODE_NONE;
    hi2c2.ErrorCode = HAL_I2C_ERROR_NONE;
    hi2c2.Lock = HAL_UNLOCKED;
    if(HAL_I2C_Init(&hi2c2) != HAL_OK) return -1;
    MODIFY_REG(hi2c2.Instance->CR2,
        I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN |
        I2C_CR2_DMAEN | I2C_CR2_LAST, cr2_features);
    return 0;
}

static uint32_t now_ms(void *context)
{
    (void)context;
    return HAL_GetTick();
}

uint8_t i2c2_bus_recover(uint8_t reason)
{
    static const I2c2RecoveryOps ops = {
        capture, begin_gpio_clear, drive_scl_low, release_scl,
        drive_sda_low, release_sda, read_scl, read_sda, delay_ms,
        restore_and_reinitialize,
    };
    uint32_t start = HAL_GetTick();
    return i2c2_recovery_run(&ops, (void *)0, reason, start, now_ms);
}
