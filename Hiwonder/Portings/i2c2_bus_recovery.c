#include "i2c2_bus_recovery.h"
#include <string.h>

#define LINE_SCL 0x01u
#define LINE_SDA 0x02u
#define PERIPHERAL_ENABLE 0x0001u
#define PERIPHERAL_START 0x0100u
#define PERIPHERAL_STOP 0x0200u
#define STATUS1_SB 0x0001u
#define STATUS1_ADDR 0x0002u
#define STATUS1_STOPF 0x0010u
#define STATUS2_MSL 0x0001u
#define STATUS2_BUSY 0x0002u
#define CLOCK_STRETCH_TIMEOUT_MS 2u
#define LINE_PHASE_MS 1u
#define BUS_CLEAR_CLOCKS 9u

static I2c2RecoveryDiagnostics last_diagnostics;
static uint8_t timeout_budget_used;
static uint32_t total_attempts;
static uint32_t total_successes;
static uint32_t total_failures;

static uint8_t peripheral_idle(const I2c2RecoverySnapshot *snapshot)
{
    const uint16_t pending = STATUS1_SB | STATUS1_ADDR | STATUS1_STOPF;
    return (uint8_t)(snapshot->hal_state == 0x20u && snapshot->hal_mode == 0u &&
        (snapshot->cr1 & PERIPHERAL_ENABLE) != 0u &&
        (snapshot->cr1 & (PERIPHERAL_START | PERIPHERAL_STOP)) == 0u &&
        (snapshot->sr1 & pending) == 0u &&
        (snapshot->sr2 & (STATUS2_MSL | STATUS2_BUSY)) == 0u);
}

static uint8_t wait_scl_high(const I2c2RecoveryOps *ops, void *context)
{
    for(uint32_t elapsed = 0u; elapsed <= CLOCK_STRETCH_TIMEOUT_MS; ++elapsed) {
        if(ops->read_scl(context)) return 1u;
        if(elapsed < CLOCK_STRETCH_TIMEOUT_MS) ops->delay_ms(context, 1u);
    }
    return 0u;
}

static uint8_t make_stop(const I2c2RecoveryOps *ops, void *context)
{
    /* STOP is SDA low-to-high while released SCL is observed high. */
    ops->drive_scl_low(context);
    ops->drive_sda_low(context);
    ops->delay_ms(context, LINE_PHASE_MS);
    ops->release_scl(context);
    if(!wait_scl_high(ops, context)) return 0u;
    ops->delay_ms(context, LINE_PHASE_MS);
    ops->release_sda(context);
    ops->delay_ms(context, LINE_PHASE_MS);
    return (uint8_t)(ops->read_scl(context) && ops->read_sda(context));
}

uint8_t i2c2_recovery_run(const I2c2RecoveryOps *ops, void *context,
                          uint8_t reason, uint32_t start_ms,
                          uint32_t (*now_ms)(void *context))
{
    uint8_t result = I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR;
    uint8_t gpio_started = 0u;
    uint8_t reinitialized = 0u;
    if(ops == 0 || ops->capture == 0 || ops->restore_and_reinitialize == 0 ||
       ops->read_scl == 0 || ops->read_sda == 0 || ops->delay_ms == 0 ||
       now_ms == 0) return I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR;

    memset(&last_diagnostics, 0, sizeof(last_diagnostics));
    last_diagnostics.reason = reason;
    ops->capture(context, &last_diagnostics.initial);

    if(last_diagnostics.initial.lines == (LINE_SCL | LINE_SDA) &&
       peripheral_idle(&last_diagnostics.initial)) {
        result = I2C2_RECOVERY_RESULT_HEALTHY;
        reinitialized = 1u;
        goto finish;
    }

    if(last_diagnostics.initial.lines == (LINE_SCL | LINE_SDA)) {
        if(ops->restore_and_reinitialize(context) == 0) {
            ops->capture(context, &last_diagnostics.final);
            if(last_diagnostics.final.lines == (LINE_SCL | LINE_SDA) &&
               peripheral_idle(&last_diagnostics.final)) {
                result = I2C2_RECOVERY_RESULT_PERIPHERAL_RESET;
                reinitialized = 1u;
            }
        }
        goto finish;
    }

    if(ops->begin_gpio_clear == 0 || ops->drive_scl_low == 0 ||
       ops->release_scl == 0 || ops->drive_sda_low == 0 ||
       ops->release_sda == 0) {
        result = I2C2_RECOVERY_RESULT_GPIO_ERROR;
        goto finish;
    }
    if(ops->begin_gpio_clear(context) != 0) {
        result = I2C2_RECOVERY_RESULT_GPIO_ERROR;
        /* GPIO setup may have partially changed the pins; always restore. */
        if(ops->restore_and_reinitialize(context) != 0)
            result = I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR;
        else
            reinitialized = 1u;
        goto finish;
    }
    gpio_started = 1u;
    ops->release_scl(context);
    ops->release_sda(context);
    if(!wait_scl_high(ops, context)) {
        result = I2C2_RECOVERY_RESULT_SCL_LOW;
        goto restore;
    }

    for(uint8_t pulse = 0u; pulse < BUS_CLEAR_CLOCKS &&
        !ops->read_sda(context); ++pulse) {
        ops->drive_scl_low(context);
        if(ops->read_scl(context)) {
            result = I2C2_RECOVERY_RESULT_GPIO_ERROR;
            goto restore;
        }
        ops->delay_ms(context, LINE_PHASE_MS);
        ops->release_scl(context);
        if(!wait_scl_high(ops, context)) {
            result = I2C2_RECOVERY_RESULT_SCL_LOW;
            goto restore;
        }
        ops->delay_ms(context, LINE_PHASE_MS);
        ++last_diagnostics.pulses;
    }

    if(!make_stop(ops, context)) {
        result = ops->read_scl(context) ? I2C2_RECOVERY_RESULT_SDA_LOW :
                                         I2C2_RECOVERY_RESULT_SCL_LOW;
        goto restore;
    }
    result = I2C2_RECOVERY_RESULT_BUS_CLEAR;

restore:
    if(gpio_started && ops->restore_and_reinitialize(context) != 0) {
        result = I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR;
        goto finish;
    }
    reinitialized = (uint8_t)(gpio_started != 0u);

finish:
    ops->capture(context, &last_diagnostics.final);
    if(reinitialized && result != I2C2_RECOVERY_RESULT_HEALTHY &&
       last_diagnostics.final.lines != (LINE_SCL | LINE_SDA)) {
        if((last_diagnostics.final.lines & LINE_SCL) == 0u)
            result = I2C2_RECOVERY_RESULT_SCL_LOW;
        else if((last_diagnostics.final.lines & LINE_SDA) == 0u)
            result = I2C2_RECOVERY_RESULT_SDA_LOW;
    }
    if(result == I2C2_RECOVERY_RESULT_HEALTHY ||
       result == I2C2_RECOVERY_RESULT_PERIPHERAL_RESET ||
       result == I2C2_RECOVERY_RESULT_BUS_CLEAR) {
        if(!peripheral_idle(&last_diagnostics.final))
            result = I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR;
    }
    last_diagnostics.result = result;
    if(result == I2C2_RECOVERY_RESULT_HEALTHY ||
       result == I2C2_RECOVERY_RESULT_PERIPHERAL_RESET ||
       result == I2C2_RECOVERY_RESULT_BUS_CLEAR)
        ++total_successes;
    else
        ++total_failures;
    ++total_attempts;
    last_diagnostics.attempts = total_attempts;
    last_diagnostics.successes = total_successes;
    last_diagnostics.failures = total_failures;
    last_diagnostics.elapsed_ms = now_ms(context) - start_ms;
    return result;
}

uint8_t i2c2_recovery_is_timeout(int hal_status, uint32_t hal_error,
                                 int timeout_status, uint32_t timeout_error)
{
    return (uint8_t)(hal_status == timeout_status ||
                     (hal_error & timeout_error) != 0u);
}

void i2c2_recovery_reset_timeout_budget(void)
{
    timeout_budget_used = 0u;
}

uint8_t i2c2_recovery_claim_timeout_budget(void)
{
    if(timeout_budget_used) return 0u;
    timeout_budget_used = 1u;
    return 1u;
}

const I2c2RecoveryDiagnostics *i2c2_recovery_diagnostics(void)
{
    return &last_diagnostics;
}
