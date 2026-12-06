#include "discrete_leds.h"

#include "main.h"

#define LED2_PIN GPIO_PIN_10
#define LED3_PIN GPIO_PIN_11
#define LED_PINS (LED2_PIN | LED3_PIN)
#define PWM_CARRIER_SLOTS 10u

static volatile uint16_t duty_slots;
static volatile uint8_t pwm_phase;
static uint8_t period_led2_slots;
static uint8_t period_led3_slots;
static uint8_t led2_fraction;
static uint8_t led3_fraction;
static volatile uint8_t force_active;
static volatile uint8_t force_mask;
#ifdef PD10_PD11_HOST_DIAGNOSTIC
#define DIAGNOSTIC_OVERRIDE_MAX_MS 30000u
static volatile uint8_t diagnostic_override_active;
static volatile uint8_t diagnostic_override_mask;
static volatile uint32_t diagnostic_override_started_ms;
static volatile uint32_t diagnostic_override_duration_ms;
static volatile uint8_t diagnostic_duty_age_ms;
#endif

uint32_t discrete_leds_gpio_bsrr(uint8_t active_low_led_mask)
{
    uint32_t reset_mask = 0u;
    if(active_low_led_mask & DISCRETE_LED2_MASK) reset_mask |= LED2_PIN;
    if(active_low_led_mask & DISCRETE_LED3_MASK) reset_mask |= LED3_PIN;
    uint32_t set_mask = LED_PINS & ~reset_mask;
    /* STM32 BSRR[15:0] sets ODR; BSRR[31:16] resets ODR. */
    return (reset_mask << 16) | set_mask;
}

void discrete_leds_init(void)
{
    duty_slots = 0u;
    pwm_phase = 0u;
    period_led2_slots = 0u;
    period_led3_slots = 0u;
    led2_fraction = 0u;
    led3_fraction = 0u;
    force_active = 0u;
    force_mask = 0u;
#ifdef PD10_PD11_HOST_DIAGNOSTIC
    diagnostic_override_active = 0u;
    diagnostic_override_mask = 0u;
    diagnostic_override_started_ms = 0u;
    diagnostic_override_duration_ms = 0u;
    diagnostic_duty_age_ms = 0u;
#endif
    GPIOD->BSRR = discrete_leds_gpio_bsrr(0u);
}

void discrete_leds_set_slots(uint8_t led2_slots, uint8_t led3_slots)
{
    if(led2_slots > DISCRETE_LED_PWM_SLOTS)
        led2_slots = DISCRETE_LED_PWM_SLOTS;
    if(led3_slots > DISCRETE_LED_PWM_SLOTS)
        led3_slots = DISCRETE_LED_PWM_SLOTS;
    duty_slots = (uint16_t)led2_slots | ((uint16_t)led3_slots << 8);
    force_active = 0u;
#ifdef PD10_PD11_HOST_DIAGNOSTIC
    diagnostic_duty_age_ms = 0u;
#endif
}

void discrete_leds_force_mask(uint8_t active_low_led_mask)
{
    force_mask = active_low_led_mask &
        (DISCRETE_LED2_MASK | DISCRETE_LED3_MASK);
    force_active = 1u;
    GPIOD->BSRR = discrete_leds_gpio_bsrr(force_mask);
}

void discrete_leds_clear_force(void)
{
    force_mask = 0u;
    force_active = 0u;
}

void discrete_leds_pwm_tick(void)
{
#ifdef PD10_PD11_HOST_DIAGNOSTIC
    if(diagnostic_duty_age_ms != 0xFFu) ++diagnostic_duty_age_ms;
    if(diagnostic_override_active) {
        uint32_t now_ms = HAL_GetTick();
        if((uint32_t)(now_ms - diagnostic_override_started_ms) <
           diagnostic_override_duration_ms) {
            GPIOD->BSRR = discrete_leds_gpio_bsrr(diagnostic_override_mask);
            pwm_phase = (uint8_t)(pwm_phase + 1u);
            if(pwm_phase >= PWM_CARRIER_SLOTS) pwm_phase = 0u;
            return;
        }
        diagnostic_override_active = 0u;
        diagnostic_override_mask = 0u;
    }
#endif
    uint8_t active_mask;
    if(force_active) {
        active_mask = force_mask;
    } else {
        if(pwm_phase == 0u) {
            uint16_t slots = duty_slots;
            uint8_t led2_duty = (uint8_t)slots;
            uint8_t led3_duty = (uint8_t)(slots >> 8);
            period_led2_slots = (uint8_t)(led2_duty / 2u);
            period_led3_slots = (uint8_t)(led3_duty / 2u);
            led2_fraction = (uint8_t)(led2_fraction + (led2_duty & 1u));
            led3_fraction = (uint8_t)(led3_fraction + (led3_duty & 1u));
            if(led2_fraction >= 2u) {
                ++period_led2_slots;
                led2_fraction = (uint8_t)(led2_fraction - 2u);
            }
            if(led3_fraction >= 2u) {
                ++period_led3_slots;
                led3_fraction = (uint8_t)(led3_fraction - 2u);
            }
        }
        active_mask = 0u;
        if(pwm_phase < period_led2_slots) active_mask |= DISCRETE_LED2_MASK;
        if(pwm_phase < period_led3_slots) active_mask |= DISCRETE_LED3_MASK;
    }
    GPIOD->BSRR = discrete_leds_gpio_bsrr(active_mask);
    pwm_phase = (uint8_t)(pwm_phase + 1u);
    if(pwm_phase >= PWM_CARRIER_SLOTS) pwm_phase = 0u;
}

#ifdef PD10_PD11_HOST_DIAGNOSTIC
uint8_t discrete_leds_diagnostic_set(uint8_t active_low_mask,
                                     uint32_t duration_ms)
{
    if(duration_ms == 0u || duration_ms > DIAGNOSTIC_OVERRIDE_MAX_MS ||
       (active_low_mask & (uint8_t)~(DISCRETE_LED2_MASK | DISCRETE_LED3_MASK)))
        return 0u;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    diagnostic_override_mask = active_low_mask;
    diagnostic_override_started_ms = HAL_GetTick();
    diagnostic_override_duration_ms = duration_ms;
    diagnostic_override_active = 1u;
    GPIOD->BSRR = discrete_leds_gpio_bsrr(diagnostic_override_mask);
    __set_PRIMASK(primask);
    return 1u;
}

void discrete_leds_diagnostic_release(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    diagnostic_override_active = 0u;
    diagnostic_override_mask = 0u;
    __set_PRIMASK(primask);
}

void discrete_leds_diagnostic_snapshot(uint32_t now_ms,
                                       DiscreteLedDiagnosticSnapshot *snapshot)
{
    if(snapshot == 0) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t slots = duty_slots;
    snapshot->led2_slots = (uint8_t)slots;
    snapshot->led3_slots = (uint8_t)(slots >> 8);
    snapshot->pwm_phase = pwm_phase;
    snapshot->duty_refresh_age_ms = diagnostic_duty_age_ms;
    snapshot->override_active = diagnostic_override_active;
    snapshot->override_remaining_ms = 0u;
    if(diagnostic_override_active) {
        uint32_t elapsed_ms = now_ms - diagnostic_override_started_ms;
        if(elapsed_ms < diagnostic_override_duration_ms)
            snapshot->override_remaining_ms =
                diagnostic_override_duration_ms - elapsed_ms;
    }
    __set_PRIMASK(primask);
}
#endif
