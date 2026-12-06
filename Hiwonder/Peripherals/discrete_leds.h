#ifndef __DISCRETE_LEDS_H_
#define __DISCRETE_LEDS_H_

#include <stdint.h>

#define DISCRETE_LED2_MASK 0x01u
#define DISCRETE_LED3_MASK 0x02u
#define DISCRETE_LED_PWM_SLOTS 20u

void discrete_leds_init(void);
void discrete_leds_set_slots(uint8_t led2_slots, uint8_t led3_slots);
void discrete_leds_pwm_tick(void);
void discrete_leds_force_mask(uint8_t active_low_led_mask);
void discrete_leds_clear_force(void);

/* GPIO active-low mapping, also used by the native hardware-semantics tests. */
uint32_t discrete_leds_gpio_bsrr(uint8_t active_low_led_mask);

#ifdef PD10_PD11_HOST_DIAGNOSTIC
typedef struct {
    uint8_t led2_slots;
    uint8_t led3_slots;
    uint8_t pwm_phase;
    uint8_t duty_refresh_age_ms;
    uint8_t override_active;
    uint32_t override_remaining_ms;
} DiscreteLedDiagnosticSnapshot;

uint8_t discrete_leds_diagnostic_set(uint8_t active_low_mask,
                                     uint32_t duration_ms);
void discrete_leds_diagnostic_release(void);
void discrete_leds_diagnostic_snapshot(uint32_t now_ms,
                                       DiscreteLedDiagnosticSnapshot *snapshot);
#endif

#endif
