#include "discrete_leds.h"

#include "main.h"

#include <assert.h>
#include <stdint.h>

GPIO_TypeDef test_gpio_d;
uint32_t test_tick;

static uint32_t apply_bsrr(uint32_t odr, uint32_t bsrr)
{
    /* Match STM32 GPIO BSRR: low half sets; high half resets ODR bits. */
    uint32_t set_mask = bsrr & 0xffffu;
    uint32_t reset_mask = bsrr >> 16;
    return (odr | set_mask) & ~reset_mask;
}

static uint8_t pin_is_low(uint32_t odr, uint8_t pin)
{
    return (odr & (1u << pin)) == 0u;
}

static uint8_t pin_is_set(uint32_t odr, uint8_t pin)
{
    return (odr & (1u << pin)) != 0u;
}

int main(void)
{
    /* Actual STM32 BSRR mapping: zero brightness means HIGH/off. */
    uint32_t off = discrete_leds_gpio_bsrr(0u);
    assert(off == ((1u << 10) | (1u << 11)));
    uint32_t odr = apply_bsrr(0u, off);
    assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u));
    uint32_t led2_on = discrete_leds_gpio_bsrr(DISCRETE_LED2_MASK);
    assert(led2_on == ((1u << 26) | (1u << 11)));
    odr = apply_bsrr(odr, led2_on);
    assert(pin_is_low(odr, 10u) && pin_is_set(odr, 11u));
    uint32_t led3_on = discrete_leds_gpio_bsrr(DISCRETE_LED3_MASK);
    assert(led3_on == ((1u << 27) | (1u << 10)));
    odr = apply_bsrr(odr, led3_on);
    assert(pin_is_set(odr, 10u) && pin_is_low(odr, 11u));

    discrete_leds_init();
    odr = apply_bsrr(0u, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u)); /* initialized off */
    discrete_leds_set_slots(0u, 0u);
    for(uint8_t i = 0u; i < 30u; ++i) {
        discrete_leds_pwm_tick();
        odr = apply_bsrr(odr, test_gpio_d.BSRR);
        assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u));
    }

    discrete_leds_set_slots(1u, 0u);
    uint8_t on_ticks = 0u;
    for(uint8_t i = 0u; i < 20u; ++i) {
        discrete_leds_pwm_tick();
        odr = apply_bsrr(odr, test_gpio_d.BSRR);
        if(pin_is_low(odr, 10u)) ++on_ticks;
        assert(pin_is_set(odr, 11u));
    }
    assert(on_ticks == 1u); /* 5% average over two 100 Hz carrier cycles */

    discrete_leds_set_slots(20u, 20u);
    discrete_leds_pwm_tick();
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_low(odr, 10u));
    assert(pin_is_low(odr, 11u));
    discrete_leds_force_mask(DISCRETE_LED3_MASK);
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_low(odr, 11u));
    discrete_leds_pwm_tick();
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_low(odr, 11u));
    assert(test_gpio_d.BSRR == led3_on);
    discrete_leds_clear_force();
    discrete_leds_set_slots(0u, 0u);
    for(uint8_t i = 0u; i < 9u; ++i) discrete_leds_pwm_tick();
    discrete_leds_pwm_tick();
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u));

#ifdef PD10_PD11_HOST_DIAGNOSTIC
    /* Host set 0/0 requests electrically HIGH (off) on both outputs. */
    assert(discrete_leds_diagnostic_set(0u, 1000u));
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u));
    /* Host set 1/1 requests electrically LOW (on) on both outputs. */
    assert(discrete_leds_diagnostic_set(
        DISCRETE_LED2_MASK | DISCRETE_LED3_MASK, 1000u));
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_low(odr, 10u) && pin_is_low(odr, 11u));
    assert(discrete_leds_diagnostic_set(0u, 1000u));
    odr = apply_bsrr(odr, test_gpio_d.BSRR);
    assert(pin_is_set(odr, 10u) && pin_is_set(odr, 11u));
    discrete_leds_diagnostic_release();
#endif

    return 0;
}
