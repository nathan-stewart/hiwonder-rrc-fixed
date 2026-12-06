#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

#define GPIO_PIN_10 (1u << 10)
#define GPIO_PIN_11 (1u << 11)

typedef struct {
    volatile uint32_t BSRR;
} GPIO_TypeDef;

extern GPIO_TypeDef test_gpio_d;
#define GPIOD (&test_gpio_d)

extern uint32_t test_tick;
static inline uint32_t HAL_GetTick(void) { return test_tick; }
static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __disable_irq(void) { }
static inline void __set_PRIMASK(uint32_t value) { (void)value; }

#endif
