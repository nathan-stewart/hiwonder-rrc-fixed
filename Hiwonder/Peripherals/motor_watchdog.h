#ifndef __MOTOR_WATCHDOG_H_
#define __MOTOR_WATCHDOG_H_

#include <stdint.h>

#define MOTOR_WATCHDOG_TIMEOUT_MS 500u

typedef struct {
    volatile uint32_t last_valid_command_ms;
    volatile uint32_t timeout_count;
    volatile uint8_t armed;
    volatile uint8_t timed_out;
} MotorWatchdogTypeDef;

void motor_watchdog_init(MotorWatchdogTypeDef *watchdog, uint32_t now_ms);
void motor_watchdog_refresh(MotorWatchdogTypeDef *watchdog, uint32_t now_ms);
void motor_watchdog_disarm(MotorWatchdogTypeDef *watchdog);
uint8_t motor_watchdog_expire(MotorWatchdogTypeDef *watchdog,
                              uint32_t now_ms);

#endif
