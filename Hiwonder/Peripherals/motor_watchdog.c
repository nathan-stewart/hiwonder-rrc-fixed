#include "motor_watchdog.h"

#include <limits.h>

void motor_watchdog_init(MotorWatchdogTypeDef *watchdog, uint32_t now_ms)
{
    watchdog->last_valid_command_ms = now_ms;
    watchdog->timeout_count = 0;
    watchdog->armed = 0;
    watchdog->timed_out = 0;
}

void motor_watchdog_refresh(MotorWatchdogTypeDef *watchdog, uint32_t now_ms)
{
    watchdog->last_valid_command_ms = now_ms;
    watchdog->armed = 1;
    watchdog->timed_out = 0;
}

void motor_watchdog_disarm(MotorWatchdogTypeDef *watchdog)
{
    watchdog->armed = 0;
}

uint8_t motor_watchdog_expire(MotorWatchdogTypeDef *watchdog,
                              uint32_t now_ms)
{
    if(!watchdog->armed ||
       (uint32_t)(now_ms - watchdog->last_valid_command_ms) <
           MOTOR_WATCHDOG_TIMEOUT_MS) {
        return 0;
    }

    watchdog->armed = 0;
    watchdog->timed_out = 1;
    if(watchdog->timeout_count < UINT32_MAX) {
        ++watchdog->timeout_count;
    }
    return 1;
}
