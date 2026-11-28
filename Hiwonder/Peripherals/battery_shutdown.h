#ifndef __BATTERY_SHUTDOWN_H_
#define __BATTERY_SHUTDOWN_H_

#include <stdint.h>

typedef struct {
    volatile uint8_t monitor_ready;
    volatile uint8_t locked_out;
} BatteryShutdownStateTypeDef;

void battery_shutdown_init(BatteryShutdownStateTypeDef *state);
uint8_t battery_shutdown_update(BatteryShutdownStateTypeDef *state,
                                uint16_t pack_voltage_mv,
                                uint16_t shutdown_threshold_mv,
                                uint8_t sample_valid);
uint8_t battery_shutdown_commands_allowed(
    const BatteryShutdownStateTypeDef *state);

#endif
