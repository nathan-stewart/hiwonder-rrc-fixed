#include "battery_shutdown.h"

void battery_shutdown_init(BatteryShutdownStateTypeDef *state)
{
    state->monitor_ready = 0u;
    state->locked_out = 0u;
}

uint8_t battery_shutdown_update(BatteryShutdownStateTypeDef *state,
                                uint16_t pack_voltage_mv,
                                uint16_t shutdown_threshold_mv,
                                uint8_t sample_valid)
{
    if(!sample_valid || state->locked_out) {
        return 0u;
    }

    if(pack_voltage_mv <= shutdown_threshold_mv) {
        /* Latch before marking the monitor ready, so startup stays fail-closed. */
        state->locked_out = 1u;
        state->monitor_ready = 1u;
        return 1u;
    }

    state->monitor_ready = 1u;
    return 0u;
}

uint8_t battery_shutdown_commands_allowed(
    const BatteryShutdownStateTypeDef *state)
{
    return state->monitor_ready && !state->locked_out;
}
