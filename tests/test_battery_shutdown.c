#include "battery_shutdown.h"

#include <assert.h>

static unsigned power_disconnect_calls;
static uint8_t power_disconnect(void *context, BatteryShutdownReason reason)
{
    (void)context;
    assert(reason == BATTERY_SHUTDOWN_REASON_HOST ||
           reason == BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE);
    ++power_disconnect_calls;
    return 1u;
}

int main(void)
{
    BatteryShutdownStateTypeDef state;
    /* The OVONIC 3S pack must lock out at 10.5 V, above the stock 9.6 V. */
    assert(BATTERY_SHUTDOWN_DEFAULT_V3_MV == 10500u);
    BatteryShutdownConfig config = {
        BATTERY_SHUTDOWN_DEFAULT_V3_MV,
        BATTERY_SHUTDOWN_DEFAULT_PERSISTENCE_MS,
        BATTERY_SHUTDOWN_DEFAULT_GRACE_MS
    };
    battery_shutdown_init(&state);
    assert(!battery_shutdown_commands_allowed(&state));
    assert(battery_shutdown_config_valid(&config));
    assert(!battery_shutdown_update(&state, &config, 10900u, 0u, 0u));
    assert(!battery_shutdown_commands_allowed(&state));
    assert(battery_shutdown_update(&state, &config, 10900u, 1u, 0u) == 0u);
    assert(battery_shutdown_commands_allowed(&state));
    /* Equality is safe; one millivolt below threshold starts persistence. */
    assert(battery_shutdown_update(&state, &config, 10500u, 1u, 100u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10499u, 1u, 200u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10600u, 1u, 1999u) == 0u);
    assert(state.mode == BATTERY_SHUTDOWN_RUNNING);
    assert(battery_shutdown_update(&state, &config, 10499u, 1u, 2000u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10499u, 1u, 3999u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10499u, 1u, 4000u) ==
        (BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
         BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR |
         BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION));
    assert(!battery_shutdown_commands_allowed(&state));
    assert(state.mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION);
    assert(battery_shutdown_protection_started_ms(&state) == 4000u);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 5000u) == 0u);
    assert(!battery_shutdown_commands_allowed(&state));
    assert(state.mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION);
    assert(battery_shutdown_protection_started_ms(&state) == 4000u);

    battery_shutdown_init(&state);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 0u) == 0u);
    assert(battery_shutdown_request_host(&state, UINT32_MAX - 1000u) ==
        (BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
         BATTERY_SHUTDOWN_ACTION_START_LOCATOR));
    assert(battery_shutdown_request_host(&state, 0u) == 0u);
    assert(battery_shutdown_remaining_ms(&state, &config, 1000u) == 27999u);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 1000u) == 0u);
    assert(state.mode == BATTERY_SHUTDOWN_PENDING);
    assert(battery_shutdown_update(&state, &config, 10400u, 1u, 2000u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10400u, 1u, 4000u) ==
        (BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
         BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR |
         BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION));
    assert(state.reason == BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE);

    battery_shutdown_init(&state);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 0u) == 0u);
    assert(battery_shutdown_request_host(&state, 100u) != 0u);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 30099u) == 0u);
    assert(battery_shutdown_update(&state, &config, 12000u, 1u, 30100u) ==
        BATTERY_SHUTDOWN_ACTION_RETRIEVAL);
    assert(state.mode == BATTERY_SHUTDOWN_RETRIEVAL);
    assert(battery_shutdown_update(&state, &config, 10400u, 1u, 30200u) == 0u);
    assert(battery_shutdown_update(&state, &config, 10400u, 1u, 32200u) ==
        (BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
         BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR |
         BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION));
    assert(state.mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION);

    BatteryShutdownConfig invalid = {8000u, 0u, 0u};
    assert(!battery_shutdown_config_valid(&invalid));
    assert(!battery_shutdown_set_config(&state, &config, &invalid));
    BatteryPowerControlBackend unsupported = {0u, 0, 0};
    BatteryPowerControlBackend supported = {1u, power_disconnect, 0};
    assert(!battery_shutdown_request_power_disconnect(&unsupported,
        BATTERY_SHUTDOWN_REASON_HOST));
    assert(!battery_shutdown_apply_power_action(&unsupported,
        BATTERY_SHUTDOWN_ACTION_RETRIEVAL, BATTERY_SHUTDOWN_REASON_HOST));
    assert(battery_shutdown_apply_power_action(&supported,
        BATTERY_SHUTDOWN_ACTION_RETRIEVAL, BATTERY_SHUTDOWN_REASON_HOST));
    assert(battery_shutdown_apply_power_action(&supported,
        BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION,
        BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE));
    assert(!battery_shutdown_apply_power_action(&supported,
        BATTERY_SHUTDOWN_ACTION_START_LOCATOR, BATTERY_SHUTDOWN_REASON_HOST));
    assert(power_disconnect_calls == 2u);
    return 0;
}
