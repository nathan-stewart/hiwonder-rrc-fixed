#include "battery_shutdown.h"

#define UVLO_MIN_MV BATTERY_SHUTDOWN_DEFAULT_V3_MV
#define UVLO_MAX_MV 11000u
#define PERSISTENCE_MIN_MS 500u
#define PERSISTENCE_MAX_MS 60000u
#define GRACE_MIN_MS 1000u
#define GRACE_MAX_MS 600000u

void battery_shutdown_init(BatteryShutdownStateTypeDef *state)
{
    state->mode = BATTERY_SHUTDOWN_RUNNING;
    state->reason = BATTERY_SHUTDOWN_REASON_NONE;
    state->below_since_ms = 0u;
    state->shutdown_started_ms = 0u;
    state->protection_started_ms = 0u;
    state->below_timing = 0u;
    state->monitor_ready = 0u;
    state->motor_lockout = 0u;
}

uint8_t battery_shutdown_config_valid(const BatteryShutdownConfig *config)
{
    return config != 0 && config->v3_threshold_mv >= UVLO_MIN_MV &&
        config->v3_threshold_mv <= UVLO_MAX_MV &&
        config->undervoltage_persistence_ms >= PERSISTENCE_MIN_MS &&
        config->undervoltage_persistence_ms <= PERSISTENCE_MAX_MS &&
        config->pi_shutdown_grace_ms >= GRACE_MIN_MS &&
        config->pi_shutdown_grace_ms <= GRACE_MAX_MS;
}

uint8_t battery_shutdown_set_config(BatteryShutdownStateTypeDef *state,
                                    BatteryShutdownConfig *config,
                                    const BatteryShutdownConfig *requested)
{
    if(state == 0 || config == 0 || state->mode != BATTERY_SHUTDOWN_RUNNING ||
       !battery_shutdown_config_valid(requested)) return 0u;
    *config = *requested;
    return 1u;
}

uint8_t battery_shutdown_request_host(BatteryShutdownStateTypeDef *state,
                                      uint32_t now_ms)
{
    if(state == 0 || state->mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION)
        return BATTERY_SHUTDOWN_ACTION_NONE;
    if(state->mode != BATTERY_SHUTDOWN_RUNNING)
        return BATTERY_SHUTDOWN_ACTION_NONE;
    state->mode = BATTERY_SHUTDOWN_PENDING;
    state->reason = BATTERY_SHUTDOWN_REASON_HOST;
    state->shutdown_started_ms = now_ms;
    state->motor_lockout = 1u;
    return BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
           BATTERY_SHUTDOWN_ACTION_START_LOCATOR;
}

uint8_t battery_shutdown_update(BatteryShutdownStateTypeDef *state,
                                const BatteryShutdownConfig *config,
                                uint16_t voltage_mv, uint8_t sample_valid,
                                uint32_t now_ms)
{
    uint8_t actions = BATTERY_SHUTDOWN_ACTION_NONE;
    if(state == 0 || config == 0) return actions;
    if(!sample_valid) state->below_timing = 0u;
    if(sample_valid) {
        state->monitor_ready = 1u;
        if(voltage_mv < config->v3_threshold_mv) {
            if(!state->below_timing) {
                state->below_timing = 1u;
                state->below_since_ms = now_ms;
            } else if((uint32_t)(now_ms - state->below_since_ms) >=
                      config->undervoltage_persistence_ms &&
                      state->mode != BATTERY_SHUTDOWN_BATTERY_PROTECTION) {
                state->mode = BATTERY_SHUTDOWN_BATTERY_PROTECTION;
                state->reason = BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE;
                state->motor_lockout = 1u;
                state->protection_started_ms = now_ms;
                actions |= BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT |
                           BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR |
                           BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION;
            }
        } else {
            state->below_timing = 0u;
        }
    }
    if(state->mode == BATTERY_SHUTDOWN_PENDING &&
       (uint32_t)(now_ms - state->shutdown_started_ms) >=
           config->pi_shutdown_grace_ms) {
        state->mode = BATTERY_SHUTDOWN_RETRIEVAL;
        actions |= BATTERY_SHUTDOWN_ACTION_RETRIEVAL;
    }
    return actions;
}

uint32_t battery_shutdown_remaining_ms(const BatteryShutdownStateTypeDef *state,
                                       const BatteryShutdownConfig *config,
                                       uint32_t now_ms)
{
    uint32_t elapsed;
    if(state == 0 || config == 0 || state->mode != BATTERY_SHUTDOWN_PENDING)
        return 0u;
    elapsed = (uint32_t)(now_ms - state->shutdown_started_ms);
    return elapsed >= config->pi_shutdown_grace_ms ? 0u :
        config->pi_shutdown_grace_ms - elapsed;
}

uint32_t battery_shutdown_protection_started_ms(
    const BatteryShutdownStateTypeDef *state)
{
    return state != 0 ? state->protection_started_ms : 0u;
}

uint8_t battery_shutdown_commands_allowed(
    const BatteryShutdownStateTypeDef *state)
{
    return state != 0 && state->monitor_ready && !state->motor_lockout &&
        state->mode == BATTERY_SHUTDOWN_RUNNING;
}

uint8_t battery_shutdown_request_power_disconnect(
    const BatteryPowerControlBackend *backend, BatteryShutdownReason reason)
{
    if(backend == 0 || !backend->supported || backend->disconnect == 0)
        return 0u;
    return backend->disconnect(backend->context, reason) ? 1u : 0u;
}

uint8_t battery_shutdown_apply_power_action(
    const BatteryPowerControlBackend *backend, uint8_t actions,
    BatteryShutdownReason reason)
{
    if(!(actions & (BATTERY_SHUTDOWN_ACTION_RETRIEVAL |
                    BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION))) return 0u;
    return battery_shutdown_request_power_disconnect(backend, reason);
}
