#ifndef __BATTERY_SHUTDOWN_H_
#define __BATTERY_SHUTDOWN_H_

#include <stdint.h>

typedef enum {
    BATTERY_SHUTDOWN_RUNNING = 0,
    BATTERY_SHUTDOWN_PENDING = 1,
    BATTERY_SHUTDOWN_RETRIEVAL = 2,
    BATTERY_SHUTDOWN_BATTERY_PROTECTION = 3
} BatteryShutdownMode;

typedef enum {
    BATTERY_SHUTDOWN_REASON_NONE = 0,
    BATTERY_SHUTDOWN_REASON_HOST = 1,
    BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE = 2
} BatteryShutdownReason;

typedef struct {
    uint16_t v3_threshold_mv;
    uint32_t undervoltage_persistence_ms;
    uint32_t pi_shutdown_grace_ms;
} BatteryShutdownConfig;

typedef struct {
    BatteryShutdownMode mode;
    BatteryShutdownReason reason;
    uint32_t below_since_ms;
    uint32_t shutdown_started_ms;
    uint32_t protection_started_ms;
    uint8_t below_timing;
    uint8_t monitor_ready;
    uint8_t motor_lockout;
} BatteryShutdownStateTypeDef;

typedef struct {
    uint8_t supported;
    uint8_t (*disconnect)(void *context, BatteryShutdownReason reason);
    void *context;
} BatteryPowerControlBackend;

enum {
    BATTERY_SHUTDOWN_ACTION_NONE = 0,
    BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT = 1u << 0,
    BATTERY_SHUTDOWN_ACTION_START_LOCATOR = 1u << 1,
    BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR = 1u << 2,
    BATTERY_SHUTDOWN_ACTION_RETRIEVAL = 1u << 3,
    BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION = 1u << 4
};

#define BATTERY_SHUTDOWN_DEFAULT_V3_MV 10500u
#define BATTERY_SHUTDOWN_DEFAULT_PERSISTENCE_MS 2000u
#define BATTERY_SHUTDOWN_DEFAULT_GRACE_MS 30000u

void battery_shutdown_init(BatteryShutdownStateTypeDef *state);
uint8_t battery_shutdown_config_valid(const BatteryShutdownConfig *config);
uint8_t battery_shutdown_set_config(BatteryShutdownStateTypeDef *state,
                                    BatteryShutdownConfig *config,
                                    const BatteryShutdownConfig *requested);
uint8_t battery_shutdown_request_host(BatteryShutdownStateTypeDef *state,
                                      uint32_t now_ms);
uint8_t battery_shutdown_update(BatteryShutdownStateTypeDef *state,
                                const BatteryShutdownConfig *config,
                                uint16_t voltage_mv, uint8_t sample_valid,
                                uint32_t now_ms);
uint32_t battery_shutdown_remaining_ms(const BatteryShutdownStateTypeDef *state,
                                       const BatteryShutdownConfig *config,
                                       uint32_t now_ms);
uint32_t battery_shutdown_protection_started_ms(
    const BatteryShutdownStateTypeDef *state);
uint8_t battery_shutdown_commands_allowed(
    const BatteryShutdownStateTypeDef *state);
uint8_t battery_shutdown_request_power_disconnect(
    const BatteryPowerControlBackend *backend, BatteryShutdownReason reason);
uint8_t battery_shutdown_apply_power_action(
    const BatteryPowerControlBackend *backend, uint8_t actions,
    BatteryShutdownReason reason);

#endif
