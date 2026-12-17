#ifndef IMU_RUNTIME_H
#define IMU_RUNTIME_H

#include "imu_commands.h"
#include <stdbool.h>

enum {
    IMU_SAMPLE_FRESH_MS = 100,
    IMU_STARTUP_READY_US = 250000,
    IMU_FAILURE_LIMIT = 3,
    IMU_RECOVERY_LIMIT = 3,
    IMU_FAILED_READ_DELAY_MS = 20,
    IMU_SETTLING_US = 300000,
    IMU_SETTLING_SAMPLES = 32,
};

enum {
    IMU_FAULT_NONE, IMU_FAULT_MUTEX, IMU_FAULT_NO_SAMPLE, IMU_FAULT_DRIVER,
    IMU_FAULT_STATUS_READ, IMU_FAULT_NO_DATA, IMU_FAULT_LOCK_READ,
    IMU_FAULT_LOCK_TIMEOUT, IMU_FAULT_BURST, IMU_FAULT_UNEXPECTED_LOCK,
    IMU_FAULT_STARTUP_TIMEOUT,
};

typedef enum {
    IMU_STARTUP_WAIT, IMU_STARTUP_SERVICE_EDGE, IMU_STARTUP_CLEAR_ASSERTED,
    IMU_STARTUP_EXPIRED,
} ImuStartupAction;

static inline ImuStartupAction imu_startup_action(uint64_t engine_enable_us, uint64_t now_us,
                                                   bool edge_pending, bool unserviced_high)
{
    if(edge_pending) return IMU_STARTUP_SERVICE_EDGE;
    if(unserviced_high) return IMU_STARTUP_CLEAR_ASSERTED;
    return now_us - engine_enable_us >= IMU_STARTUP_READY_US ?
        IMU_STARTUP_EXPIRED : IMU_STARTUP_WAIT;
}

typedef struct {
    uint64_t first_us;
    uint32_t count;
} ImuSettling;

static inline bool imu_settling_note(ImuSettling *settling, uint64_t timestamp_us)
{
    if(settling->count == 0u) settling->first_us = timestamp_us;
    ++settling->count;
    return settling->count >= IMU_SETTLING_SAMPLES &&
           timestamp_us - settling->first_us >= IMU_SETTLING_US;
}

typedef struct {
    uint64_t armed_ms, last_sample_ms, last_valid_sample_ms, retry_ms;
    uint32_t consecutive_failures, attempts, successes, discontinuities;
    uint32_t last_failure_hal_error;
    int8_t last_driver_error;
    uint8_t last_failure_stage, attempts_in_episode;
    bool has_sample, sample_since_arm;
    bool has_valid_sample, valid_since_arm;
} ImuRuntime;

static inline void imu_runtime_arm(ImuRuntime *runtime, uint64_t now)
{
    runtime->armed_ms = now;
    runtime->sample_since_arm = false;
    runtime->valid_since_arm = false;
}

static inline uint32_t imu_runtime_sample_age(const ImuRuntime *runtime, uint64_t now)
{
    if(!runtime->has_valid_sample) return UINT32_MAX;
    uint64_t age = now - runtime->last_valid_sample_ms;
    return age >= UINT32_MAX ? UINT32_MAX - 1u : (uint32_t)age;
}

static inline bool imu_runtime_sample_overdue(const ImuRuntime *runtime, uint64_t now)
{
    uint64_t reference = runtime->sample_since_arm ? runtime->last_sample_ms : runtime->armed_ms;
    return now - reference >= IMU_SAMPLE_FRESH_MS;
}

static inline bool imu_runtime_operational(const ImuRuntime *runtime, uint8_t state, uint64_t now)
{
    return state == IMU_STATE_ACQUIRING && runtime->valid_since_arm &&
           !imu_runtime_sample_overdue(runtime, now);
}

static inline void imu_runtime_note_sample(ImuRuntime *runtime, uint64_t now, bool recovered)
{
    runtime->has_sample = true;
    runtime->sample_since_arm = true;
    runtime->valid_since_arm = true;
    runtime->has_valid_sample = true;
    runtime->last_valid_sample_ms = now;
    runtime->last_sample_ms = now;
    runtime->consecutive_failures = 0u;
    runtime->attempts_in_episode = 0u;
    if(recovered) ++runtime->successes;
}

static inline bool imu_runtime_note_failure(ImuRuntime *runtime, uint8_t stage,
                                           int error, uint32_t hal_error, bool ambiguous_lock)
{
    ++runtime->consecutive_failures;
    runtime->last_failure_stage = stage;
    runtime->last_driver_error = (int8_t)error;
    runtime->last_failure_hal_error = hal_error;
    return ambiguous_lock || runtime->consecutive_failures >= IMU_FAILURE_LIMIT;
}

static inline uint8_t imu_runtime_backoff(ImuRuntime *runtime, uint64_t now)
{
    const uint16_t delays_ms[IMU_RECOVERY_LIMIT] = {100u, 500u, 2000u};
    if(runtime->valid_since_arm) ++runtime->discontinuities;
    runtime->sample_since_arm = false;
    runtime->valid_since_arm = false;
    if(runtime->attempts_in_episode >= IMU_RECOVERY_LIMIT) return IMU_STATE_FAILED;
    runtime->retry_ms = now + delays_ms[runtime->attempts_in_episode];
    return IMU_STATE_DEGRADED;
}

static inline void imu_runtime_begin_recovery(ImuRuntime *runtime)
{
    ++runtime->attempts;
    ++runtime->attempts_in_episode;
}

static inline bool imu_runtime_retry_due(const ImuRuntime *runtime, uint8_t state, uint64_t now)
{
    return state == IMU_STATE_DEGRADED && now >= runtime->retry_ms;
}

static inline bool imu_runtime_accept_irq(uint8_t state)
{
    return state == IMU_STATE_ACQUIRING || state == IMU_STATE_RECOVERING ||
           state == IMU_STATE_SETTLING;
}

#endif
