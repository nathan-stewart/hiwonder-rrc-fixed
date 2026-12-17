#include <assert.h>
#include "imu_runtime.h"
#include "qmi8658.h"

static void transient_failure_and_freshness(void)
{
    ImuRuntime runtime = {0};
    imu_runtime_arm(&runtime, 1000u);
    assert(imu_runtime_sample_age(&runtime, 1000u) == UINT32_MAX);
    assert(!imu_runtime_operational(&runtime, IMU_STATE_ACQUIRING, 1000u));
    imu_runtime_note_sample(&runtime, 1010u, false);
    assert(!imu_runtime_note_failure(&runtime, IMU_FAULT_NO_DATA, QMI_READ_NO_DATA, 0u, false));
    assert(runtime.consecutive_failures == 1u);
    assert(imu_runtime_operational(&runtime, IMU_STATE_ACQUIRING, 1050u));
    imu_runtime_note_sample(&runtime, 1060u, false);
    assert(runtime.consecutive_failures == 0u && runtime.successes == 0u);
    assert(imu_runtime_sample_age(&runtime, 1159u) == 99u);
    assert(imu_runtime_operational(&runtime, IMU_STATE_ACQUIRING, 1159u));
    assert(!imu_runtime_operational(&runtime, IMU_STATE_ACQUIRING, 1160u));
}

static void persistent_timeout_is_bounded(void)
{
    ImuRuntime runtime = {0};
    imu_runtime_arm(&runtime, 0u);
    imu_runtime_note_sample(&runtime, 10u, false);
    uint64_t now = 50u;
    assert(imu_runtime_note_failure(&runtime, IMU_FAULT_STATUS_READ, QMI_READ_STATUS,
                                    0x20u, true));
    uint8_t state = imu_runtime_backoff(&runtime, now);
    const uint32_t delays[] = {100u, 500u, 2000u};
    for(unsigned i = 0u; i < IMU_RECOVERY_LIMIT; ++i) {
        assert(state == IMU_STATE_DEGRADED);
        assert(!imu_runtime_accept_irq(state));
        now += delays[i];
        assert(!imu_runtime_retry_due(&runtime, state, now - 1u));
        assert(imu_runtime_retry_due(&runtime, state, now));
        imu_runtime_begin_recovery(&runtime);
        /* Bus clear and reconfiguration completed, but no native sample followed. */
        imu_runtime_arm(&runtime, now);
        assert(!imu_runtime_operational(&runtime, IMU_STATE_RECOVERING, now));
        assert(!imu_runtime_sample_overdue(&runtime, now + IMU_SAMPLE_FRESH_MS - 1u));
        now += IMU_SAMPLE_FRESH_MS;
        assert(imu_runtime_sample_overdue(&runtime, now));
        state = imu_runtime_backoff(&runtime, now);
    }
    assert(state == IMU_STATE_FAILED);
    assert(!imu_runtime_accept_irq(state));
    assert(!imu_runtime_retry_due(&runtime, state, now + 60000u));
    assert(runtime.attempts == 3u && runtime.successes == 0u);
    assert(runtime.discontinuities == 1u);
    assert(runtime.last_driver_error == QMI_READ_STATUS);
    assert(runtime.last_failure_hal_error == 0x20u);
    assert(imu_runtime_sample_age(&runtime, now) > 2500u);
}

static void read_failure_recovers_only_on_sample(uint8_t stage, int error)
{
    ImuRuntime runtime = {0};
    imu_runtime_note_sample(&runtime, 100u, false);
    assert(imu_runtime_note_failure(&runtime, stage, error, 0x20u, true));
    assert(imu_runtime_backoff(&runtime, 120u) == IMU_STATE_DEGRADED);
    assert(imu_runtime_retry_due(&runtime, IMU_STATE_DEGRADED, 220u));
    imu_runtime_begin_recovery(&runtime);
    imu_runtime_arm(&runtime, 280u);
    assert(!imu_runtime_operational(&runtime, IMU_STATE_RECOVERING, 280u));
    imu_runtime_note_sample(&runtime, 290u, true);
    assert(imu_runtime_operational(&runtime, IMU_STATE_ACQUIRING, 291u));
    assert(runtime.attempts == 1u && runtime.successes == 1u);
    assert(runtime.consecutive_failures == 0u && runtime.attempts_in_episode == 0u);
    assert(runtime.discontinuities == 1u);
    assert(runtime.last_failure_stage == stage);
    assert(runtime.last_driver_error == error);
}

static void disable_cancels_recovery(void)
{
    ImuRuntime runtime = {0};
    const uint8_t states[] = {IMU_STATE_DEGRADED, IMU_STATE_RECOVERING, IMU_STATE_SETTLING, IMU_STATE_ACQUIRING};
    for(unsigned i = 0u; i < sizeof(states); ++i) {
        assert(imu_runtime_backoff(&runtime, 0u) == IMU_STATE_DEGRADED);
        uint8_t state = imu_lifecycle_result(states[i], IMU_COMMAND_DISABLE, 0u);
        assert(state == IMU_STATE_DISABLED);
        assert(!imu_runtime_accept_irq(state));
        assert(!imu_runtime_retry_due(&runtime, state, 10000u));
    }
}

static void settling_requires_time_and_consecutive_samples(void)
{
    ImuSettling state = {0};
    for(uint64_t i = 0; i < 34; ++i)
        assert(!imu_settling_note(&state, i * 8942u));
    assert(imu_settling_note(&state, 34u * 8942u));

    state.count = 0u; /* A failed acquisition invalidates the entire streak. */
    assert(!imu_settling_note(&state, 900000u));
    for(uint64_t i = 1; i < 31; ++i)
        assert(!imu_settling_note(&state, 900000u + i * 10000u));
    assert(imu_settling_note(&state, 1210000u));
    ImuRuntime runtime = {0};
    assert(!imu_runtime_operational(&runtime, IMU_STATE_SETTLING, 1210u));
}

static void first_sample_has_its_own_deadline(void)
{
    const uint64_t enable = 1000000u;
    assert(imu_startup_action(enable, enable + 10000u, true, false) == IMU_STARTUP_SERVICE_EDGE);
    assert(imu_startup_action(enable, enable + 150000u, false, false) == IMU_STARTUP_WAIT);
    assert(imu_startup_action(enable, enable + 150000u, true, false) == IMU_STARTUP_SERVICE_EDGE);
    assert(imu_startup_action(enable, enable + 250000u, true, true) == IMU_STARTUP_SERVICE_EDGE);
    assert(imu_startup_action(enable, enable + 250000u, false, false) == IMU_STARTUP_EXPIRED);
    assert(imu_startup_action(enable, enable + 1000u, false, true) == IMU_STARTUP_CLEAR_ASSERTED);
    ImuRuntime runtime = {0};
    imu_runtime_arm(&runtime, 1000u);
    runtime.sample_since_arm = true;
    runtime.last_sample_ms = 1150u; /* First coherent, still settling. */
    assert(!imu_runtime_sample_overdue(&runtime, 1249u));
    assert(imu_runtime_sample_overdue(&runtime, 1250u));
    assert(imu_runtime_note_failure(&runtime, IMU_FAULT_STATUS_READ, -2, 32u, true));
    assert(runtime.last_failure_stage == IMU_FAULT_STATUS_READ);
}

int main(void)
{
    transient_failure_and_freshness();
    persistent_timeout_is_bounded();
    read_failure_recovers_only_on_sample(IMU_FAULT_STATUS_READ, QMI_READ_STATUS);
    read_failure_recovers_only_on_sample(IMU_FAULT_BURST, QMI_READ_BURST);
    disable_cancels_recovery();
    first_sample_has_its_own_deadline();
    settling_requires_time_and_consecutive_samples();
    return 0;
}
