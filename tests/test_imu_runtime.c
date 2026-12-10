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
    const uint8_t states[] = {IMU_STATE_DEGRADED, IMU_STATE_RECOVERING};
    for(unsigned i = 0u; i < sizeof(states); ++i) {
        assert(imu_runtime_backoff(&runtime, 0u) == IMU_STATE_DEGRADED);
        uint8_t state = imu_lifecycle_result(states[i], IMU_COMMAND_DISABLE, 0u);
        assert(state == IMU_STATE_DISABLED);
        assert(!imu_runtime_accept_irq(state));
        assert(!imu_runtime_retry_due(&runtime, state, 10000u));
    }
}

int main(void)
{
    transient_failure_and_freshness();
    persistent_timeout_is_bounded();
    read_failure_recovers_only_on_sample(IMU_FAULT_STATUS_READ, QMI_READ_STATUS);
    read_failure_recovers_only_on_sample(IMU_FAULT_BURST, QMI_READ_BURST);
    disable_cancels_recovery();
    return 0;
}
