#include <assert.h>
#include "imu_startup_policy.h"
#include "imu_mutex_retry.h"

typedef struct {
    int results[4];
    uint8_t result_count;
    uint8_t attempts;
    uint8_t delays;
} RetryMock;

static int acquire_mock(void *context, uint32_t timeout_ms)
{
    RetryMock *mock = context;
    assert(timeout_ms == 15u);
    int result = mock->results[mock->attempts++];
    return result;
}

static void delay_mock(void *context, uint32_t delay_ms)
{
    RetryMock *mock = context;
    assert(delay_ms == 25u);
    ++mock->delays;
}

int main(void)
{
    ImuStartupPolicy policy;
    imu_startup_policy_init(&policy);
    imu_startup_policy_set_task_allocated(&policy, 0u);
    imu_startup_policy_set_core_ready(&policy);
    assert(policy.core_ready);
    assert(policy.failure_code == IMU_STARTUP_TASK_ALLOCATION_FAILED);
    assert(!imu_startup_policy_may_initialize(&policy));

    imu_startup_policy_init(&policy);
    imu_startup_policy_set_task_allocated(&policy, 1u);
    assert(!imu_startup_policy_may_initialize(&policy));
    imu_startup_policy_set_core_ready(&policy);
    assert(imu_startup_policy_may_initialize(&policy));
    imu_startup_policy_record_initialization(&policy, 0u);
    assert(policy.core_ready);
    assert(policy.failure_code == IMU_STARTUP_DEVICE_FAILED);
    assert(!imu_startup_policy_may_initialize(&policy));

    imu_startup_policy_init(&policy);
    imu_startup_policy_set_task_allocated(&policy, 1u);
    imu_startup_policy_set_core_ready(&policy);
    imu_startup_policy_record_initialization(&policy, 1u);
    assert(policy.failure_code == IMU_STARTUP_OK);
    assert(!imu_startup_policy_may_initialize(&policy));

    RetryMock retry = { .results = {1, 1, 0}, .result_count = 3 };
    uint32_t contentions = 0u;
    assert(imu_mutex_acquire_bounded(acquire_mock, delay_mock, &retry, 3u,
        15u, 25u, &contentions) == IMU_MUTEX_RETRY_ACQUIRED);
    assert(retry.attempts == 3u && retry.delays == 2u && contentions == 2u);

    retry = (RetryMock){ .results = {1, 1, 1}, .result_count = 3 };
    contentions = 0u;
    assert(imu_mutex_acquire_bounded(acquire_mock, delay_mock, &retry, 3u,
        15u, 25u, &contentions) == IMU_MUTEX_RETRY_CONTENDED);
    assert(retry.attempts == 3u && retry.delays == 2u && contentions == 3u);

    retry = (RetryMock){ .results = {-1}, .result_count = 1 };
    contentions = 0u;
    assert(imu_mutex_acquire_bounded(acquire_mock, delay_mock, &retry, 3u,
        15u, 25u, &contentions) == IMU_MUTEX_RETRY_ERROR);
    assert(retry.attempts == 1u && retry.delays == 0u && contentions == 0u);
    return 0;
}
