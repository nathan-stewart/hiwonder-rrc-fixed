#include "imu_startup_policy.h"

void imu_startup_policy_init(ImuStartupPolicy *policy)
{
    if(policy == 0) return;
    policy->task_allocated = 0u;
    policy->core_ready = 0u;
    policy->initialization_complete = 0u;
    policy->failure_code = IMU_STARTUP_OK;
}

void imu_startup_policy_set_task_allocated(ImuStartupPolicy *policy, uint8_t allocated)
{
    if(policy == 0) return;
    policy->task_allocated = allocated != 0u;
    if(!policy->task_allocated) {
        policy->failure_code = IMU_STARTUP_TASK_ALLOCATION_FAILED;
        policy->initialization_complete = 1u;
    }
}

void imu_startup_policy_set_core_ready(ImuStartupPolicy *policy)
{
    if(policy != 0) policy->core_ready = 1u;
}

uint8_t imu_startup_policy_may_initialize(const ImuStartupPolicy *policy)
{
    return policy != 0 && policy->task_allocated && policy->core_ready &&
        !policy->initialization_complete && policy->failure_code == IMU_STARTUP_OK;
}

void imu_startup_policy_record_initialization(ImuStartupPolicy *policy, uint8_t success)
{
    if(policy == 0) return;
    policy->initialization_complete = 1u;
    if(!success) policy->failure_code = IMU_STARTUP_DEVICE_FAILED;
}
