#ifndef IMU_STARTUP_POLICY_H
#define IMU_STARTUP_POLICY_H

#include <stdint.h>

enum {
    IMU_STARTUP_OK = 0u,
    IMU_STARTUP_TASK_ALLOCATION_FAILED = 1u,
    IMU_STARTUP_DEVICE_FAILED = 2u,
};

typedef struct {
    uint8_t task_allocated;
    uint8_t core_ready;
    uint8_t initialization_complete;
    uint8_t failure_code;
} ImuStartupPolicy;

void imu_startup_policy_init(ImuStartupPolicy *policy);
void imu_startup_policy_set_task_allocated(ImuStartupPolicy *policy, uint8_t allocated);
void imu_startup_policy_set_core_ready(ImuStartupPolicy *policy);
uint8_t imu_startup_policy_may_initialize(const ImuStartupPolicy *policy);
void imu_startup_policy_record_initialization(ImuStartupPolicy *policy, uint8_t success);

#endif
