#include <assert.h>
#include "imu_commands.h"

int main(void)
{
    uint8_t ids[4] = {0x68, 0x68, 0x05, 0x05};
    uint32_t errors[4] = {0, 0, 0, 0};
    assert(imu_identify_mpu6050(ids, errors) == 0);
    assert(imu_identify_qmi8658(ids, errors) == 2);
    errors[0] = 4; errors[2] = 4;
    assert(imu_identify_mpu6050(ids, errors) == 1);
    assert(imu_identify_qmi8658(ids, errors) == 3);
    errors[1] = 4; errors[3] = 4;
    assert(imu_identify_mpu6050(ids, errors) == -1);
    assert(imu_identify_qmi8658(ids, errors) == -1);

    uint8_t state = IMU_STATE_DORMANT;
    /* Dormant boot and retained read-only status query. */
    assert(imu_lifecycle_result(state, IMU_COMMAND_GET_STATUS, 0) == IMU_STATE_DORMANT);
    /* Failed identification/init remains retryable and non-operational. */
    state = imu_lifecycle_result(state, IMU_COMMAND_ENABLE, 0x10);
    assert(state == IMU_STATE_FAILED);
    state = imu_lifecycle_result(state, IMU_COMMAND_ENABLE, 0);
    assert(state == IMU_STATE_ACQUIRING);
    /* Repeated enable is idempotent; disable then repeated disable is safe. */
    assert(imu_lifecycle_result(state, IMU_COMMAND_ENABLE, 0) == IMU_STATE_ACQUIRING);
    state = imu_lifecycle_result(state, IMU_COMMAND_DISABLE, 0);
    assert(state == IMU_STATE_DISABLED);
    state = imu_lifecycle_result(state, IMU_COMMAND_DISABLE, 0);
    assert(state == IMU_STATE_DISABLED);
    /* A failed low-power transition remains visible as failure. */
    assert(imu_lifecycle_result(state, IMU_COMMAND_DISABLE, 1) == IMU_STATE_FAILED);
    return 0;
}
