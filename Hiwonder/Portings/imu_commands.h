#ifndef IMU_COMMANDS_H
#define IMU_COMMANDS_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint16_t request_id; uint8_t operation; } ImuCommand;
enum { IMU_COMMAND_ENABLE = 1, IMU_COMMAND_DISABLE = 2, IMU_COMMAND_GET_STATUS = 3 };
enum { IMU_STATE_DORMANT = 0, IMU_STATE_INITIALIZING = 1,
       IMU_STATE_ACQUIRING = 2, IMU_STATE_DISABLED = 3, IMU_STATE_FAILED = 4,
       IMU_STATE_DEGRADED = 5, IMU_STATE_RECOVERING = 6, IMU_STATE_SETTLING = 7,
       IMU_STATE_UNKNOWN = 0xFF };
static inline int imu_identify_mpu6050(const uint8_t value[4],
                                      const uint32_t error[4])
{
    if(value[0] == 0x68u && error[0] == 0u) return 0;
    if(value[1] == 0x68u && error[1] == 0u) return 1;
    return -1;
}
static inline int imu_identify_qmi8658(const uint8_t value[4],
                                       const uint32_t error[4])
{
    if(value[2] == 0x05u && error[2] == 0u) return 2;
    if(value[3] == 0x05u && error[3] == 0u) return 3;
    return -1;
}
static inline uint8_t imu_lifecycle_result(uint8_t state, uint8_t operation,
                                           uint8_t result)
{
    if(operation == IMU_COMMAND_GET_STATUS) return state;
    if(operation == IMU_COMMAND_ENABLE)
        return state == IMU_STATE_ACQUIRING ? state :
               (result == 0u ? IMU_STATE_ACQUIRING : IMU_STATE_FAILED);
    if(operation == IMU_COMMAND_DISABLE)
        return result == 0u ? IMU_STATE_DISABLED : IMU_STATE_FAILED;
    return state;
}
#endif
