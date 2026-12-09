#include "imu_mutex_retry.h"

uint8_t imu_mutex_acquire_bounded(ImuMutexTryAcquire acquire,
                                  ImuMutexRetryDelay delay, void *context,
                                  uint8_t max_attempts, uint32_t timeout_ms,
                                  uint32_t retry_delay_ms,
                                  uint32_t *contention_count)
{
    if(acquire == 0 || delay == 0 || max_attempts == 0u ||
       contention_count == 0) return IMU_MUTEX_RETRY_ERROR;

    for(uint8_t attempt = 0u; attempt < max_attempts; ++attempt) {
        int result = acquire(context, timeout_ms);
        if(result == 0) return IMU_MUTEX_RETRY_ACQUIRED;
        if(result != 1) return IMU_MUTEX_RETRY_ERROR;
        ++*contention_count;
        if(attempt + 1u < max_attempts) delay(context, retry_delay_ms);
    }
    return IMU_MUTEX_RETRY_CONTENDED;
}
