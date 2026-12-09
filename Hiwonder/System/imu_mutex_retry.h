#ifndef IMU_MUTEX_RETRY_H
#define IMU_MUTEX_RETRY_H

#include <stdint.h>

typedef int (*ImuMutexTryAcquire)(void *context, uint32_t timeout_ms);
typedef void (*ImuMutexRetryDelay)(void *context, uint32_t delay_ms);

enum {
    IMU_MUTEX_RETRY_ACQUIRED = 0,
    IMU_MUTEX_RETRY_CONTENDED = 1,
    IMU_MUTEX_RETRY_ERROR = 2,
};

/* Acquire at most max_attempts times. Callback result: 0=acquired,
 * 1=timed out due to contention, any other value=non-retryable error. */
uint8_t imu_mutex_acquire_bounded(ImuMutexTryAcquire acquire,
                                  ImuMutexRetryDelay delay, void *context,
                                  uint8_t max_attempts, uint32_t timeout_ms,
                                  uint32_t retry_delay_ms,
                                  uint32_t *contention_count);

#endif
