#ifndef TEST_CMSIS_OS2_H
#define TEST_CMSIS_OS2_H
#include <stdint.h>
typedef void *osSemaphoreId_t;
typedef void *osMessageQueueId_t;
typedef int32_t osStatus_t;
#define osOK 0
#define osWaitForever 0xffffffffu
osStatus_t osSemaphoreAcquire(osSemaphoreId_t, uint32_t);
osStatus_t osSemaphoreRelease(osSemaphoreId_t);
osStatus_t osMessageQueuePut(osMessageQueueId_t, const void *, uint8_t, uint32_t);
osStatus_t osMessageQueueGet(osMessageQueueId_t, void *, uint8_t *, uint32_t);
uint32_t osMessageQueueGetCount(osMessageQueueId_t);
void osDelay(uint32_t);
#endif
