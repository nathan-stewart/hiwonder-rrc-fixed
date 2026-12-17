#include <assert.h>
#include <stdlib.h>
#include <string.h>

#include "usart.h"
#include "cmsis_os2.h"

/* Include the real transport so tests can inject HAL start/error outcomes. */
#include "../Hiwonder/Portings/packet_porting.c"

struct PacketController packet_controller;
lwmem_region_t lwmem_regions[2];
osSemaphoreId_t packet_tx_idleHandle;
osSemaphoreId_t packet_rx_not_emptyHandle;
osMessageQueueId_t packet_tx_queueHandle;
static USART_TypeDef uart1_instance;
static USART_TypeDef other_uart_instance;
static DMA_HandleTypeDef rx_dma;
UART_HandleTypeDef huart1 = {&uart1_instance, &rx_dma, 0, HAL_UART_STATE_READY};
static UART_HandleTypeDef other_uart = {&other_uart_instance, &rx_dma, 0,
                                        HAL_UART_STATE_READY};
static HAL_StatusTypeDef receive_results[8];
static size_t receive_result_count;
static size_t receive_result_index;
static HAL_StatusTypeDef abort_result = HAL_OK;
static uint32_t semaphore_releases;
static size_t freed_frames;
static void *tx_queue[64];
static size_t tx_queue_head;
static size_t tx_queue_size;
static HAL_StatusTypeDef transmit_results[8];
static size_t transmit_result_count;
static size_t transmit_result_index;

void *lwmem_malloc_ex(void *heap, void *region, size_t size)
{
    (void)heap;
    (void)region;
    return calloc(1, size);
}

void lwmem_free(void *ptr)
{
    freed_frames++;
    free(ptr);
}

void lwrb_init(lwrb_t *rb, void *buffer, size_t size)
{
    rb->buffer = buffer;
    rb->size = size;
    rb->used = 0;
}

size_t lwrb_write(lwrb_t *rb, const void *data, size_t size)
{
    size_t available = rb->size - rb->used;
    size_t written = size < available ? size : available;
    memcpy(rb->buffer + rb->used, data, written);
    rb->used += written;
    return written;
}

size_t lwrb_get_full(lwrb_t *rb) { return rb->used; }
size_t lwrb_read(lwrb_t *rb, void *dst, size_t size)
{
    size_t read = size < rb->used ? size : rb->used;
    memcpy(dst, rb->buffer, read);
    memmove(rb->buffer, rb->buffer + read, rb->used - read);
    rb->used -= read;
    return read;
}

static uint64_t clock_us;

uint64_t motor_monotonic_timestamp_us(void) { return clock_us; }

static void verify_clock_reply(void)
{
    lwrb_init(packet_controller.rx_fifo, packet_controller.rx_fifo_buffer, PACKET_RX_FIFO_BUFFER_SIZE);
    packet_controller.state = PACKET_CONTROLLER_STATE_STARTBYTE1;
    uint8_t request[] = {0xaa, 0x55, PACKET_FUNC_SYS, 6, 0x30, 1, 0x78, 0x56, 0x34, 0x12, 0};
    request[10] = checksum_crc8(request + 2, 8u);
    (void)lwrb_write(packet_controller.rx_fifo, request, sizeof(request));
    clock_us = 0x1020304050607080ULL;
    packet_recv(&packet_controller);
    assert(tx_queue_size == 1u);
    clock_us += 4200u; /* Queue residence must appear only in MCU turnaround. */
    packet_tx_start_next(0u);
    const struct PacketRawFrame *frame = packet_controller.tx_dma_buffer;
    assert(frame && frame->data_length == 22u);
    assert(frame->data_and_checksum[0] == 0x31u);
    assert(memcmp(frame->data_and_checksum + 2, request + 6, 4) == 0);
    uint8_t timestamp[8];
    rrc_clock_write_us(timestamp, clock_us - 4200u);
    assert(memcmp(frame->data_and_checksum + 6, timestamp, sizeof(timestamp)) == 0);
    rrc_clock_write_us(timestamp, clock_us);
    assert(memcmp(frame->data_and_checksum + 14, timestamp, sizeof(timestamp)) == 0);
    assert(frame->data_and_checksum[22] == checksum_crc8((uint8_t*)&frame->function, 24u));
    packet_dma_transmit_finished(&huart1);
}

osStatus_t osSemaphoreAcquire(osSemaphoreId_t semaphore, uint32_t timeout)
{ (void)semaphore; (void)timeout; return osOK; }
osStatus_t osSemaphoreRelease(osSemaphoreId_t semaphore)
{ (void)semaphore; semaphore_releases++; return osOK; }
osStatus_t osMessageQueuePut(osMessageQueueId_t queue, const void *msg,
                             uint8_t priority, uint32_t timeout)
{
    (void)queue; (void)priority; (void)timeout;
    if(tx_queue_size == 64u) return 1;
    size_t tail = (tx_queue_head + tx_queue_size) % 64u;
    memcpy(&tx_queue[tail], msg, sizeof(void *));
    tx_queue_size++;
    return osOK;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void *msg,
                             uint8_t *priority, uint32_t timeout)
{
    (void)queue; (void)priority; (void)timeout;
    if(tx_queue_size == 0u) return 1;
    memcpy(msg, &tx_queue[tx_queue_head], sizeof(void *));
    tx_queue_head = (tx_queue_head + 1u) % 64u;
    tx_queue_size--;
    return osOK;
}
uint32_t osMessageQueueGetCount(osMessageQueueId_t queue)
{ (void)queue; return (uint32_t)tx_queue_size; }
void osDelay(uint32_t ticks) { (void)ticks; }

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ (void)uart; return abort_result; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                                uint8_t *data, uint16_t size)
{
    (void)uart;
    (void)data;
    assert(size == PACKET_RX_DMA_BUFFER_SIZE);
    if(receive_result_index == receive_result_count) return HAL_OK;
    return receive_results[receive_result_index++];
}
HAL_StatusTypeDef HAL_UART_RegisterCallback(UART_HandleTypeDef *uart, int id,
                                             void (*callback)(UART_HandleTypeDef *))
{ (void)uart; (void)id; (void)callback; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_RegisterRxEventCallback(UART_HandleTypeDef *uart,
        void (*callback)(UART_HandleTypeDef *, uint16_t))
{ (void)uart; (void)callback; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart,
                                         uint8_t *data, uint16_t size)
{
    (void)uart; (void)data; (void)size;
    if(transmit_result_index == transmit_result_count) return HAL_OK;
    return transmit_results[transmit_result_index++];
}

static void set_receive_results(HAL_StatusTypeDef first,
                                HAL_StatusTypeDef second)
{
    receive_results[0] = first;
    receive_results[1] = second;
    receive_result_index = 0;
    receive_result_count = 2;
}

int main(void)
{
    packet_init();
    set_receive_results(HAL_OK, HAL_BUSY);
    packet_start_recv();
    assert(packet_rx_restart_pending == 0u);
    assert((rx_dma.interrupts_disabled & DMA_IT_HT) != 0u);

    const uint8_t partial_frame[] = {0xaa, 0x55, 0x03, 0x01};
    memcpy(packet_controller.rx_dma_buffers[0], partial_frame,
           sizeof(partial_frame));
    packet_dma_receive_event_callback(&huart1, sizeof(partial_frame));
    assert(packet_rx_restart_pending == 1u);
    assert(packet_controller.rx_fifo->used == sizeof(partial_frame));
    assert(semaphore_releases == 1u);

    /* A failed rearm remains pending; a later successful retry recovers RX. */
    packet_recover_receive();
    assert(packet_rx_restart_pending == 0u);
    assert(receive_result_index == receive_result_count);

    set_receive_results(HAL_BUSY, HAL_OK);
    packet_start_recv();
    assert(packet_rx_restart_pending == 1u);
    packet_recover_receive();
    assert(packet_rx_restart_pending == 0u);

    uint32_t errors_before = packet_rx_uart_errors;
    packet_uart_error_callblack(&other_uart);
    assert(packet_rx_uart_errors == errors_before);
    packet_uart_error_callblack(&huart1);
    assert(packet_rx_uart_errors == errors_before + 1u);
    assert(packet_rx_restart_pending == 1u);
    packet_recover_receive();
    assert(packet_rx_restart_pending == 0u);

    /* A failed DMA start has no completion callback: free that frame and
     * continue with the next queued reply instead of wedging all UART TX. */
    struct PacketRawFrame *failed = calloc(1, sizeof(*failed));
    struct PacketRawFrame *next = calloc(1, sizeof(*next));
    failed->data_length = 1u;
    next->data_length = 2u;
    packet_controller.tx_dma_buffer = NULL;
    osMessageQueuePut(packet_tx_queueHandle, &failed, 0u, 0u);
    osMessageQueuePut(packet_tx_queueHandle, &next, 0u, 0u);
    transmit_results[0] = HAL_BUSY;
    transmit_results[1] = HAL_OK;
    transmit_result_index = 0u;
    transmit_result_count = 2u;
    size_t freed_before = freed_frames;
    packet_tx_start_next(0u);
    assert(freed_frames == freed_before + 1u);
    assert(packet_controller.tx_dma_buffer == next);
    assert(tx_queue_size == 0u);
    packet_dma_transmit_finished(&huart1);
    assert(packet_controller.tx_dma_buffer == NULL);
    assert(freed_frames == freed_before + 2u);

    /* TX DMA errors have no completion callback either; discard the failed
     * frame and wake the transmitter so later responses can proceed. */
    struct PacketRawFrame *dma_failed = calloc(1, sizeof(*dma_failed));
    packet_controller.tx_dma_buffer = dma_failed;
    uint32_t idle_releases_before = semaphore_releases;
    packet_uart_error_callblack(&huart1);
    assert(packet_controller.tx_dma_buffer == NULL);
    assert(packet_tx_dma_error_drops == 1u);
    assert(semaphore_releases == idle_releases_before + 2u);

    /* Failed aborts do not falsely clear the recovery request. */
    packet_uart_error_callblack(&huart1);
    abort_result = HAL_TIMEOUT;
    packet_recover_receive();
    assert(packet_rx_restart_pending == 1u);
    abort_result = HAL_OK;
    packet_recover_receive();
    assert(packet_rx_restart_pending == 0u);

    verify_clock_reply();
    free(packet_controller.rx_fifo);
    free(packet_controller.rx_fifo_buffer);
    return 0;
}
