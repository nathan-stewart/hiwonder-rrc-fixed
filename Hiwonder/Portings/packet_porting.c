/** * @file packet_portting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief UART protocol interface implementation * @version 0.1 * @date 2023-05-23 * * @copyright Copyright (c) 2023 * */

#include "global.h"
#include "lwrb.h"
#include "usart.h"
#include "packet.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include "lwmem_porting.h"
#include "packet_handle.h"
#include "startup_diagnostics.h"
#include "checksum.h"
#include "rrc_clock_wire.h"
#include <string.h>
#include <stdbool.h>

#define PACKET_RX_FIFO_BUFFER_SIZE 2048 /* FIFO buffer length */
#define PACKET_RX_DMA_BUFFER_SIZE 256 /* Length of one DMA buffer */

/* Public variables */
struct PacketController packet_controller; /* protocol-controller instance */

/* Internal functions */
static void packet_dma_receive_event_callback(UART_HandleTypeDef *huart, uint16_t length);
static void packet_dma_transmit_finished(UART_HandleTypeDef *huart);
static int send_packet(struct PacketController *self, struct PacketRawFrame *frame);
static void packet_uart_error_callblack(UART_HandleTypeDef *huart);
static HAL_StatusTypeDef packet_arm_receive(void);
static HAL_StatusTypeDef packet_register_receive_callbacks(void);
static void packet_recover_receive(void);
static void packet_tx_start_next(uint32_t timeout);
extern uint64_t motor_monotonic_timestamp_us(void);

static void packet_clock_request(struct PacketRawFrame *frame)
{
    /* This callback runs immediately after the parser validates the request CRC. */
    uint64_t received_us = motor_monotonic_timestamp_us();
    if(frame->data_length != RRC_CLOCK_REQUEST_LENGTH ||
       frame->data_and_checksum[0] != RRC_CLOCK_REQUEST ||
       frame->data_and_checksum[1] != RRC_CLOCK_VERSION) return;

    uint8_t reply[RRC_CLOCK_REPLY_LENGTH] = { RRC_CLOCK_REPLY, RRC_CLOCK_VERSION };
    memcpy(reply + 2, frame->data_and_checksum + 2, 4);
    rrc_clock_write_us(reply + 6, received_us);
    (void)packet_transmit(&packet_controller, PACKET_FUNC_SYS, reply, sizeof(reply));
}

static bool packet_is_clock_reply(const struct PacketRawFrame *frame)
{
    return frame->function == PACKET_FUNC_SYS && frame->data_length == RRC_CLOCK_REPLY_LENGTH &&
           frame->data_and_checksum[0] == RRC_CLOCK_REPLY &&
           frame->data_and_checksum[1] == RRC_CLOCK_VERSION;
}

static volatile uint8_t packet_rx_restart_pending;
static volatile uint32_t packet_rx_restart_failures;
static volatile uint32_t packet_rx_uart_errors;
static volatile uint32_t packet_rx_fifo_dropped_bytes;
static volatile uint32_t packet_tx_start_failures;
static volatile uint32_t packet_tx_dma_error_drops;

/* External variables required by UART control */
extern osSemaphoreId_t packet_tx_idleHandle;
extern osSemaphoreId_t packet_rx_not_emptyHandle;
extern osMessageQueueId_t packet_tx_queueHandle;

/** * @brief Initialize packet-controller object * @retval void */
void packet_init(void)
{
    memset(&packet_controller, 0, sizeof(packet_controller));
    packet_controller.state = PACKET_CONTROLLER_STATE_STARTBYTE1;
    packet_controller.data_index = 0;

    /* Initialize DMA receive buffers */
    static uint8_t rx_dma_buffer1[PACKET_RX_DMA_BUFFER_SIZE];
    static uint8_t rx_dma_buffer2[PACKET_RX_DMA_BUFFER_SIZE];

    packet_controller.rx_dma_buffers[0] = rx_dma_buffer1;
    packet_controller.rx_dma_buffers[1] = rx_dma_buffer2;
    packet_controller.rx_dma_buffer_size = PACKET_RX_DMA_BUFFER_SIZE;
    packet_controller.rx_dma_buffer_index = 0;

    /* Initialize receive FIFO */
    packet_controller.rx_fifo_buffer  = LWMEM_CCM_MALLOC(PACKET_RX_FIFO_BUFFER_SIZE);
    packet_controller.rx_fifo = LWMEM_CCM_MALLOC(sizeof(lwrb_t));
    lwrb_init(packet_controller.rx_fifo, packet_controller.rx_fifo_buffer, PACKET_RX_FIFO_BUFFER_SIZE);

    /* Transmit interface */
    packet_controller.send_packet = send_packet;
    packet_register_callback(&packet_controller, PACKET_FUNC_SYS, packet_clock_request);
}

/** * @brief Transmit interface * @details Does not transmit directly; instead pushes the frame pointer into the transmit queue and lets the transmit task operate the hardware * * @param self protocol-controller instance * @param frame frame to transmit * @return int */
static int send_packet(struct PacketController *self, struct PacketRawFrame *frame)
{
    /* IMU reports are periodic and stale samples have no value; never let
     * their telemetry backpressure the acquisition task or motor services. */
    uint32_t timeout = (frame->function == PACKET_FUNC_IMU || packet_is_clock_reply(frame)) ? 0u : 10u;
    return osMessageQueuePut(packet_tx_queueHandle, &frame, 0, timeout);
}

/** * @brief UART protocol packet receive-event callback * This function is triggered when the DMA receive buffer is full or the UART becomes idle; it pushes received data into the receive FIFO for the receive task to parse and process * @param huart UART instance * @param Pos number of received bytes * @retval void */
static void packet_dma_receive_event_callback(UART_HandleTypeDef *huart, uint16_t length)
{
    if(huart != &huart1) {
        return;
    }

    int cur_index = packet_controller.rx_dma_buffer_index; /* Get current DMA-buffer index */
    packet_controller.rx_dma_buffer_index ^= 1;
    if(length > PACKET_RX_DMA_BUFFER_SIZE) {
        length = PACKET_RX_DMA_BUFFER_SIZE;
        packet_rx_fifo_dropped_bytes++;
    }

    /* ReceiveToIdle normal-DMA events leave RxState ready and DMA stopped.
     * Do not call blocking HAL_UART_AbortReceive from the DMA/UART ISR. */
    (void)packet_arm_receive();

    size_t written = lwrb_write(packet_controller.rx_fifo,
        packet_controller.rx_dma_buffers[cur_index], length);
    if(written < length) {
        packet_rx_fifo_dropped_bytes += (uint32_t)(length - written);
    }
    osSemaphoreRelease(packet_rx_not_emptyHandle); /* Signal receive-buffer nonempty */
}


/** * @brief Start UART protocol reception * @retval void */
void packet_start_recv(void)
{
    if(packet_register_receive_callbacks() != HAL_OK) {
        packet_rx_restart_pending = 1u;
        packet_rx_restart_failures++;
        return;
    }
    (void)packet_arm_receive();
}

static HAL_StatusTypeDef packet_register_receive_callbacks(void)
{
    HAL_StatusTypeDef status = HAL_UART_RegisterCallback(&huart1,
        HAL_UART_ERROR_CB_ID, packet_uart_error_callblack);
    if(status != HAL_OK) {
        return status;
    }
    return HAL_UART_RegisterRxEventCallback(&huart1,
        packet_dma_receive_event_callback);
}

static HAL_StatusTypeDef packet_arm_receive(void)
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1,
        packet_controller.rx_dma_buffers[packet_controller.rx_dma_buffer_index],
        PACKET_RX_DMA_BUFFER_SIZE);
    if(status == HAL_OK) {
        /* The HAL otherwise calls RxEvent from DMA half-transfer too. That
         * event occurs while RxState is BUSY and used to force a blocking
         * abort/restart from the DMA ISR. IDLE and full-buffer events suffice. */
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
        packet_rx_restart_pending = 0u;
    } else {
        packet_rx_restart_pending = 1u;
        packet_rx_restart_failures++;
    }
    return status;
}

static void packet_recover_receive(void)
{
    if(packet_rx_restart_pending == 0u) {
        return;
    }

    if(HAL_UART_AbortReceive(&huart1) != HAL_OK) {
        packet_rx_restart_failures++;
        return;
    }
    /* Clear PE/FE/NE/ORE using the STM32F4 required SR-then-DR sequence. */
    __HAL_UART_CLEAR_PEFLAG(&huart1);
    if(packet_register_receive_callbacks() != HAL_OK) {
        packet_rx_restart_failures++;
        return;
    }
    (void)packet_arm_receive();
}

/** * @brief UART error handling
* Observed on Jetson Nano: ModemManager may claim a newly attached serial port (/dev/ttyACM* may be mistaken for a modem), causing errors * After an error, reception must be restarted * @param huart UART instance * @retval None. *
*/
static void packet_uart_error_callblack(UART_HandleTypeDef *huart)
{
    if(huart != &huart1) {
        return;
    }
    packet_rx_uart_errors++;
    packet_rx_restart_pending = 1u;
    if(huart->gState == HAL_UART_STATE_READY &&
       packet_controller.tx_dma_buffer != NULL) {
        /* HAL has terminated a failed TX DMA transfer and restored gState.
         * There will be no TX-complete callback to release this frame. */
        lwmem_free(packet_controller.tx_dma_buffer);
        packet_controller.tx_dma_buffer = NULL;
        packet_tx_dma_error_drops++;
        (void)osSemaphoreRelease(packet_tx_idleHandle);
    }
    /* Defer abort/rearm to task context; this callback can run in a UART/DMA
     * interrupt and HAL_UART_AbortReceive is a blocking HAL operation. */
    (void)osSemaphoreRelease(packet_rx_not_emptyHandle);
}
/** * @brief UART protocol packet receive-task entry * Wait for the UART receive-buffer-nonempty semaphore, then read data from the receive FIFO, parse it, and process it * The UART receive event signals the receive-buffer-nonempty semaphore * @param argument reserved * @retval void */
void packet_rx_task_entry(void *argument)
{
    osSemaphoreAcquire(packet_rx_not_emptyHandle, 0); /* Semaphore defaults nonzero; clear it first */
    __HAL_UNLOCK(&huart1);
    packet_start_recv();
    for(;;) {
        osStatus_t wake = osSemaphoreAcquire(packet_rx_not_emptyHandle, 10u);
        if(wake == osOK) {
            packet_recv(&packet_controller);
        }
        if(packet_rx_restart_pending != 0u) {
            packet_recover_receive();
            if(packet_rx_restart_pending != 0u) {
                osDelay(10u);
            }
        }
    }
}


/** * @brief UART protocol packet transmit-task entry * When UART transmission completes, check whether the queue is empty; if not, take the next item and transmit it immediately * When the queue becomes empty, set the transmit-idle flag and end the interrupt * https://note.youdao.com/s/D1lHKSH0 * @param argument reserved * @retval void */
void packet_tx_task_entry(void *argument)
{
#ifdef STARTUP_DIAGNOSTICS
    startup_diag_mark(STARTUP_STAGE_SCHEDULER);
#endif
    for(;;) {
        osSemaphoreAcquire(packet_tx_idleHandle, osWaitForever); /* Wait for transmit-idle signal */
        packet_tx_start_next(osWaitForever);
    }
}

static void packet_tx_start_next(uint32_t timeout)
{
    for(;;) {
        osStatus_t queue_status = osMessageQueueGet(packet_tx_queueHandle,
            &packet_controller.tx_dma_buffer, NULL, timeout);
        timeout = 0u;
        if(queue_status != osOK) {
            packet_controller.tx_dma_buffer = NULL;
            (void)osSemaphoreRelease(packet_tx_idleHandle);
            return;
        }

        HAL_StatusTypeDef callback_status = HAL_UART_RegisterCallback(&huart1,
            HAL_UART_TX_COMPLETE_CB_ID, packet_dma_transmit_finished);
        HAL_StatusTypeDef transmit_status = callback_status;
        if(callback_status == HAL_OK) {
            struct PacketRawFrame *frame = packet_controller.tx_dma_buffer;
            if(packet_is_clock_reply(frame)) {
                /* Exclude the firmware TX queue from the measured link round trip. */
                rrc_clock_write_us(frame->data_and_checksum + 14, motor_monotonic_timestamp_us());
                frame->data_and_checksum[RRC_CLOCK_REPLY_LENGTH] =
                    checksum_crc8(&frame->function, RRC_CLOCK_REPLY_LENGTH + 2u);
            }
            transmit_status = HAL_UART_Transmit_DMA(&huart1,
                (uint8_t *)packet_controller.tx_dma_buffer,
                packet_controller.tx_dma_buffer->data_length + 5u);
        }
        if(transmit_status == HAL_OK) {
            return;
        }

        /* The queue owns each allocated frame until DMA completion. A failed
         * HAL start has no completion callback, so drop/free it and advance. */
        packet_tx_start_failures++;
        lwmem_free(packet_controller.tx_dma_buffer);
        packet_controller.tx_dma_buffer = NULL;
    }
}

/** * @brief UART protocol packet DMA transmit-complete callback * @param huart * @retval void */

static void packet_dma_transmit_finished(UART_HandleTypeDef * huart)
{
    if(huart != &huart1 || packet_controller.tx_dma_buffer == NULL) {
        return;
    }
    lwmem_free(packet_controller.tx_dma_buffer);
    packet_controller.tx_dma_buffer = NULL;
    packet_tx_start_next(0u);
}

