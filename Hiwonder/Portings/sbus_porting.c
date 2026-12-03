/** * @file lwmem_porting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-specific SBUS receive handling * @version 0.1 * @date 2023-05-18 * * @copyright Copyright (c) 2023 * */

#include <stdio.h>
#include "sbus.h"
#include "lwmem_porting.h"
#include "lwrb.h"
#include "usart.h"
#include "global.h"
#include "gui_guider.h"
#include "packet_reports.h"
#include "sbus_porting.h"

#define SBUS_RX_DMA_BUFFER_SIZE 32 /* SBUS DMA receive-buffer length */
#define SBUS_RX_FIFO_BUFFER_SIZE 512 /* SBUS FIFO buffer length */

/* SBUS1 variables */
static uint8_t *subs1_rx_dma_buffers[2];
static uint32_t sbus1_rx_dma_buffer_index;
static uint8_t *sbus1_rx_fifo_buffer;
static lwrb_t *sbus1_rx_fifo;
static volatile uint8_t sbus_paused;
static volatile uint8_t sbus_ready;
static void sbus_dma_receive_event_callback(UART_HandleTypeDef *huart, uint16_t length);

/* Public SBUS variables */
SBusStatusObjectTypeDef *sbus1_status;

/* External variables required by SBUS1 */
extern osSemaphoreId_t sbus_data_readyHandle; /* SBUS data-ready semaphore handle */
extern osSemaphoreId_t sbus_data_ready_01_Handle;
extern osEventFlagsId_t sbus_data_ready_event_Handle;


/** * @brief Initialize SBUS * Initialize SBUS memory/variables and start SBUS reception * @retval None. */
void sbus_init(void)
{
    sbus1_status = LWMEM_CCM_MALLOC(sizeof(SBusStatusObjectTypeDef));
    sbus1_status->type_id = OBJECT_TYPE_ID_GAMEPAD_STATUS;

    /* Initialize DMA receive buffers */
    subs1_rx_dma_buffers[0] = LWMEM_RAM_MALLOC(SBUS_RX_DMA_BUFFER_SIZE); /* DMA buffers cannot reside in CCMRAM */
    subs1_rx_dma_buffers[1] = LWMEM_RAM_MALLOC(SBUS_RX_DMA_BUFFER_SIZE);
    sbus1_rx_dma_buffer_index = 0;

    /* Initialize receive FIFO */
    sbus1_rx_fifo_buffer  = LWMEM_CCM_MALLOC(SBUS_RX_FIFO_BUFFER_SIZE);
    sbus1_rx_fifo = LWMEM_CCM_MALLOC(sizeof(lwrb_t));
    lwrb_init(sbus1_rx_fifo, sbus1_rx_fifo_buffer, SBUS_RX_FIFO_BUFFER_SIZE);

}


/** * @brief SBUS receive-event callback * This function is triggered when the DMA receive buffer is full or the UART becomes idle; it pushes received data into the receive FIFO for the receive task to parse and process * Because the minimum SBUS transmit interval is 4 ms and the DMA buffer is 32 bytes, the idle event always occurs before a DMA-full event * @attention Note that not all RC receivers transmit an entire frame at once, so one frame may trigger multiple idle events. Idle events cannot be used directly to delimit frames. * Because reception may begin in the middle of a frame, DMA receive length also cannot be used directly to delimit frames. * If DMA length/idle events must be used to delimit frames, first synchronize to a complete valid frame, then start DMA reception so the first DMA byte is the frame header. * This implementation combines all received data into a byte stream, then delimits frames using the fixed header and trailer values. * @param huart UART instance * @param Pos number of received bytes * @retval None. */
static void sbus_dma_receive_event_callback(UART_HandleTypeDef *huart, uint16_t length)
{
    if(sbus_paused) return;
    uint32_t cur_index = sbus1_rx_dma_buffer_index; /* Get current DMA-buffer index */
    sbus1_rx_dma_buffer_index ^= 1;
    if(length < SBUS_RX_DMA_BUFFER_SIZE) {
        HAL_UART_AbortReceive(&huart5);
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t*)subs1_rx_dma_buffers[sbus1_rx_dma_buffer_index], SBUS_RX_DMA_BUFFER_SIZE);
    lwrb_write(sbus1_rx_fifo, subs1_rx_dma_buffers[cur_index], length); /* Write received data into FIFO ring buffer */
    if(lwrb_get_full(sbus1_rx_fifo) >= 25) { /* Each SBUS frame is 25 bytes; parse whenever at least 25 bytes are buffered */
        osSemaphoreRelease(sbus_data_ready_01_Handle); /* Signal SBUS data-ready semaphore */
    }
}


/** * @brief SBUS receive task entry * @param argument entry argument * @retval None. */
uint8_t sbus_pause_for_servo(void)
{
    sbus_paused = 1;
    if(sbus_ready) return (uint8_t)HAL_UART_AbortReceive(&huart5);
    return 0xFFu;
}

uint8_t sbus_resume_after_servo(void)
{
#if ENABLE_SBUS
    if(!sbus_ready) {
        sbus_paused = 0;
        return 0xFFu;
    }
    sbus_paused = 0;
    HAL_StatusTypeDef callback_status = HAL_UART_RegisterRxEventCallback(&huart5, sbus_dma_receive_event_callback);
    if(callback_status != HAL_OK) return (uint8_t)callback_status;
    return (uint8_t)HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t*)subs1_rx_dma_buffers[sbus1_rx_dma_buffer_index], SBUS_RX_DMA_BUFFER_SIZE);
#else
    sbus_paused = 0;
    return 0xFFu;
#endif
}

#if ENABLE_SBUS
void sbus_rx_task_entry(void *argument)
{
    extern osMessageQueueId_t lvgl_event_queueHandle;
    extern SBusStatusObjectTypeDef sbus_status_disp;

    static uint8_t buf_temp[32];

    sbus_init();

    /* Start reception */
start_sbus_receive:
    HAL_UART_AbortReceive(&huart5);
    HAL_UART_RegisterRxEventCallback(&huart5, sbus_dma_receive_event_callback); /* Register receive-event callback */
    /* Use ReceiveToIdle_DMA; it triggers a receive callback when the DMA buffer fills or the UART becomes idle */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t*)subs1_rx_dma_buffers[sbus1_rx_dma_buffer_index], SBUS_RX_DMA_BUFFER_SIZE);
    sbus_ready = 1;
    /* Parse loop */
    for(;;) {
        if(osSemaphoreAcquire(sbus_data_ready_01_Handle, 500) != osOK) { /* Wait for data ready */
            goto start_sbus_receive;
        }
        for(;;) {
            memset(buf_temp, 0, 25);
            if(lwrb_peek(sbus1_rx_fifo, 0, buf_temp, 25) == 25) {  /* Read 25 bytes from the buffer */
                if(sbus_decode_frame(buf_temp, sbus1_status) == 0) { /* Keep attempting to parse until fewer than enough bytes remain */
                    lwrb_skip(sbus1_rx_fifo, 25);
                    PacketReportSBusTypeDef report;
                    for(int i = 0; i < 16; ++i) {
                        report.channels[i] = sbus1_status->channels[i];
                    }
                    report.ch17 = sbus1_status->ch17;
                    report.ch18 = sbus1_status->ch18;
                    report.signal_loss = sbus1_status->signal_loss;
                    report.fail_safe = sbus1_status->fail_safe;
                    packet_transmit(&packet_controller, PACKET_FUNC_SBUS, &report, sizeof(PacketReportSBusTypeDef));
                } else {
                    lwrb_skip(sbus1_rx_fifo, 1);
                }
            } else {
                break;
            }
        }
    }
}
#endif

