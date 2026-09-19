/** * @file bluetooth_porting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Bluetooth UART protocol TX/RX interface implementation * @version 0.1 * @date 2023-05-23 * * @copyright Copyright (c) 2023 * */

#include "global.h"
#include "lwrb.h"
#include "usart.h"
#include "packet.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include "lwmem_porting.h"

#if ENABLE_BLUETOOTH

#define BLUETOOTH_DMA_BUFFER_SIZE 16   /* Length of one DMA buffer */

extern osMessageQueueId_t moving_ctrl_queueHandle;  /* Motion-control queue */
extern osMessageQueueId_t bluetooth_tx_queueHandle; /* Bluetooth transmit queue */
extern osSemaphoreId_t bluetooth_tx_idleHandle;     /* Bluetooth transmit-idle semaphore */

static uint8_t rx_dma_buffers[2][BLUETOOTH_DMA_BUFFER_SIZE];  /* Bluetooth receive buffer */
static uint32_t buffer_index = 0;  /* Bluetooth receive-buffer index selecting which buffer DMA uses */

static void bluetooth_dma_rx_event_callback(UART_HandleTypeDef *huart, uint16_t length); /* Bluetooth receive-event callback function */
static void bluetooth_dma_tx_complete_callback(UART_HandleTypeDef *huart);  /* Bluetooth transmit-complete callback function */
	

/** * @brief Bluetooth task entry * @param argument reserved * @retval void */
void bluetooth_task_entry(void *argument)
{
	/* Reception is interrupt-driven and does not use a task Use ReceiveToIdle_DMA; it triggers a receive callback when the DMA buffer fills or the UART becomes idle Received data is processed in the receive-event callback */
    HAL_UART_RegisterRxEventCallback(&huart2, bluetooth_dma_rx_event_callback); /* Register receive-event callback */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buffers[buffer_index], BLUETOOTH_DMA_BUFFER_SIZE); /* Start reception */
	
	/* Transmission is triggered through a queue */
	uint8_t tx_buffer[8];
    for(;;) {
	    osSemaphoreAcquire(bluetooth_tx_idleHandle, osWaitForever); /* Wait for transmit-idle signal */
        osStatus_t status = osMessageQueueGet(bluetooth_tx_queueHandle, tx_buffer, NULL, osWaitForever); /* Take data from transmit queue */
        if(osOK == status) {
            HAL_UART_RegisterCallback(&huart2, HAL_UART_TX_COMPLETE_CB_ID, bluetooth_dma_tx_complete_callback); /* Register DMA receive-complete callback */
			/* First byte of the message is the transmit length; payload data begins at the second byte */
            HAL_UART_Transmit_DMA(&huart2, &tx_buffer[1], tx_buffer[0] > 7 ? 7 : tx_buffer[0]);  /* Start DMA transmission*/
        }
    }	
}

/** * @brief Bluetooth receive-event callback * @detials Push received bytes as messages into the queue for the main logic to process * @param huart UART instance * @param length number of received bytes * @retval None. */
static void bluetooth_dma_rx_event_callback(UART_HandleTypeDef *huart, uint16_t length)
{
    uint32_t cur_index = buffer_index; /* Get current DMA-buffer index */
    if(length < BLUETOOTH_DMA_BUFFER_SIZE) {
        HAL_UART_AbortReceive(&huart2);
    }
    buffer_index ^= 1;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_dma_buffers[buffer_index], BLUETOOTH_DMA_BUFFER_SIZE);
	for(int i = 0; i < length; ++i) {
		osMessageQueuePut(moving_ctrl_queueHandle, &rx_dma_buffers[cur_index][i], 0, 0);
	}
}

/** * @brief Bluetooth DMA transmit-complete callback * @param huart UART instance * @retval None. */
static void bluetooth_dma_tx_complete_callback(UART_HandleTypeDef *huart)
{
    osSemaphoreRelease(bluetooth_tx_idleHandle);
}

#endif
