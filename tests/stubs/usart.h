#ifndef TEST_USART_H
#define TEST_USART_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
enum { HAL_UART_STATE_READY = 0, HAL_UART_STATE_BUSY_TX = 1 };
typedef struct { uint32_t interrupts_disabled; } DMA_HandleTypeDef;
typedef struct { int unused; } USART_TypeDef;
typedef struct {
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    uint32_t RxState;
    uint32_t gState;
} UART_HandleTypeDef;
enum { HAL_UART_ERROR_CB_ID, HAL_UART_TX_COMPLETE_CB_ID };
enum { DMA_IT_HT = 1u };
extern UART_HandleTypeDef huart1;
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_RegisterCallback(UART_HandleTypeDef *, int, void (*)(UART_HandleTypeDef *));
HAL_StatusTypeDef HAL_UART_RegisterRxEventCallback(UART_HandleTypeDef *, void (*)(UART_HandleTypeDef *, uint16_t));
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
#define __HAL_DMA_DISABLE_IT(handle, flag) ((handle)->interrupts_disabled |= (flag))
#define __HAL_UART_CLEAR_PEFLAG(handle) ((void)(handle))
#define __HAL_UNLOCK(handle) ((void)(handle))
#endif
