#include "serial_servo.h"
#include "gpio.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include <string.h>
#include "sbus_porting.h"
#include "serial_servo_diagnostics.h"

/* Global variables */
SerialServoControllerTypeDef serial_servo_controller;
static SerialServoDiagnosticSnapshot servo_diag;

void serial_servo_get_diagnostic_snapshot(SerialServoDiagnosticSnapshot *snapshot)
{
    if(snapshot != NULL) *snapshot = servo_diag;
}

static void servo_diag_capture_registers(void)
{
    servo_diag.pc12_mode = (uint8_t)((GPIOC->MODER >> (12u * 2u)) & 0x3u);
    servo_diag.pc12_af = (uint8_t)((GPIOC->AFR[1] >> ((12u - 8u) * 4u)) & 0xFu);
    servo_diag.pc12_output_type = (uint8_t)((GPIOC->OTYPER >> 12u) & 1u);
    servo_diag.uart_cr1 = huart5.Instance->CR1;
    servo_diag.uart_cr2 = huart5.Instance->CR2;
    servo_diag.uart_cr3 = huart5.Instance->CR3;
    servo_diag.uart_brr = huart5.Instance->BRR;
}

static uint8_t serial_servo_expected_reply_length(uint8_t command)
{
    switch(command) {
        case SERIAL_SERVO_ID_READ:
        case SERIAL_SERVO_ANGLE_OFFSET_READ:
        case SERIAL_SERVO_TEMP_READ:
        case SERIAL_SERVO_LOAD_OR_UNLOAD_READ:
        case SERIAL_SERVO_TEMP_MAX_LIMIT_READ:
            return 4u;
        case SERIAL_SERVO_POS_READ:
        case SERIAL_SERVO_VIN_READ:
            return 5u;
        case SERIAL_SERVO_ANGLE_LIMIT_READ:
        case SERIAL_SERVO_VIN_LIMIT_READ:
            return 7u;
        case SERIAL_SERVO_MOVE_TIME_READ:
            return 7u;
        default:
            return 0u; /* Preserve generic framing for other legacy reads. */
    }
}

static int serial_write_and_read(SerialServoControllerTypeDef *self, SerialServoCmdTypeDef *frame, bool tx_only)
{
    uint32_t started = HAL_GetTick();
    int ret = -1;
    memset(&servo_diag, 0, sizeof(servo_diag));
    servo_diag.version = 1;
    servo_diag.uart_init_initial = uart5_initial_init_status;
    servo_diag.uart_deinit_before = 0xFFu;
    servo_diag.uart_init_servo = 0xFFu;
    servo_diag.uart_deinit_restore = 0xFFu;
    servo_diag.uart_init_restore = 0xFFu;
    servo_diag.sbus_pause = 0xFFu;
    servo_diag.sbus_resume = 0xFFu;
    servo_diag.hal_tx_status = 0xFFu;
    servo_diag.hal_rx_status = 0xFFu;
    servo_diag.failure_stage = SERVO_TX_FAIL_INITIALIZATION;

    /* UART5 is shared with the SBUS receiver on PD2. Pause DMA while UART5
       is in 115200 8N1 single-wire mode on PC12. */
    servo_diag.sbus_pause = sbus_pause_for_servo();
    if(servo_diag.sbus_pause != HAL_OK && servo_diag.sbus_pause != 0xFFu) {
        servo_diag.failure_stage = SERVO_TX_FAIL_INITIALIZATION;
        servo_diag.uart_error_code = huart5.ErrorCode;
        servo_diag.uart_status_register = huart5.Instance->SR;
        servo_diag.elapsed_ms = HAL_GetTick() - started;
        return -1;
    }
    servo_diag.uart_deinit_before = (uint8_t)HAL_UART_DeInit(&huart5);
    if(servo_diag.uart_deinit_before != HAL_OK) goto restore_sbus;
    huart5.Init.BaudRate = 115200;
    huart5.Init.WordLength = UART_WORDLENGTH_8B;
    huart5.Init.StopBits = UART_STOPBITS_1;
    huart5.Init.Parity = UART_PARITY_NONE;
    huart5.Init.Mode = UART_MODE_TX_RX;
    servo_diag.uart_init_servo = (uint8_t)HAL_HalfDuplex_Init(&huart5);
    if(servo_diag.uart_init_servo != HAL_OK) goto restore_sbus;
    GPIO_InitTypeDef pin = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    pin.Pin = GPIO_PIN_12;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pin.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOC, &pin);
    servo_diag_capture_registers();
    memcpy(&self->tx_frame, frame, sizeof(SerialServoCmdTypeDef));
	memset(&self->rx_frame, 0, sizeof(self->rx_frame));
	self->rx_args_index = 0;
	self->rx_state = SERIAL_SERVO_RECV_STARTBYTE_1;
    uint16_t tx_len = (uint16_t)(frame->elements.length + 3u);
    if(tx_len > SERVO_DIAG_TX_CAPTURE) {
        servo_diag.failure_stage = SERVO_TX_FAIL_MALFORMED_FRAME;
        goto restore_sbus;
    }
    memcpy(servo_diag.tx_bytes, &self->tx_frame, tx_len);
    servo_diag.tx_count = (uint8_t)tx_len;
    servo_diag.failure_stage = SERVO_TX_FAIL_TRANSMIT;
    servo_diag.hal_tx_status = (uint8_t)HAL_UART_Transmit(&huart5, (uint8_t *)&self->tx_frame, tx_len, 20);
    if(servo_diag.hal_tx_status != HAL_OK) goto restore_sbus;
    servo_diag.tx_complete = (uint8_t)(__HAL_UART_GET_FLAG(&huart5, UART_FLAG_TC) != RESET);
    if(!servo_diag.tx_complete) {
        servo_diag.failure_stage = SERVO_TX_FAIL_TURNAROUND;
        goto restore_sbus;
    }
    ret = 0;
    if(!tx_only) {
        /* Replies use the same 0x55 packet framing. Feed bytes to the shared
           protocol parser; the declared length determines the reply size. */
        uint8_t byte;
        uint32_t start = HAL_GetTick();
        bool saw_bad_candidate = false;
        servo_diag.failure_stage = SERVO_TX_FAIL_TURNAROUND;
        servo_diag.failure_stage = SERVO_TX_FAIL_RECEIVE_TIMEOUT;
        while((HAL_GetTick() - start) < 20u) {
            HAL_StatusTypeDef rx_status = HAL_UART_Receive(&huart5, &byte, 1, 2);
            servo_diag.hal_rx_status = (uint8_t)rx_status;
            if(rx_status != HAL_OK) continue;
            if(servo_diag.rx_count < 0xFFFFu) servo_diag.rx_count++;
            if(servo_diag.rx_stored < SERVO_DIAG_RX_CAPTURE) servo_diag.rx_bytes[servo_diag.rx_stored++] = byte;
            uint32_t frame_offset = 0u, frame_size = 0u;
            if(serial_servo_find_valid_frame(servo_diag.rx_bytes, servo_diag.rx_stored,
                                             &frame_offset, &frame_size)) {
                memset(&self->rx_frame, 0, sizeof(self->rx_frame));
                memcpy(&self->rx_frame, &servo_diag.rx_bytes[frame_offset], frame_size);
                self->rx_state = SERIAL_SERVO_RECV_STARTBYTE_1;
                uint8_t expected_length = serial_servo_expected_reply_length(frame->elements.command);
                if(expected_length != 0u && self->rx_frame.elements.length != expected_length) {
                    servo_diag.failure_stage = SERVO_TX_FAIL_MALFORMED_FRAME;
                    ret = -1;
                    goto restore_sbus;
                }
                if(self->rx_frame.elements.servo_id != frame->elements.servo_id &&
                   !(frame->elements.servo_id == 0xFEu && frame->elements.command == SERIAL_SERVO_ID_READ)) {
                    servo_diag.failure_stage = SERVO_TX_FAIL_ID_MISMATCH;
                    ret = -1;
                } else if(self->rx_frame.elements.command != frame->elements.command) {
                    servo_diag.failure_stage = SERVO_TX_FAIL_COMMAND_MISMATCH;
                    ret = -1;
                } else {
                    servo_diag.failure_stage = SERVO_TX_FAIL_NONE;
                    ret = 0;
                }
                goto restore_sbus;
            }
            /* Keep scanning after invalid candidates. A later header can
               overlap the failed candidate (for example 55 55 55 ...). */
            for(uint32_t i = 0; i + 3u < servo_diag.rx_stored; ++i) {
                if(servo_diag.rx_bytes[i] == 0x55u && servo_diag.rx_bytes[i + 1u] == 0x55u &&
                   servo_diag.rx_bytes[i + 3u] > 7u) saw_bad_candidate = true;
            }
        }
        servo_diag.failure_stage = saw_bad_candidate ? SERVO_TX_FAIL_CHECKSUM :
            ((servo_diag.rx_count || huart5.ErrorCode != HAL_UART_ERROR_NONE) ?
             SERVO_TX_FAIL_MALFORMED_FRAME : SERVO_TX_FAIL_RECEIVE_TIMEOUT);
        ret = -1;
    } else {
        servo_diag.failure_stage = SERVO_TX_FAIL_NONE;
    }
restore_sbus:
    servo_diag.uart_error_code = huart5.ErrorCode;
    servo_diag.uart_status_register = huart5.Instance->SR;
    servo_diag.uart_deinit_restore = (uint8_t)HAL_UART_DeInit(&huart5);
    huart5.Init.BaudRate = 100000;
    huart5.Init.WordLength = UART_WORDLENGTH_9B;
    huart5.Init.StopBits = UART_STOPBITS_2;
    huart5.Init.Parity = UART_PARITY_EVEN;
    huart5.Init.Mode = UART_MODE_RX;
    servo_diag.uart_init_restore = (uint8_t)HAL_UART_Init(&huart5);
    if(servo_diag.uart_init_restore == HAL_OK) {
        servo_diag.sbus_resume = sbus_resume_after_servo();
    }
    if(servo_diag.uart_deinit_restore != HAL_OK || servo_diag.uart_init_restore != HAL_OK ||
       (servo_diag.sbus_resume != HAL_OK && servo_diag.sbus_resume != 0xFFu)) {
        servo_diag.failure_stage = SERVO_TX_FAIL_INITIALIZATION;
        ret = -1;
    }
    servo_diag.elapsed_ms = HAL_GetTick() - started;
    return ret;
}


void serial_servo_init(void)
{
    serial_servo_controller_object_init(&serial_servo_controller);
    serial_servo_controller.proc_timeout = 5;
    serial_servo_controller.serial_write_and_read = serial_write_and_read;
    memset(&servo_diag, 0, sizeof(servo_diag));
    servo_diag.version = 1;
    servo_diag.uart_init_initial = uart5_initial_init_status;
    servo_diag.failure_stage = SERVO_TX_FAIL_NOT_RUN;
    servo_diag.uart_deinit_before = servo_diag.uart_init_servo = 0xFFu;
    servo_diag.uart_deinit_restore = servo_diag.uart_init_restore = 0xFFu;
    servo_diag.sbus_pause = servo_diag.sbus_resume = 0xFFu;
    servo_diag.hal_tx_status = servo_diag.hal_rx_status = 0xFFu;
    /* Passive initialization: configure no servo output and issue no packet. */
}

