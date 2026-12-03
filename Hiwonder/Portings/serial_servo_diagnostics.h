#ifndef SERIAL_SERVO_DIAGNOSTICS_H
#define SERIAL_SERVO_DIAGNOSTICS_H

#include <stdint.h>

enum {
    SERVO_TX_FAIL_NONE = 0,
    SERVO_TX_FAIL_INITIALIZATION = 1,
    SERVO_TX_FAIL_TRANSMIT = 2,
    SERVO_TX_FAIL_TURNAROUND = 3,
    SERVO_TX_FAIL_RECEIVE_TIMEOUT = 4,
    SERVO_TX_FAIL_MALFORMED_FRAME = 5,
    SERVO_TX_FAIL_CHECKSUM = 6,
    SERVO_TX_FAIL_ID_MISMATCH = 7,
    SERVO_TX_FAIL_COMMAND_MISMATCH = 8,
    SERVO_TX_FAIL_NOT_RUN = 255
};

#define SERVO_DIAG_TX_CAPTURE 16
#define SERVO_DIAG_RX_CAPTURE 32

#pragma pack(push, 1)
typedef struct {
    uint8_t version;
    uint8_t uart_init_initial;
    uint8_t uart_deinit_before;
    uint8_t uart_init_servo;
    uint8_t uart_deinit_restore;
    uint8_t uart_init_restore;
    uint8_t sbus_pause;
    uint8_t sbus_resume;
    uint8_t hal_tx_status;
    uint8_t hal_rx_status;
    uint8_t failure_stage;
    uint8_t tx_count;
    uint8_t rx_stored;
    uint16_t rx_count;
    uint8_t tx_complete;
    uint8_t pc12_mode;
    uint8_t pc12_af;
    uint8_t pc12_output_type;
    uint8_t tx_bytes[SERVO_DIAG_TX_CAPTURE];
    uint8_t rx_bytes[SERVO_DIAG_RX_CAPTURE];
    uint32_t elapsed_ms;
    uint32_t uart_error_code;
    uint32_t uart_status_register;
    uint32_t uart_cr1;
    uint32_t uart_cr2;
    uint32_t uart_cr3;
    uint32_t uart_brr;
} SerialServoDiagnosticSnapshot;
#pragma pack(pop)

_Static_assert(sizeof(SerialServoDiagnosticSnapshot) == 95u,
               "servo diagnostic snapshot wire format changed");

void serial_servo_get_diagnostic_snapshot(SerialServoDiagnosticSnapshot *snapshot);

#endif
