#include "checksum.h"
#include "serial_servo_diagnostics.h"

#include <stdio.h>
#include <string.h>

_Static_assert(sizeof(SerialServoDiagnosticSnapshot) == 95u,
               "firmware diagnostic snapshot wire size changed");

int main(void)
{
    SerialServoDiagnosticSnapshot snapshot = {0};
    snapshot.version = 1u;
    snapshot.uart_init_initial = 0u;
    snapshot.uart_deinit_before = 0u;
    snapshot.uart_init_servo = 0u;
    snapshot.uart_deinit_restore = 0u;
    snapshot.uart_init_restore = 0u;
    snapshot.sbus_pause = 0u;
    snapshot.sbus_resume = 0u;
    snapshot.hal_tx_status = 0u;
    snapshot.hal_rx_status = 3u;
    snapshot.failure_stage = 4u;
    snapshot.tx_count = 3u;
    snapshot.tx_bytes[0] = 0x55u;
    snapshot.tx_bytes[1] = 0x55u;
    snapshot.tx_bytes[2] = 0xFEu;
    snapshot.rx_count = 0u;
    snapshot.elapsed_ms = 21u;
    snapshot.uart_cr1 = 0x200Cu;
    snapshot.uart_cr2 = 0u;
    snapshot.uart_cr3 = 0x8u;
    snapshot.uart_brr = 0x16Du;

    uint8_t payload[1u + sizeof(snapshot)];
    payload[0] = 0x8Eu;
    memcpy(&payload[1], &snapshot, sizeof(snapshot));

    uint8_t frame[5u + sizeof(payload)];
    frame[0] = 0xAAu;
    frame[1] = 0x55u;
    frame[2] = 0x05u;
    frame[3] = (uint8_t)sizeof(payload);
    memcpy(&frame[4], payload, sizeof(payload));
    frame[sizeof(frame) - 1u] = (uint8_t)checksum_crc8(&frame[2], (uint16_t)(sizeof(payload) + 2u));
    return fwrite(frame, 1u, sizeof(frame), stdout) == sizeof(frame) ? 0 : 1;
}
