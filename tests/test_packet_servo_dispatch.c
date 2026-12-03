#include <assert.h>
#include <stdlib.h>
#include <string.h>

#include "checksum.h"
#include "packet_servo_handle.h"
#include "serial_servo.h"
#include "serial_servo_diagnostics.h"
#include "lwmem.h"

struct PacketController packet_controller;
SerialServoControllerTypeDef serial_servo_controller;
static lwrb_t rx_fifo;
static uint8_t rx_storage[64];
static uint8_t tx_bytes[300];
static size_t tx_size;
static unsigned tx_calls;
static uint8_t servo_tx[16];
static size_t servo_tx_size;

static int capture_servo_transaction(SerialServoControllerTypeDef *self,
                                    SerialServoCmdTypeDef *frame, bool tx_only)
{
    if(tx_only) {
        servo_tx_size = (size_t)frame->elements.length + 3u;
        memcpy(servo_tx, frame, servo_tx_size);
    } else {
        memset(&self->rx_frame, 0, sizeof(self->rx_frame));
        self->rx_frame.header_1 = self->rx_frame.header_2 = 0x55u;
        self->rx_frame.elements.servo_id = frame->elements.servo_id;
        self->rx_frame.elements.command = frame->elements.command;
        switch(frame->elements.command) {
            case SERIAL_SERVO_LOAD_OR_UNLOAD_READ:
                self->rx_frame.elements.length = 4u;
                self->rx_frame.elements.args[0] = 1u;
                break;
            case SERIAL_SERVO_ANGLE_LIMIT_READ:
                self->rx_frame.elements.length = 7u;
                self->rx_frame.elements.args[0] = 0u;
                self->rx_frame.elements.args[1] = 0u;
                self->rx_frame.elements.args[2] = 0x58u;
                self->rx_frame.elements.args[3] = 0x02u;
                break;
            default:
                assert(0 && "unexpected read command in dispatch test");
        }
    }
    return 0;
}

static void dispatch_bus_payload(const uint8_t *payload, uint8_t payload_size)
{
    uint8_t wire[64];
    assert(payload_size <= sizeof(wire) - 5u);
    wire[0] = 0xAAu;
    wire[1] = 0x55u;
    wire[2] = PACKET_FUNC_BUS_SERVO;
    wire[3] = payload_size;
    memcpy(&wire[4], payload, payload_size);
    wire[4u + payload_size] = checksum_crc8(&wire[2], (size_t)payload_size + 2u);
    assert(lwrb_write(&rx_fifo, wire, (size_t)payload_size + 5u) == (size_t)payload_size + 5u);
    packet_recv(&packet_controller);
}

void *lwmem_malloc_ex(void *heap, void *region, size_t size)
{
    (void)heap;
    (void)region;
    return calloc(1u, size);
}

void lwmem_free(void *ptr) { free(ptr); }

void lwrb_init(lwrb_t *rb, void *buffer, size_t size)
{
    rb->buffer = buffer;
    rb->size = size;
    rb->used = 0u;
}

size_t lwrb_write(lwrb_t *rb, const void *data, size_t size)
{
    size_t count = size < rb->size - rb->used ? size : rb->size - rb->used;
    memcpy(rb->buffer + rb->used, data, count);
    rb->used += count;
    return count;
}

size_t lwrb_get_full(lwrb_t *rb) { return rb->used; }

size_t lwrb_read(lwrb_t *rb, void *dst, size_t size)
{
    size_t count = size < rb->used ? size : rb->used;
    memcpy(dst, rb->buffer, count);
    memmove(rb->buffer, rb->buffer + count, rb->used - count);
    rb->used -= count;
    return count;
}

void serial_servo_get_diagnostic_snapshot(SerialServoDiagnosticSnapshot *snapshot)
{
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->version = 1u;
    snapshot->failure_stage = SERVO_TX_FAIL_RECEIVE_TIMEOUT;
    snapshot->hal_tx_status = 0u;
    snapshot->tx_complete = 1u;
    snapshot->hal_rx_status = 3u;
    snapshot->tx_count = 3u;
    snapshot->tx_bytes[0] = 0x55u;
    snapshot->tx_bytes[1] = 0x55u;
    snapshot->tx_bytes[2] = 0xFEu;
    snapshot->elapsed_ms = 21u;
}

static int capture_send(struct PacketController *controller, struct PacketRawFrame *frame)
{
    (void)controller;
    tx_size = (size_t)frame->data_length + 5u;
    assert(tx_size <= sizeof(tx_bytes));
    memcpy(tx_bytes, frame, tx_size);
    tx_calls++;
    lwmem_free(frame); /* The production send callback takes ownership. */
    return 0;
}

int main(void)
{
    /* Clean reply and the observed overlapping-header reply both decode to
       the same position frame. The scanner must search every start offset. */
    static const uint8_t clean_position[] = {0x55, 0x55, 0x01, 0x05, 0x1C, 0xAB, 0x02, 0x30};
    static const uint8_t prefixed_position[] = {0x55, 0x55, 0x55, 0x01, 0x05, 0x1C, 0xAB, 0x02, 0x30};
    const uint8_t *captures[] = {clean_position, prefixed_position};
    const uint32_t capture_sizes[] = {sizeof(clean_position), sizeof(prefixed_position)};
    for(size_t i = 0; i < 2u; ++i) {
        uint32_t offset = 99u, size = 0u;
        assert(serial_servo_find_valid_frame(captures[i], capture_sizes[i], &offset, &size));
        assert(offset == (i == 0u ? 0u : 1u));
        assert(size == sizeof(clean_position));
        assert(captures[i][offset + 2u] == 1u);
        assert(captures[i][offset + 4u] == SERIAL_SERVO_POS_READ);
        assert((int16_t)(captures[i][offset + 5u] | (captures[i][offset + 6u] << 8u)) == 683);
    }

    memset(&packet_controller, 0, sizeof(packet_controller));
    packet_controller.state = PACKET_CONTROLLER_STATE_STARTBYTE1;
    packet_controller.rx_fifo = &rx_fifo;
    packet_controller.send_packet = capture_send;
    serial_servo_controller.serial_write_and_read = capture_servo_transaction;
    lwrb_init(&rx_fifo, rx_storage, sizeof(rx_storage));
    packet_servo_handle_register(&packet_controller);

    /* Exact request emitted by servo_diag.py: AA 55, function 05, len 01,
       subcommand 0E, CRC EE. Feed all six bytes through packet_recv(). */
    static const uint8_t request[] = {0xAA, 0x55, 0x05, 0x01, 0x0E, 0xEE};
    assert(checksum_crc8(&request[2], 3u) == request[5]);
    assert(lwrb_write(&rx_fifo, request, sizeof(request)) == sizeof(request));
    packet_recv(&packet_controller);

    assert(tx_calls == 1u);
    assert(tx_size == 101u);                  /* 96-byte payload plus five framing bytes */
    assert(tx_bytes[0] == 0xAA && tx_bytes[1] == 0x55);
    assert(tx_bytes[2] == PACKET_FUNC_BUS_SERVO);
    assert(tx_bytes[3] == 96u);
    assert(tx_bytes[4] == 0x8Eu);
    assert(checksum_crc8(&tx_bytes[2], 98u) == tx_bytes[100]);
    assert(rx_fifo.used == 0u);

    /* Exact host frame generated by servo_diag.py for ID 1, position 693,
       duration 1000 ms. Inject through packet_recv and the registered handler. */
    static const uint8_t move_request[] = {
        0xAA, 0x55, 0x05, 0x0A, 0x01, 0x00, 0xE8, 0x03,
        0x01, 0x00, 0x01, 0x00, 0xB5, 0x02, 0xB5
    };
    assert(checksum_crc8(&move_request[2], 12u) == move_request[14]);
    assert(lwrb_write(&rx_fifo, move_request, sizeof(move_request)) == sizeof(move_request));
    packet_recv(&packet_controller);
    static const uint8_t expected_servo_tx[] = {
        0x55, 0x55, 0x01, 0x07, 0x01, 0xB5, 0x02, 0xE8, 0x03, 0x54
    };
    assert(servo_tx_size == sizeof(expected_servo_tx));
    assert(memcmp(servo_tx, expected_servo_tx, sizeof(expected_servo_tx)) == 0);
    assert(tx_calls == 2u);
    assert(tx_size == 10u); /* 5-byte movement acknowledgment plus framing */
    assert(tx_bytes[4] == 1u && tx_bytes[5] == 0x81u);
    assert(tx_bytes[6] == 1u && tx_bytes[7] == 1u && tx_bytes[8] == 1u);
    assert(checksum_crc8(&tx_bytes[2], 7u) == tx_bytes[9]);

    static const uint8_t torque_enable[] = {0x0Cu, 0x01u};
    dispatch_bus_payload(torque_enable, sizeof(torque_enable));
    static const uint8_t expected_enable[] = {0x55, 0x55, 0x01, 0x04, 0x1F, 0x01, 0xDA};
    assert(servo_tx_size == sizeof(expected_enable));
    assert(memcmp(servo_tx, expected_enable, sizeof(expected_enable)) == 0);
    assert(tx_size == 10u && tx_bytes[5] == 0x8Cu && tx_bytes[6] == 1u &&
           tx_bytes[7] == 1u && tx_bytes[8] == 1u);

    static const uint8_t torque_disable[] = {0x0Bu, 0x01u};
    dispatch_bus_payload(torque_disable, sizeof(torque_disable));
    static const uint8_t expected_disable[] = {0x55, 0x55, 0x01, 0x04, 0x1F, 0x00, 0xDB};
    assert(servo_tx_size == sizeof(expected_disable));
    assert(memcmp(servo_tx, expected_disable, sizeof(expected_disable)) == 0);
    assert(tx_bytes[5] == 0x8Bu && tx_bytes[6] == 1u && tx_bytes[7] == 1u && tx_bytes[8] == 1u);

    static const uint8_t stop_request[] = {0x03u, 0x01u, 0x01u};
    dispatch_bus_payload(stop_request, sizeof(stop_request));
    static const uint8_t expected_stop[] = {0x55, 0x55, 0x01, 0x03, 0x0C, 0xEF};
    assert(servo_tx_size == sizeof(expected_stop));
    assert(memcmp(servo_tx, expected_stop, sizeof(expected_stop)) == 0);
    assert(tx_bytes[5] == 0x83u && tx_bytes[6] == 1u && tx_bytes[7] == 1u && tx_bytes[8] == 1u);

    static const uint8_t torque_read[] = {0x0Du, 0x01u};
    dispatch_bus_payload(torque_read, sizeof(torque_read));
    assert(tx_bytes[3] == 4u && tx_bytes[4] == 1u && tx_bytes[5] == 0x0Du &&
           tx_bytes[6] == 0u && tx_bytes[7] == 1u);
    assert(checksum_crc8(&tx_bytes[2], 6u) == tx_bytes[8]);

    static const uint8_t limits_read[] = {0x32u, 0x01u};
    dispatch_bus_payload(limits_read, sizeof(limits_read));
    assert(tx_bytes[3] == 7u && tx_bytes[4] == 1u && tx_bytes[5] == 0x32u &&
           tx_bytes[6] == 0u && tx_bytes[7] == 0u && tx_bytes[8] == 0u &&
           tx_bytes[9] == 0x58u && tx_bytes[10] == 0x02u);
    assert(checksum_crc8(&tx_bytes[2], 9u) == tx_bytes[11]);
    return 0;
}
