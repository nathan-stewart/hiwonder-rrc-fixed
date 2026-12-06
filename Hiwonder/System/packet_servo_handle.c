#include <string.h>
#include "packet.h"
#include "packet_reports.h"
#include "serial_servo.h"
#include "serial_servo_diagnostics.h"
#include "packet_servo_handle.h"

extern struct PacketController packet_controller;
extern SerialServoControllerTypeDef serial_servo_controller;

static void packet_serial_servo_report_init(PacketReportSerialServoTypeDef *report, uint8_t servo_id, uint8_t cmd, int success)
{
    report->servo_id = servo_id;
    report->sub_command = cmd;
    report->success = (uint8_t)((int8_t)success);
}

static void packet_serial_servo_write_ack(uint8_t servo_id, uint8_t command,
                                          uint8_t accepted, uint8_t tx_success,
                                          uint8_t transaction_success)
{
    uint8_t ack[5] = {servo_id, (uint8_t)(0x80u | command), accepted,
                      tx_success, transaction_success};
    packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, ack, sizeof(ack));
}

static void packet_serial_servo_ack_transaction(uint8_t servo_id, uint8_t command,
                                               uint8_t accepted, int result)
{
    SerialServoDiagnosticSnapshot snapshot;
    serial_servo_get_diagnostic_snapshot(&snapshot);
    uint8_t tx_success = (uint8_t)(accepted && snapshot.hal_tx_status == 0u &&
                                   snapshot.tx_complete != 0u);
    packet_serial_servo_write_ack(servo_id, command, accepted, tx_success,
                                  (uint8_t)(accepted && result == 0));
}

static uint8_t packet_serial_servo_read_request_valid(const struct PacketRawFrame *frame,
                                                       uint8_t allow_broadcast)
{
    if(frame->data_length != 2u) return 0u;
    uint8_t id = frame->data_and_checksum[1];
    return (uint8_t)(id <= 253u || (allow_broadcast && id == 0xFEu));
}

/* Serial servo */
typedef struct {
    uint8_t cmd;
    uint8_t servo_id;
    uint8_t args[];
} SerialServoCommandTypeDef;

/* Serial servo */
typedef struct {
    uint8_t cmd;
    uint8_t servo_num;
	uint8_t args[];
} SerialServoMultiCommandTypeDef;
/* Serial servo */
typedef struct {
    uint8_t cmd;
    uint16_t duration;
    uint8_t servo_num;
    struct {
        uint8_t servo_id;
        uint16_t position;
    } elements[];
} SerialServoSetPositionCommandTypeDef;

void packet_serial_servo_handle(struct PacketRawFrame *frame)
{
    if(frame == NULL || frame->data_length == 0u) return;
    PacketReportSerialServoTypeDef report;
    switch(frame->data_and_checksum[0]) {
        case 0x01: { /* Servo control */
            const uint8_t *payload = frame->data_and_checksum;
            uint8_t servo_id = frame->data_length >= 7u ? payload[6] : 0xFFu;
            uint8_t accepted = 0u;
            uint8_t tx_success = 0u;
            uint8_t transaction_success = 0u;
            /* Wire layout used by the RRC client: cmd, pad, duration LE,
               count, pad, then count records of id, pad, position LE. */
            if(frame->data_length >= 6u) {
                uint16_t duration = (uint16_t)payload[2] | ((uint16_t)payload[3] << 8u);
                uint8_t count = payload[4];
                if(payload[1] == 0u && payload[5] == 0u && count > 0u && count <= 4u &&
                   frame->data_length == (uint8_t)(6u + 4u * count) && duration <= 30000u) {
                    accepted = 1u;
                    tx_success = 1u;
                    transaction_success = 1u;
                    for(uint8_t i = 0u; i < count; ++i) {
                        const uint8_t *record = &payload[6u + 4u * i];
                        uint16_t position = (uint16_t)record[2] | ((uint16_t)record[3] << 8u);
                        if(record[0] > 253u || record[1] != 0u || position > 1000u) {
                            accepted = 0u;
                            tx_success = 0u;
                            transaction_success = 0u;
                            break;
                        }
                        int tx_status = serial_servo_set_position(&serial_servo_controller,
                                                                  record[0], position, duration);
                        SerialServoDiagnosticSnapshot snapshot;
                        serial_servo_get_diagnostic_snapshot(&snapshot);
                        if(snapshot.hal_tx_status != 0u || snapshot.tx_complete == 0u) tx_success = 0u;
                        if(tx_status != 0) transaction_success = 0u;
                    }
                }
            }
            /* Tagged extension: id, ack tag, accepted, HAL TX+TC success,
               and full UART transaction/restoration success. */
            uint8_t ack[5] = {servo_id, 0x81u, accepted, tx_success, transaction_success};
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, ack, sizeof(ack));
            break;
        }
        case 0x03: { /* Stop servo */
            const uint8_t *payload = frame->data_and_checksum;
            uint8_t count = frame->data_length >= 2u ? payload[1] : 0u;
            uint8_t servo_id = count == 1u && frame->data_length >= 3u ? payload[2] : 0xFFu;
            uint8_t valid = (uint8_t)(count > 0u && count <= 4u &&
                                      frame->data_length == (uint8_t)(2u + count));
            for(uint8_t i = 0u; valid && i < count; ++i) {
                if(payload[2u + i] > 253u) valid = 0u;
            }
            uint8_t tx_success = valid;
            uint8_t transaction_success = valid;
            if(valid) {
                for(uint8_t i = 0u; i < count; ++i) {
                    int result = serial_servo_stop(&serial_servo_controller, payload[2u + i]);
                    SerialServoDiagnosticSnapshot snapshot;
                    serial_servo_get_diagnostic_snapshot(&snapshot);
                    if(snapshot.hal_tx_status != 0u || snapshot.tx_complete == 0u) tx_success = 0u;
                    if(result != 0) transaction_success = 0u;
                }
            }
            packet_serial_servo_write_ack(servo_id, 0x03u, valid, tx_success,
                                          transaction_success);
            break;
        }
        case 0x05: { /* Read position */
            int16_t position = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 0u) ?
                serial_servo_read_position(&serial_servo_controller, cmd->servo_id, &position) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            memcpy(report.args, &position, 2);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 5);
            break;
        }
        case 0x07: { /* Read input voltage */
            uint16_t vin = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 0u) ?
                serial_servo_read_vin(&serial_servo_controller, cmd->servo_id, &vin) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            memcpy(report.args, &vin, 2);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 5);
            break;
        }
        case 0x09: { /* Read temperature */
            uint8_t temp = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 0u) ?
                serial_servo_read_temp(&serial_servo_controller, cmd->servo_id, &temp) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            report.args[0] = temp;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
        }
        case 0x0B: { /* Disable torque */
            uint8_t servo_id = frame->data_length >= 2u ? frame->data_and_checksum[1] : 0xFFu;
            uint8_t valid = (uint8_t)(frame->data_length == 2u && servo_id <= 253u);
            int result = valid ? serial_servo_load_unload(&serial_servo_controller, servo_id, 0u) : -1;
            packet_serial_servo_ack_transaction(servo_id, 0x0Bu, valid, result);
            break;
        }
        case 0x0C: { /* Enable torque */
            uint8_t servo_id = frame->data_length >= 2u ? frame->data_and_checksum[1] : 0xFFu;
            uint8_t valid = (uint8_t)(frame->data_length == 2u && servo_id <= 253u);
            int result = valid ? serial_servo_load_unload(&serial_servo_controller, servo_id, 1u) : -1;
            packet_serial_servo_ack_transaction(servo_id, 0x0Cu, valid, result);
            break;
        }
		case 0x0D: { /* Read torque state */
            uint8_t load_unload = 0u;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 0u) ?
                serial_servo_read_load_unload(&serial_servo_controller, cmd->servo_id, &load_unload) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            report.args[0] = load_unload;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
		}			
#ifdef SERIAL_SERVO_DIAGNOSTICS
        case 0x0E: { /* Read most recent RRC-side UART5 servo transaction diagnostics */
            if(frame->data_length != 1u) break;
            SerialServoDiagnosticSnapshot snapshot;
            serial_servo_get_diagnostic_snapshot(&snapshot);
            uint8_t reply[1u + sizeof(snapshot)];
            reply[0] = 0x8Eu;
            memcpy(&reply[1], &snapshot, sizeof(snapshot));
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, reply, sizeof(reply));
            break;
        }
#endif
        case 0x10: { /* Write ID */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_id(&serial_servo_controller, cmd->servo_id, cmd->args[0]);
            break;
        }
        case 0x12: { /* Read ID */
            uint8_t servo_id = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 1u) ?
                serial_servo_read_id(&serial_servo_controller, cmd->servo_id, &servo_id) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            report.args[0] = servo_id;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
        }
        case 0x20: { /* Adjust offset */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_deviation(&serial_servo_controller, cmd->servo_id, cmd->args[0]);
            break;
        }
        case 0x22: { /* Read offset */
            int8_t dev = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_deviation(&serial_servo_controller, cmd->servo_id, &dev));
            report.args[0] = (uint8_t)dev;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
        }
        case 0x24: { /* Save offset */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_save_deviation(&serial_servo_controller, cmd->servo_id);
            break;
        }
        case 0x30: { /* Set position limits */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_angle_limit(&serial_servo_controller, cmd->servo_id, *((uint16_t*)(&cmd->args[0])), *((uint16_t*)(&cmd->args[2])));
            break;
        }
        case 0x32: { /* Read position limits */
            uint16_t limit[2] = {0};
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            int result = packet_serial_servo_read_request_valid(frame, 0u) ?
                serial_servo_read_angle_limit(&serial_servo_controller, cmd->servo_id, limit) : -1;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, result);
            memcpy(&report.args, limit, 4);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 7);
            break;
        }
        case 0x34: { /* Set voltage limits */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_vin_limit(&serial_servo_controller, cmd->servo_id, *((uint16_t*)(&cmd->args[0])), *((uint16_t*)(&cmd->args[2])));
            break;
        }
        case 0x36: { /* Read voltage limits */
            uint16_t limit[2] = {0};
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_vin_limit(&serial_servo_controller, cmd->servo_id, limit));
            memcpy(&report.args, limit, 4);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 7);
            break;
        }
        case 0x38: { /* Set temperature limits */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_temp_limit(&serial_servo_controller, cmd->servo_id, cmd->args[0]);
            break;
        }
        case 0x3A: { /* Read temperature limits */
            uint8_t limit = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_temp_limit(&serial_servo_controller, cmd->servo_id, &limit));
            report.args[0] = limit;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
        }

        default:
            break;
    }
}

void packet_servo_handle_register(struct PacketController *controller)
{
    packet_register_callback(controller, PACKET_FUNC_BUS_SERVO, packet_serial_servo_handle);
}
