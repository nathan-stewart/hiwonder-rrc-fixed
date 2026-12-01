#include "packet.h"
#include "global.h"
#include "led.h"
#include "buzzer.h"
#include "serial_servo.h"
#include "packet_reports.h"
#include "motors_param.h"
#include "startup_diagnostics.h"
#ifdef RGB_STATUS_LED
#include "rgb_led.h"
#endif
#include <math.h>
#include <string.h>

#define MOTOR_DIAGNOSTIC_QUERY 6u
#define MOTOR_DIAGNOSTIC_REPLY 0x86u
#define MOTOR_WATCHDOG_QUERY 7u
#define MOTOR_WATCHDOG_REPLY 0x87u
#define MOTOR_SET_ENCODER_DIVISOR 8u
#define MOTOR_SET_UVLO_THRESHOLD 9u
#define MOTOR_REQUEST_SHUTDOWN 10u
#define MOTOR_SHUTDOWN_STATUS 0x8Au
#define MOTOR_UVLO_THRESHOLD_STATUS 0x89u
#define MOTOR_SHUTDOWN_REASON_HOST 1u
#define MOTOR_ENCODER_TELEMETRY 0x88u
#define MOTOR_FIRMWARE_ID_QUERY 0x0Cu
#define MOTOR_FIRMWARE_ID_REPLY 0x8Cu

#ifndef RRC_BUILD_ID
#define RRC_BUILD_ID "unknown;mode=unspecified"
#endif

#define MOTOR_CONTROL_PERIOD_US 10000u
#ifndef MOTOR_ENCODER_TELEMETRY_RATE_HZ
#define MOTOR_ENCODER_TELEMETRY_RATE_HZ 50u
#endif
#if MOTOR_ENCODER_TELEMETRY_RATE_HZ == 0u || \
    (100u % MOTOR_ENCODER_TELEMETRY_RATE_HZ) != 0u
#error "Encoder telemetry rate must evenly divide the 100 Hz motor control rate"
#endif
#define MOTOR_TELEMETRY_DIVISOR (100u / MOTOR_ENCODER_TELEMETRY_RATE_HZ)
#define MOTOR_TELEMETRY_TX_QUEUE_LIMIT 4u

typedef struct {
    volatile uint32_t sequence;
    volatile uint32_t tim7_ticks;
    volatile uint8_t control_enabled;
    volatile float measured_rps;
    volatile float pid_output;
    volatile int16_t current_pwm;
    volatile int16_t last_pwm_command;
    volatile uint16_t tim1_ccr3;
    volatile uint16_t tim1_ccr4;
    volatile uint16_t tim1_ccer;
    volatile uint16_t tim1_bdtr;
    volatile uint16_t tim1_cr1;
} MotorDiagnosticSnapshot;

static volatile MotorDiagnosticSnapshot motor_diagnostic_snapshot[4];
static volatile uint32_t motor_callback_entries;
static volatile uint32_t motor_single_accepted[4];
static volatile uint32_t motor_tim7_ticks;

typedef struct {
    volatile uint8_t valid;
    volatile uint32_t packet_sequence;
    volatile uint64_t timestamp_us;
    volatile int64_t encoder_counts[4];
    volatile float measured_rps[4];
} MotorEncoderTelemetrySnapshot;

static volatile MotorEncoderTelemetrySnapshot motor_encoder_telemetry;
static uint64_t motor_sample_timestamp_us;
static uint32_t motor_telemetry_packet_sequence;

void packet_send_shutdown_status(void)
{
    uint32_t now = HAL_GetTick();
    BatteryShutdownConfig config = battery_shutdown_config_get();
    uint32_t remaining = battery_shutdown_remaining_get(now);
    uint8_t report[19] = { MOTOR_SHUTDOWN_STATUS,
        (uint8_t)battery_shutdown_mode_get(), motor_shutdown_get_reason() };
    report[3] = (uint8_t)remaining;
    report[4] = (uint8_t)(remaining >> 8);
    report[5] = (uint8_t)(remaining >> 16);
    report[6] = (uint8_t)(remaining >> 24);
    report[7] = (uint8_t)config.v3_threshold_mv;
    report[8] = (uint8_t)(config.v3_threshold_mv >> 8);
    for(uint8_t i = 0u; i < 4u; ++i) {
        report[9u + i] = (uint8_t)(config.undervoltage_persistence_ms >> (8u * i));
        report[13u + i] = (uint8_t)(config.pi_shutdown_grace_ms >> (8u * i));
    }
    report[17] = 0u; /* RRC Lite has no firmware-controllable Pi power cutoff. */
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
    report[18] = 1u;
#endif
    packet_transmit(&packet_controller, PACKET_FUNC_MOTOR, report, sizeof(report));
}

static const osThreadAttr_t motor_telemetry_task_attributes = {
    .name = "motor_telemetry",
    .stack_size = 384u * 4u,
    .priority = osPriorityBelowNormal,
};

#pragma pack(1)
typedef struct {
    uint8_t cmd;
    uint8_t motor_num;
    struct {
        uint8_t motor_id;
        float speed;
    } element[];
} MotorMutilCtrlCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint8_t motor_id;
    float speed;
} MotorSingalCtrlCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint8_t motor_id;
} MotorSingalStopCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint8_t motor_mask;
} MotorMultiStopCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint8_t type;
} MotorTypeCtrlCommandTypeDef;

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

/* PWM servo */
typedef struct {
    uint8_t cmd;
    uint8_t servo_id;
    uint8_t args[];
} PWM_ServoCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint16_t duration;
    uint8_t servo_id;
    uint16_t pulse;
} PWM_ServoSetPositionCommandTypeDef;

typedef struct {
    uint8_t cmd;
    uint16_t duration;
    uint8_t servo_num;
    struct {
        uint8_t servo_id;
        uint16_t pulse;
    } elements[];
} PWMServoSetMultiPositionCommandTypeDef;
/* LED */

typedef struct {
    uint8_t led_id;
    uint16_t on_time;
    uint16_t off_time;
    uint16_t repeat;
} LedCommandTypeDef;


typedef struct {
    uint16_t freq;
    uint16_t on_time;
    uint16_t off_time;
    uint16_t repeat;
} BuzzerCommandTypeDef;


typedef struct {
	uint8_t sub_cmd;
	uint8_t length;
	uint8_t data[];
}OLEDCommandTypeDef;

#pragma pack()

#if ENABLE_OLED
static void packet_oled_handle(struct PacketRawFrame *frame)
{	
	extern osMutexId_t oled_mutexHandle;
	extern char oled_l1[];
	extern char oled_l2[];
	OLEDCommandTypeDef *cmd = (OLEDCommandTypeDef*)frame->data_and_checksum;
	osMutexAcquire(oled_mutexHandle, osWaitForever);
	switch(cmd->sub_cmd) {
		case 0x01: { /* Set SSID */
			memcpy(oled_l1, cmd->data, cmd->length);
			oled_l1[cmd->length] = '\0';
			break;
		}
		case 0x02:{ /* Set IP address */
			memcpy(oled_l2, cmd->data, cmd->length);
			oled_l2[cmd->length] = '\0';
			break;
		}
		default: {
			break;
		}
	}
	osMutexRelease(oled_mutexHandle);
}
#endif

/**
* @brief UART command callback handling
* @param frame data frame
* @retval void
*/
static void packet_led_handle(struct PacketRawFrame *frame)
{
    if(frame->data_length == sizeof(LedCommandTypeDef)) {
        LedCommandTypeDef *cmd = (LedCommandTypeDef*)frame->data_and_checksum;
        if(cmd->led_id == 1u) {
            led_flash(leds[0], cmd->on_time, cmd->off_time, cmd->repeat);
        }
        return;
    }

#ifdef RGB_STATUS_LED
    /* RGB1 payload validation and command behavior live in the portable model. */
    (void)rgb_led_status_accept_host_payload(frame->data_and_checksum,
                                              frame->data_length,
                                              HAL_GetTick());
#endif
}

/**
* @brief UART command callback handling
* @param frame data frame
* @retval void
*/
static void packet_buzzer_handle(struct PacketRawFrame *frame)
{
    if(buzzer_distress_is_active(buzzers[0])) return;
    if(frame->data_length != sizeof(BuzzerCommandTypeDef)) return;
    BuzzerCommandTypeDef *cmd = (BuzzerCommandTypeDef*)frame->data_and_checksum;
    buzzer_didi(buzzers[0], cmd->freq, cmd->on_time, cmd->off_time, cmd->repeat);
}


static void packet_serial_servo_report_init(PacketReportSerialServoTypeDef * report, uint8_t servo_id, uint8_t cmd, int success)
{
    report->servo_id = servo_id;
    report->sub_command = cmd;
    report->success = (uint8_t)((int8_t)success);
}

static void packet_serial_servo_handle(struct PacketRawFrame *frame)
{
    PacketReportSerialServoTypeDef report;
    switch(frame->data_and_checksum[0]) {
        case 0x01: { /* Servo control */
            SerialServoSetPositionCommandTypeDef *cmd = (SerialServoSetPositionCommandTypeDef *)frame->data_and_checksum;
            for(int i = 0; i < cmd->servo_num; i++) {
                serial_servo_set_position(&serial_servo_controller, cmd->elements[i].servo_id, cmd->elements[i].position, cmd->duration);
            }
            break;
        }
        case 0x03: { /* Stop servo */
            SerialServoMultiCommandTypeDef *cmd = (SerialServoMultiCommandTypeDef *)frame->data_and_checksum;
			for(int i = 0; i < cmd->servo_num; i++) {
				serial_servo_stop(&serial_servo_controller, cmd->args[i]);
			}
            break;
        }
        case 0x05: { /* Read position */
            int16_t position = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd,  serial_servo_read_position(&serial_servo_controller, cmd->servo_id, &position));
            memcpy(report.args, &position, 2);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 5);
            break;
        }
        case 0x07: { /* Read input voltage */
            uint16_t vin = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_vin(&serial_servo_controller, cmd->servo_id, &vin));
            memcpy(report.args, &vin, 2);
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 5);
            break;
        }
        case 0x09: { /* Read temperature */
            uint8_t temp = 0;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd,  serial_servo_read_temp(&serial_servo_controller, cmd->servo_id, &temp));
            report.args[0] = temp;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
        }
        case 0x0B: { /* Disable torque */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_load_unload(&serial_servo_controller, cmd->servo_id, 0);
            break;
        }
        case 0x0C: { /* Enable torque */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_load_unload(&serial_servo_controller, cmd->servo_id, 1);
            break;
        }
		case 0x0D: { /* Read torque state */
            uint8_t load_unload;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_load_unload(&serial_servo_controller, cmd->servo_id, &load_unload));
            report.args[0] = load_unload;
            packet_transmit(&packet_controller, PACKET_FUNC_BUS_SERVO, &report, 4);
            break;
		}			
        case 0x10: { /* Write ID */
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            serial_servo_set_id(&serial_servo_controller, cmd->servo_id, cmd->args[0]);
            break;
        }
        case 0x12: { /* Read ID */
            uint8_t servo_id;
            SerialServoCommandTypeDef *cmd = (SerialServoCommandTypeDef *)frame->data_and_checksum;
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_id(&serial_servo_controller, cmd->servo_id, &servo_id));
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
            packet_serial_servo_report_init(&report, cmd->servo_id, cmd->cmd, serial_servo_read_angle_limit(&serial_servo_controller, cmd->servo_id, limit));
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


/**
* @brief PWM-servo UART command callback handling
* @param frame data frame
* @retval void
*/
static void packet_pwm_servo_handle(struct PacketRawFrame *frame)
{
    switch(frame->data_and_checksum[0]) {
        case 0x01: {    //Multiple-servo control
            PWMServoSetMultiPositionCommandTypeDef *cmd = (PWMServoSetMultiPositionCommandTypeDef *)frame->data_and_checksum;
            for(int i = 0; i < cmd->servo_num; ++i) {
                if(cmd->elements[i].servo_id <= 4) {
                    pwm_servo_set_position( pwm_servos[cmd->elements[i].servo_id - 1], cmd->elements[i].pulse, cmd->elements[i].pulse );
                }
            }
            break;
        }
        case 0x03: {    //Single-servo control
            PWM_ServoSetPositionCommandTypeDef *cmd = (PWM_ServoSetPositionCommandTypeDef *)frame->data_and_checksum;
            //Host-side servo numbering starts at 1
            if(cmd->servo_id <= 4) {
                pwm_servo_set_position( pwm_servos[cmd->servo_id - 1], cmd->pulse, cmd->duration );
            }
            break;
        }
        case 0x05: { // Read current servo position
            PWM_ServoCommandTypeDef *cmd = (PWM_ServoCommandTypeDef*)frame->data_and_checksum;
            if(cmd->servo_id <= 4) {
                uint16_t pulse = pwm_servos[cmd->servo_id - 1]->current_duty;
                PacketReportPWMServoTypeDef report;
                report.servo_id = cmd->servo_id;
                report.sub_command = cmd->cmd;
                memcpy(report.args, &pulse, 2);
                packet_transmit(&packet_controller, PACKET_FUNC_PWM_SERVO, &report, 4);
            }
            break;
        }
        case 0x07: { // Set servo offset
            PWM_ServoCommandTypeDef *cmd = (PWM_ServoCommandTypeDef*)frame->data_and_checksum;
            if(cmd->servo_id <= 4) {
                pwm_servo_set_offset(pwm_servos[cmd->servo_id - 1], ((int)((int8_t)cmd->args[0])));
            }
            break;
        }
        case 0x09: { // Read servo offset
            PWM_ServoCommandTypeDef *cmd = (PWM_ServoCommandTypeDef*)frame->data_and_checksum;
            if(cmd->servo_id <= 4) {
                int offset = pwm_servos[cmd->servo_id - 1]->offset;
                PacketReportPWMServoTypeDef report;
                report.servo_id = cmd->servo_id;
                report.sub_command = cmd->cmd;
                report.args[0] = (uint8_t)((int8_t)offset);
                packet_transmit(&packet_controller, PACKET_FUNC_PWM_SERVO, &report, 3);
            }
            break;
        }
        default:
            break;
    }
}

/**
* @brief Motor-control UART callback handling
* @param frame data frame
* @retval void
*/

static int motor_id_valid(uint8_t motor_id)
{
    return motor_id < 4 && motors[motor_id] != NULL;
}

static uint32_t motor_state_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void motor_state_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void motor_watchdog_disarm_if_all_stopped(void)
{
    for(uint8_t i = 0; i < 4; ++i) {
        if(motors[i] != NULL && motors[i]->control_enabled) {
            return;
        }
    }
    motor_watchdog_disarm(&motor_watchdog);
}

static void packet_motor_handle(struct PacketRawFrame *frame)
{
    ++motor_callback_entries;
    if(frame->data_length < 1) {
        return;
    }

    switch(frame->data_and_checksum[0]) {
        case 0: { /* Single-motor speed control: cmd, id, float rps */
            if(frame->data_length != sizeof(MotorSingalCtrlCommandTypeDef)) {
                return;
            }
            MotorSingalCtrlCommandTypeDef *cmd = (MotorSingalCtrlCommandTypeDef *)frame->data_and_checksum;
            if(!motor_id_valid(cmd->motor_id) || !isfinite(cmd->speed)) {
                return;
            }
            uint32_t primask = motor_state_lock();
            if(!battery_motor_commands_allowed()) {
                motor_state_unlock(primask);
                return;
            }
            encoder_motor_set_speed(motors[cmd->motor_id], cmd->speed);
            ++motor_single_accepted[cmd->motor_id];
            motor_watchdog_refresh(&motor_watchdog, HAL_GetTick());
            motor_state_unlock(primask);
            break;
        }

        case 1: { /* Multi-motor speed control: cmd, count, (id, float rps)... */
            MotorMutilCtrlCommandTypeDef *cmd = (MotorMutilCtrlCommandTypeDef *)frame->data_and_checksum;
            if(cmd->motor_num == 0 || cmd->motor_num > 4 || frame->data_length != (uint8_t)(2 + cmd->motor_num * 5)) {
                return;
            }
            /* Validate the entire command first so a malformed element cannot be discovered after some motors have already been updated. */
            for(uint8_t i = 0; i < cmd->motor_num; ++i) {
                if(!motor_id_valid(cmd->element[i].motor_id) || !isfinite(cmd->element[i].speed)) {
                    return;
                }
            }
            uint32_t primask = motor_state_lock();
            if(!battery_motor_commands_allowed()) {
                motor_state_unlock(primask);
                return;
            }
            for(uint8_t i = 0; i < cmd->motor_num; ++i) {
                encoder_motor_set_speed(motors[cmd->element[i].motor_id], cmd->element[i].speed);
            }
            motor_watchdog_refresh(&motor_watchdog, HAL_GetTick());
            motor_state_unlock(primask);
            break;
        }

        case 2: { /* Single-motor hard STOP */
            if(frame->data_length != sizeof(MotorSingalStopCommandTypeDef)) {
                return;
            }
            MotorSingalStopCommandTypeDef *cmd = (MotorSingalStopCommandTypeDef *)frame->data_and_checksum;
            if(!motor_id_valid(cmd->motor_id)) {
                return;
            }
            uint32_t primask = motor_state_lock();
            encoder_motor_stop(motors[cmd->motor_id]);
            motor_watchdog_disarm_if_all_stopped();
            motor_state_unlock(primask);
            break;
        }

        case 3: { /* Multi-motor hard STOP; second byte is a bit mask */
            if(frame->data_length != sizeof(MotorMultiStopCommandTypeDef)) {
                return;
            }
            MotorMultiStopCommandTypeDef *cmd = (MotorMultiStopCommandTypeDef *)frame->data_and_checksum;
            uint32_t primask = motor_state_lock();
            for(uint8_t i = 0; i < 4; ++i) {
                if((cmd->motor_mask & (0x01u << i)) && motors[i] != NULL) {
                    encoder_motor_stop(motors[i]);
                }
            }
            motor_watchdog_disarm_if_all_stopped();
            motor_state_unlock(primask);
            break;
        }

        case 5: { /* Hiwonder lesson-firmware compatible global motor type selection */
            if(frame->data_length != sizeof(MotorTypeCtrlCommandTypeDef)) {
                return;
            }
            MotorTypeCtrlCommandTypeDef *cmd = (MotorTypeCtrlCommandTypeDef *)frame->data_and_checksum;
            if(cmd->type > MOTOR_TYPE_JGB528) {
                return;
            }
            uint32_t primask = motor_state_lock();
            for(uint8_t i = 0; i < 4; ++i) {
                if(motors[i] != NULL) {
                    set_motor_type(motors[i], (MotorTypeEnum)cmd->type);
                }
            }
            motor_state_unlock(primask);
            break;
        }

        case MOTOR_SET_ENCODER_DIVISOR: { /* Independent encoder counts/revolution */
            if(frame->data_length != 3u) {
                return;
            }
            uint16_t divisor = (uint16_t)frame->data_and_checksum[1] |
                               (uint16_t)((uint16_t)frame->data_and_checksum[2] << 8);
            if(divisor == 0u) {
                return;
            }
            uint32_t primask = motor_state_lock();
            set_motor_encoder_divisor(divisor);
            motor_state_unlock(primask);
            break;
        }

        case MOTOR_SET_UVLO_THRESHOLD: {
            if(frame->data_length != 1u && frame->data_length != 11u) return;
            uint8_t accepted = 1u;
            if(frame->data_length == 11u) {
                const uint8_t *data = frame->data_and_checksum;
                BatteryShutdownConfig requested = {
                    (uint16_t)data[1] | (uint16_t)((uint16_t)data[2] << 8),
                    (uint32_t)data[3] | ((uint32_t)data[4] << 8) |
                        ((uint32_t)data[5] << 16) | ((uint32_t)data[6] << 24),
                    (uint32_t)data[7] | ((uint32_t)data[8] << 8) |
                        ((uint32_t)data[9] << 16) | ((uint32_t)data[10] << 24)
                };
                accepted = battery_shutdown_config_set(&requested);
            }
            BatteryShutdownConfig config = battery_shutdown_config_get();
            uint8_t report[12] = { MOTOR_UVLO_THRESHOLD_STATUS, accepted,
                (uint8_t)config.v3_threshold_mv,
                (uint8_t)(config.v3_threshold_mv >> 8) };
            for(uint8_t i = 0u; i < 4u; ++i) {
                report[4u + i] = (uint8_t)(config.undervoltage_persistence_ms >> (8u * i));
                report[8u + i] = (uint8_t)(config.pi_shutdown_grace_ms >> (8u * i));
            }
            packet_transmit(&packet_controller, PACKET_FUNC_MOTOR, report, sizeof(report));
            break;
        }

#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
        case 0x0Bu: {
            if(frame->data_length != 1u && frame->data_length != 4u) return;
            uint8_t accepted = 1u;
            if(frame->data_length == 4u) {
                uint16_t mv = (uint16_t)frame->data_and_checksum[2] |
                    (uint16_t)((uint16_t)frame->data_and_checksum[3] << 8);
                accepted = battery_shutdown_test_voltage_set(
                    frame->data_and_checksum[1], mv);
            }
            uint16_t mv = battery_shutdown_test_voltage_get();
            uint8_t response[5] = {0x8Bu, accepted,
                battery_shutdown_test_voltage_enabled(),
                (uint8_t)mv, (uint8_t)(mv >> 8)};
            packet_transmit(&packet_controller, PACKET_FUNC_MOTOR,
                            response, sizeof(response));
            break;
        }
#endif

        case MOTOR_REQUEST_SHUTDOWN: {
            if(frame->data_length != 1u && frame->data_length != 2u) return;
            if(frame->data_length == 2u &&
               frame->data_and_checksum[1] != MOTOR_SHUTDOWN_REASON_HOST) return;
            if(frame->data_length == 2u) {
                battery_shutdown_host_request(HAL_GetTick());
            }
            packet_send_shutdown_status();
            break;
        }

        case MOTOR_DIAGNOSTIC_QUERY: {
            if(frame->data_length != 2 || frame->data_and_checksum[1] >= 4) {
                return;
            }
            uint8_t motor_id = frame->data_and_checksum[1];
            volatile MotorDiagnosticSnapshot *snapshot = &motor_diagnostic_snapshot[motor_id];
            uint32_t sequence_start;
            uint32_t sequence_end;
            PacketReportMotorDiagnosticTypeDef report;
            for(;;) {
                sequence_start = snapshot->sequence;
                if(sequence_start & 1u) {
                    continue;
                }
                report.command = MOTOR_DIAGNOSTIC_REPLY;
                report.motor_id = motor_id;
                report.control_enabled = snapshot->control_enabled;
                report.motor_callback_entries = motor_callback_entries;
                report.single_commands_accepted = motor_single_accepted[motor_id];
                report.tim7_ticks = snapshot->tim7_ticks;
                report.measured_rps = snapshot->measured_rps;
                report.pid_output = snapshot->pid_output;
                report.current_pwm = snapshot->current_pwm;
                report.last_pwm_command = snapshot->last_pwm_command;
                report.tim1_ccr3 = snapshot->tim1_ccr3;
                report.tim1_ccr4 = snapshot->tim1_ccr4;
                report.tim1_ccer = snapshot->tim1_ccer;
                report.tim1_bdtr = snapshot->tim1_bdtr;
                report.tim1_cr1 = snapshot->tim1_cr1;
                sequence_end = snapshot->sequence;
                if(sequence_start == sequence_end) {
                    break;
                }
            }
            packet_transmit(&packet_controller, PACKET_FUNC_MOTOR, &report, sizeof(report));
            break;
        }

        case MOTOR_WATCHDOG_QUERY: {
            if(frame->data_length != 1) {
                return;
            }
            PacketReportMotorWatchdogTypeDef report = {0};
            uint32_t primask = motor_state_lock();
            report.command = MOTOR_WATCHDOG_REPLY;
            report.flags = (motor_watchdog.armed ? 0x01u : 0u) |
                           (motor_watchdog.timed_out ? 0x02u : 0u);
            report.timeout_ms = MOTOR_WATCHDOG_TIMEOUT_MS;
            report.timeout_count = motor_watchdog.timeout_count;
            motor_state_unlock(primask);
            packet_transmit(&packet_controller, PACKET_FUNC_MOTOR,
                            &report, sizeof(report));
            break;
        }

        case MOTOR_FIRMWARE_ID_QUERY: {
            static const char identity[] = RRC_BUILD_ID;
            uint8_t report[64];
            size_t identity_length = sizeof(identity) - 1u;
            if(identity_length > sizeof(report) - 1u) {
                identity_length = sizeof(report) - 1u;
            }
            report[0] = MOTOR_FIRMWARE_ID_REPLY;
            memcpy(&report[1], identity, identity_length);
            packet_transmit(&packet_controller, PACKET_FUNC_MOTOR, report,
                            (uint8_t)(identity_length + 1u));
            break;
        }

        default:
            break;
    }
}

void motor_diagnostics_capture_from_isr(void)
{
    ++motor_tim7_ticks;
    motor_sample_timestamp_us += MOTOR_CONTROL_PERIOD_US;
    for(uint8_t i = 0; i < 4; ++i) {
        EncoderMotorObjectTypeDef *motor = motors[i];
        volatile MotorDiagnosticSnapshot *snapshot = &motor_diagnostic_snapshot[i];
        ++snapshot->sequence;
        snapshot->tim7_ticks = motor_tim7_ticks;
        snapshot->control_enabled = motor->control_enabled;
        snapshot->measured_rps = motor->rps;
        snapshot->pid_output = motor->pid_controller.output;
        snapshot->current_pwm = (int16_t)motor->current_pulse;
        snapshot->last_pwm_command = (int16_t)motor->applied_pulse;
        snapshot->tim1_ccr3 = (uint16_t)__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_3);
        snapshot->tim1_ccr4 = (uint16_t)__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4);
        snapshot->tim1_ccer = (uint16_t)TIM1->CCER;
        snapshot->tim1_bdtr = (uint16_t)TIM1->BDTR;
        snapshot->tim1_cr1 = (uint16_t)TIM1->CR1;
        ++snapshot->sequence;
    }

    if((motor_tim7_ticks % MOTOR_TELEMETRY_DIVISOR) == 0u) {
        ++motor_telemetry_packet_sequence;
        motor_encoder_telemetry.valid = 1;
        motor_encoder_telemetry.timestamp_us = motor_sample_timestamp_us;
        motor_encoder_telemetry.packet_sequence = motor_telemetry_packet_sequence;
        for(uint8_t i = 0; i < 4; ++i) {
            motor_encoder_telemetry.encoder_counts[i] = motors[i]->counter;
            motor_encoder_telemetry.measured_rps[i] = motors[i]->rps;
        }
    }
}

static void write_u32_le(uint8_t *destination, uint32_t value)
{
    for(uint8_t i = 0; i < 4; ++i) {
        destination[i] = (uint8_t)(value >> (8u * i));
    }
}

static void write_u64_le(uint8_t *destination, uint64_t value)
{
    for(uint8_t i = 0; i < 8; ++i) {
        destination[i] = (uint8_t)(value >> (8u * i));
    }
}

static void motor_encoder_telemetry_task_entry(void *argument)
{
    extern osMessageQueueId_t packet_tx_queueHandle;
    uint32_t last_sent_sequence = 0;
    uint8_t have_sent_sequence = 0;

    for(;;) {
        uint64_t timestamp_us;
        uint32_t packet_sequence;
        uint8_t snapshot_valid;
        int64_t counts[4];
        float speeds_rps[4];
        uint32_t primask;

        osDelay(1000u / MOTOR_ENCODER_TELEMETRY_RATE_HZ);

        primask = motor_state_lock();
        snapshot_valid = motor_encoder_telemetry.valid;
        timestamp_us = motor_encoder_telemetry.timestamp_us;
        packet_sequence = motor_encoder_telemetry.packet_sequence;
        for(uint8_t i = 0; i < 4; ++i) {
            counts[i] = motor_encoder_telemetry.encoder_counts[i];
            speeds_rps[i] = motor_encoder_telemetry.measured_rps[i];
        }
        motor_state_unlock(primask);

        if(!snapshot_valid ||
           (have_sent_sequence && packet_sequence == last_sent_sequence)) {
            continue;
        }

        /* Drop this sample when TX is backed up; the next loop sends only the
         * newest snapshot. This keeps telemetry from accumulating stale data. */
        if(osMessageQueueGetCount(packet_tx_queueHandle) >=
           MOTOR_TELEMETRY_TX_QUEUE_LIMIT) {
            last_sent_sequence = packet_sequence;
            have_sent_sequence = 1;
            continue;
        }

        uint8_t payload[61];
        size_t offset = 0;
        payload[offset++] = MOTOR_ENCODER_TELEMETRY;
        write_u64_le(&payload[offset], timestamp_us);
        offset += 8;
        write_u32_le(&payload[offset], packet_sequence);
        offset += 4;
        for(uint8_t i = 0; i < 4; ++i) {
            write_u64_le(&payload[offset], (uint64_t)counts[i]);
            offset += 8;
        }
        for(uint8_t i = 0; i < 4; ++i) {
            uint32_t float_bits;
            memcpy(&float_bits, &speeds_rps[i], sizeof(float_bits));
            write_u32_le(&payload[offset], float_bits);
            offset += 4;
        }

        (void)packet_transmit(&packet_controller, PACKET_FUNC_MOTOR,
                              payload, offset);
        last_sent_sequence = packet_sequence;
        have_sent_sequence = 1;
    }
}



void packet_handle_init(void)
{
    packet_register_callback(&packet_controller, PACKET_FUNC_LED, packet_led_handle);
    packet_register_callback(&packet_controller, PACKET_FUNC_BUZZER, packet_buzzer_handle);
    packet_register_callback(&packet_controller, PACKET_FUNC_MOTOR, packet_motor_handle);
    packet_register_callback(&packet_controller, PACKET_FUNC_BUS_SERVO, packet_serial_servo_handle);
    packet_register_callback(&packet_controller, PACKET_FUNC_PWM_SERVO, packet_pwm_servo_handle);
#if ENABLE_OLED
	packet_register_callback(&packet_controller, PACKET_FUNC_OLED, packet_oled_handle);
#endif
    osThreadId_t telemetry_task = osThreadNew(motor_encoder_telemetry_task_entry,
                                               NULL, &motor_telemetry_task_attributes);
#ifdef STARTUP_DIAGNOSTICS
    if(telemetry_task == NULL) {
        startup_diag_fault(STARTUP_FAULT_RTOS_OBJECT);
    }
#else
    (void)telemetry_task;
#endif
}

