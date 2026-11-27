/** * @file packet_reports.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief All UART communication reports * @version 0.1 * @date 2023-05-31 * * @copyright Copyright (c) 2023 * */
#include <stdint.h>

#pragma pack(1)
typedef union  {
    float array[4];
    struct {
        float w;
        float x;
        float y;
        float z;
    } element;
} PacketReportIMU_Quat_TypeDef;

typedef struct {
	uint8_t sub_cmd;
	uint16_t voltage;
}PacketReportBatteryVoltageTypeDef;

typedef union  {
    struct {
		float accel_array[3];
		float gyro_array[3];
	}array;
    struct {
        struct {
            float x;
            float y;
            float z;
        } accel;
        struct {
            float x;
            float y;
            float z;
        } gyro;
    } element;
} PacketReportIMU_Raw_TypeDef;

typedef struct  {
    uint8_t key_id;
    uint8_t event;
} PacketReportKeyEventTypeDef;

typedef struct {
	uint8_t servo_id;
	uint8_t sub_command;
	uint8_t success;
	uint8_t args[8];
}PacketReportSerialServoTypeDef;

typedef struct {
    uint16_t buttons;
	uint8_t hat;
    int8_t lx;
    int8_t ly;
    int8_t rx;
    int8_t ry;
} PacketReportGamepadTypeDef;
	
typedef struct {
    int16_t channels[16];
	uint8_t ch17;
	uint8_t ch18;
    uint8_t signal_loss;
    uint8_t fail_safe;
}PacketReportSBusTypeDef;

typedef struct {
	uint8_t servo_id;
	uint8_t sub_command;
	uint8_t args[8];
}PacketReportPWMServoTypeDef;

typedef struct {
    uint8_t command;
    uint8_t motor_id;
    uint8_t control_enabled;
    uint8_t pd3_high;
    uint32_t motor_callback_entries;
    uint32_t single_commands_accepted;
    uint32_t tim7_ticks;
    float measured_rps;
    float pid_output;
    int16_t current_pwm;
    int16_t last_pwm_command;
    uint16_t tim1_ccr3;
    uint16_t tim1_ccr4;
    uint16_t tim1_ccer;
    uint16_t tim1_bdtr;
    uint16_t tim1_cr1;
} PacketReportMotorDiagnosticTypeDef;

typedef struct {
    uint8_t command;
    uint8_t flags; /* bit 0: armed, bit 1: most recent expiry occurred */
    uint16_t timeout_ms;
    uint32_t timeout_count;
} PacketReportMotorWatchdogTypeDef;
#pragma pack()
