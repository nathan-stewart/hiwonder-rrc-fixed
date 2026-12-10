#ifndef __GLOBAL_H_
#define __GLOBAL_H_

#include "global_conf.h"

#include "SEGGER_RTT.h"
#include "main.h"

#include "stm32f4xx_hal.h"

#include "i2c.h"
#include "usart.h"
#include "spi.h"
#include "dma.h"
#include "tim.h"
#include "lwrb.h"
#include "lwmem.h"

#include "button.h"
#include "led.h"
#include "buzzer.h"
#include "display.h"
#include "display_st7735.h"
#include "encoder_motor.h"
#include "motor_watchdog.h"
#include "battery_shutdown.h"
#include "pid.h"
#include "log.h"
#include "pwm_servo.h"
#include "imu.h"
#include "packet.h"
#include "usbh_hid_gamepad.h"
#include "object.h"
#include "chassis.h"
#include "serial_servo.h"

// System-wide global variables
extern struct PacketController packet_controller;
extern ButtonObjectTypeDef *buttons[2];
extern BuzzerObjectTypeDef *buzzers[1];
extern LEDObjectTypeDef *leds[1];
extern DisplayObjectTypeDef *lcd;
extern IMU_ObjectTypeDef *imus[1];
extern PWMServoObjectTypeDef *pwm_servos[4];
extern EncoderMotorObjectTypeDef *motors[4];
extern MotorWatchdogTypeDef motor_watchdog;
extern ChassisTypeDef *chassis;
extern SerialServoControllerTypeDef serial_servo_controller;


typedef struct{
	ObjectTypeIDEnum type_id;
	HID_GAMEPAD_Info_TypeDef status;
}GamepadStatusObjectTypeDef;


void set_chassis_type(uint8_t chassis_type);
void motor_watchdog_control_tick_from_isr(void);
void motor_latch_shutdown(uint8_t reason);
uint8_t motor_battery_shutdown_is_latched(void);
uint8_t motor_shutdown_get_reason(void);
uint8_t battery_motor_commands_allowed(void);
typedef struct {
    uint32_t callbacks;
    uint32_t valid_measurements;
    uint32_t report_attempts;
    uint32_t report_tx_failures;
} BatteryTimerDiagnostics;
BatteryTimerDiagnostics battery_timer_diagnostics(void);
void battery_shutdown_initialize(void);
BatteryShutdownConfig battery_shutdown_config_get(void);
uint8_t battery_shutdown_config_set(const BatteryShutdownConfig *config);
BatteryShutdownMode battery_shutdown_mode_get(void);
uint8_t battery_shutdown_undervoltage_pending(void);
uint32_t battery_shutdown_remaining_get(uint32_t now_ms);
uint32_t battery_shutdown_protection_started_get(void);
uint8_t battery_shutdown_host_request(uint32_t now_ms);
uint8_t battery_shutdown_test_voltage_set(uint8_t enabled, uint16_t voltage_mv);
uint8_t battery_shutdown_test_voltage_enabled(void);
uint16_t battery_shutdown_test_voltage_get(void);
void packet_send_shutdown_status(void);


#endif

