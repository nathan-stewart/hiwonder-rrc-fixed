#ifndef __GLOBAL_CONF_H
#define __GLOBAL_CONF_H

#define ENABLE_IMU  1                     /* Whether IMU task is enabled */
#define ENABLE_LVGL 0                     /* Whether LVGL task is enabled */
#define ENABLE_SBUS 1                     /* Whether SBUS task is enabled */
#define ENABLE_BLUETOOTH                1 /* Whether Bluetooth is enabled */
#define ENABLE_OLED 1                    /* Whether OLED display is enabled */
#define ENABLE_BLUETOOTH_BATTERY_REPORT 1 /* Whether Bluetooth voltage reporting is enabled */
#define ENABLE_BATTERY_LOW_ALARM        1 /* Whether low-voltage alarm is enabled */


//#define BATTERY_LOW_ALARM_THRESHOLD 6300 /* Low-voltage alarm threshold, in millivolts */
#define BATTERY_LOW_ALARM_THRESHOLD 9600
#define BATTERY_SHUTDOWN_THRESHOLD_MV 10500u /* 3.5 V/cell for a 3S LiPo */


#define KEY1_PUSHED_LEVEL 0
#define KEY2_PUSHED_LEVEL 0
#define LED_SYS_LEVEL_ON  0

#define LED_TASK_PERIOD     30u /* LED state refresh interval */
#define BUZZER_TASK_PERIOD  30u /* Buzzer state refresh interval */
#define BUTTON_TASK_PERIOD  30u /* On-board button scan interval */
#define BATTERY_TASK_PERIOD 50u /* Battery measurement interval */
#ifndef BATTERY_REPORT_INTERVAL_MS
#define BATTERY_REPORT_INTERVAL_MS 500u /* Battery telemetry report interval (2 Hz) */
#endif

#endif

