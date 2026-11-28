#include "adc.h"
#include "global.h"
#include "global_conf.h"
#include "buzzer.h"
#include "packet_reports.h"
#include "packet.h"
#include "buzzer.h"

float battery_volt = 0.0f; /* Filtered pack voltage, in millivolts */
static uint16_t adc_value[2];
static BatteryShutdownStateTypeDef battery_shutdown_state;
static uint16_t battery_shutdown_threshold_mv = BATTERY_SHUTDOWN_THRESHOLD_MV;

extern osMessageQueueId_t lvgl_event_queueHandle;
#if ENABLE_BLUETOOTH&&ENABLE_BLUETOOTH_BATTERY_REPORT /* Included when Bluetooth voltage reporting is enabled */
extern osMessageQueueId_t bluetooth_tx_queueHandle; /* Bluetooth transmit queue */
#endif


void battery_check_timer_callback(void *argument)
{
    uint8_t measurement_valid = 0u;
    if(adc_value[0] != 0 && adc_value[0] != 4095) { /* Internal reference voltage cannot be 0 or the calculation is invalid */
        //float vdda = 3300.0f * ((float)(*((__IO uint16_t*)(0x1FFF7A2A)))) / ((float)adc_value[0]);
        //float volt = vdda / 4095.0f * ((float)adc_value[1]) * 11.0f ; /* 100k + 10k resistor divider; actual voltage is 11 times the measured voltage */
		float volt = 1210.0f / ((float)adc_value[0]) * ((float)adc_value[1]) * 11.0f;
		if(volt <= 20000) { /* ADC reading above this is invalid */
			battery_volt = battery_volt == 0 ? volt : battery_volt * 0.95f + volt * 0.05f;
			measurement_valid = 1u;
		}
    }
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, 2);

    if(battery_shutdown_update(&battery_shutdown_state,
                               (uint16_t)(battery_volt + 0.5f),
                               battery_shutdown_threshold_mv,
                               measurement_valid)) {
        motor_latch_battery_shutdown();
        buzzer_distress_activate(buzzers[0]);
        packet_send_shutdown_status();
    }
    static int battery_report_count = 0;
    battery_report_count++;

    if(battery_report_count >= (int)(BATTERY_REPORT_INTERVAL_MS / BATTERY_TASK_PERIOD)) { /* Periodic battery telemetry report */
        battery_report_count = 0;
		PacketReportBatteryVoltageTypeDef report;
		report.sub_cmd = 0x04;
		report.voltage = (int)(battery_volt + 0.5f);
        packet_transmit(&packet_controller, PACKET_FUNC_SYS, &report, sizeof(PacketReportBatteryVoltageTypeDef));

#if ENABLE_OLED
		extern int oled_battery;
		oled_battery = (int)(battery_volt + 0.5f);
#endif
		
#if ENABLE_LVGL
        ObjectTypeDef object;
        object.structure.type_id = OBJECT_TYPE_ID_BATTERY_VOLTAGE;
        *((uint16_t*)object.structure.data) = (int)(battery_volt + 0.5f);
        osMessageQueuePut(lvgl_event_queueHandle, &object, 0, 0);
#endif

#if  ENABLE_BLUETOOTH&&ENABLE_BLUETOOTH_BATTERY_REPORT
        char msg[8];
        sprintf(&msg[1], "V%dV", (int)(battery_volt + 0.5f)); /* Format Bluetooth battery message */
        msg[0] = strlen(&msg[1]);
        osMessageQueuePut(bluetooth_tx_queueHandle, msg, 0, 0); /* Push into transmit queue */
#endif
    }

#if ENABLE_BATTERY_LOW_ALARM
    static int count = 0;
    if(battery_volt < BATTERY_LOW_ALARM_THRESHOLD && battery_volt > 4900) {
        count++;
    } else {
        count = 0;
    }
    if(count > (int)(10 * 1000 / BATTERY_TASK_PERIOD)) { /* Trigger the alarm once every 10 s */
        buzzer_didi(buzzers[0], 2100, 800, 200, 5);
        count = 0;
    }
#endif
}

uint8_t battery_motor_commands_allowed(void)
{
    return battery_shutdown_commands_allowed(&battery_shutdown_state) &&
           !motor_battery_shutdown_is_latched();
}

void battery_shutdown_initialize(void)
{
    battery_shutdown_init(&battery_shutdown_state);
    battery_shutdown_threshold_mv = BATTERY_SHUTDOWN_THRESHOLD_MV;
}

uint16_t battery_shutdown_threshold_get(void)
{
    return battery_shutdown_threshold_mv;
}

uint8_t battery_shutdown_threshold_set(uint16_t threshold_mv)
{
    if(threshold_mv < BATTERY_SHUTDOWN_THRESHOLD_MV || threshold_mv > 11000u ||
       motor_battery_shutdown_is_latched()) return 0u;
    battery_shutdown_threshold_mv = threshold_mv;
    return 1u;
}
