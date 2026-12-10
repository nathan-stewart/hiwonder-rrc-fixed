#include "adc.h"
#include "global.h"
#include "global_conf.h"
#include "buzzer.h"
#include "packet_reports.h"
#include "packet.h"
#ifdef PD10_PD11_HOST_DIAGNOSTIC
#include "discrete_leds.h"
#endif
#define MOTOR_SHUTDOWN_REASON_HOST 1u
#define MOTOR_SHUTDOWN_REASON_UNDERVOLTAGE 2u

float battery_volt = 0.0f; /* Filtered pack voltage, in millivolts */
static uint16_t adc_value[2];
static volatile BatteryTimerDiagnostics timer_diagnostics;
static uint32_t last_shutdown_status_ms;
static BatteryShutdownStateTypeDef battery_shutdown_state;
static BatteryShutdownConfig battery_shutdown_config = {
    BATTERY_SHUTDOWN_DEFAULT_V3_MV,
    BATTERY_SHUTDOWN_DEFAULT_PERSISTENCE_MS,
    BATTERY_SHUTDOWN_DEFAULT_GRACE_MS
};
/* Schematic and firmware inspection found no MCU-controlled Pi rail. */
static const BatteryPowerControlBackend power_control_backend = {0u, 0, 0};
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
static uint8_t test_voltage_enabled;
static uint16_t test_voltage_mv;
#endif

static uint32_t shutdown_state_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void shutdown_state_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

extern osMessageQueueId_t lvgl_event_queueHandle;
#if ENABLE_BLUETOOTH&&ENABLE_BLUETOOTH_BATTERY_REPORT /* Included when Bluetooth voltage reporting is enabled */
extern osMessageQueueId_t bluetooth_tx_queueHandle; /* Bluetooth transmit queue */
#endif


BatteryTimerDiagnostics battery_timer_diagnostics(void)
{
    uint32_t primask = shutdown_state_lock();
    BatteryTimerDiagnostics snapshot = timer_diagnostics;
    shutdown_state_unlock(primask);
    return snapshot;
}

void battery_check_timer_callback(void *argument)
{
    ++timer_diagnostics.callbacks;
    uint8_t measurement_valid = 0u;
    if(adc_value[0] != 0 && adc_value[0] != 4095) { /* Internal reference voltage cannot be 0 or the calculation is invalid */
        //float vdda = 3300.0f * ((float)(*((__IO uint16_t*)(0x1FFF7A2A)))) / ((float)adc_value[0]);
        //float volt = vdda / 4095.0f * ((float)adc_value[1]) * 11.0f ; /* 100k + 10k resistor divider; actual voltage is 11 times the measured voltage */
		float volt = 1210.0f / ((float)adc_value[0]) * ((float)adc_value[1]) * 11.0f;
		if(volt <= 20000) { /* ADC reading above this is invalid */
			battery_volt = battery_volt == 0 ? volt : battery_volt * 0.95f + volt * 0.05f;
			measurement_valid = 1u;
            ++timer_diagnostics.valid_measurements;
		}
    }
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, 2);

    uint32_t now_ms = HAL_GetTick();
    uint16_t policy_voltage_mv = (uint16_t)(battery_volt + 0.5f);
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
    if(test_voltage_enabled) {
        policy_voltage_mv = test_voltage_mv;
        measurement_valid = 1u;
    }
#endif
    uint32_t primask = shutdown_state_lock();
    uint8_t actions = battery_shutdown_update(&battery_shutdown_state,
        &battery_shutdown_config, policy_voltage_mv,
        measurement_valid, now_ms);
    if(actions & BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT) {
        motor_latch_shutdown(MOTOR_SHUTDOWN_REASON_UNDERVOLTAGE);
    }
    if(actions & BATTERY_SHUTDOWN_ACTION_STOP_LOCATOR)
        buzzer_distress_stop(buzzers[0]);
    uint8_t status_due = (actions & (BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION |
                                     BATTERY_SHUTDOWN_ACTION_RETRIEVAL)) != 0u;
#ifdef PD10_PD11_HOST_DIAGNOSTIC
    uint8_t protection_latched = battery_shutdown_state.mode ==
        BATTERY_SHUTDOWN_BATTERY_PROTECTION;
#endif
    if(battery_shutdown_mode_get() == BATTERY_SHUTDOWN_PENDING &&
       (uint32_t)(now_ms - last_shutdown_status_ms) >= 1000u) {
        last_shutdown_status_ms = now_ms;
        status_due = 1u;
    }
    shutdown_state_unlock(primask);
#ifdef PD10_PD11_HOST_DIAGNOSTIC
    if(protection_latched) discrete_leds_diagnostic_release();
#endif
    if(actions & BATTERY_SHUTDOWN_ACTION_RETRIEVAL)
        (void)battery_shutdown_apply_power_action(&power_control_backend, actions,
            BATTERY_SHUTDOWN_REASON_HOST);
    if(actions & BATTERY_SHUTDOWN_ACTION_BATTERY_PROTECTION)
        (void)battery_shutdown_apply_power_action(&power_control_backend, actions,
            BATTERY_SHUTDOWN_REASON_UNDERVOLTAGE);
    if(status_due) packet_send_shutdown_status();
    static int battery_report_count = 0;
    battery_report_count++;

    if(battery_report_count >= (int)(BATTERY_REPORT_INTERVAL_MS / BATTERY_TASK_PERIOD)) { /* Periodic battery telemetry report */
        battery_report_count = 0;
		PacketReportBatteryVoltageTypeDef report;
		report.sub_cmd = 0x04;
		report.voltage = (int)(battery_volt + 0.5f);
        ++timer_diagnostics.report_attempts;
        if(packet_transmit(&packet_controller, PACKET_FUNC_SYS, &report, sizeof(report)) != 0)
            ++timer_diagnostics.report_tx_failures;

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

}

uint8_t battery_motor_commands_allowed(void)
{
    return battery_shutdown_commands_allowed(&battery_shutdown_state) &&
           !motor_battery_shutdown_is_latched();
}

void battery_shutdown_initialize(void)
{
    battery_shutdown_init(&battery_shutdown_state);
}

BatteryShutdownConfig battery_shutdown_config_get(void)
{
    uint32_t primask = shutdown_state_lock();
    BatteryShutdownConfig config = battery_shutdown_config;
    shutdown_state_unlock(primask);
    return config;
}

uint8_t battery_shutdown_config_set(const BatteryShutdownConfig *config)
{
    uint32_t primask = shutdown_state_lock();
    uint8_t accepted = battery_shutdown_set_config(&battery_shutdown_state,
        &battery_shutdown_config, config);
    shutdown_state_unlock(primask);
    return accepted;
}

BatteryShutdownMode battery_shutdown_mode_get(void)
{
    uint32_t primask = shutdown_state_lock();
    BatteryShutdownMode mode = battery_shutdown_state.mode;
    shutdown_state_unlock(primask);
    return mode;
}

uint8_t battery_shutdown_undervoltage_pending(void)
{
    uint32_t primask = shutdown_state_lock();
    uint8_t pending = battery_shutdown_state.below_timing &&
        battery_shutdown_state.mode != BATTERY_SHUTDOWN_BATTERY_PROTECTION;
    shutdown_state_unlock(primask);
    return pending;
}

uint32_t battery_shutdown_remaining_get(uint32_t now_ms)
{
    uint32_t primask = shutdown_state_lock();
    uint32_t remaining = battery_shutdown_remaining_ms(&battery_shutdown_state,
        &battery_shutdown_config, now_ms);
    shutdown_state_unlock(primask);
    return remaining;
}

uint32_t battery_shutdown_protection_started_get(void)
{
    uint32_t primask = shutdown_state_lock();
    uint32_t started = battery_shutdown_protection_started_ms(
        &battery_shutdown_state);
    shutdown_state_unlock(primask);
    return started;
}

uint8_t battery_shutdown_host_request(uint32_t now_ms)
{
    uint32_t primask = shutdown_state_lock();
    uint8_t actions = battery_shutdown_request_host(&battery_shutdown_state, now_ms);
    if(actions & BATTERY_SHUTDOWN_ACTION_START_LOCATOR)
        last_shutdown_status_ms = now_ms;
    if(actions & BATTERY_SHUTDOWN_ACTION_MOTOR_LOCKOUT) {
        motor_latch_shutdown(MOTOR_SHUTDOWN_REASON_HOST);
        buzzer_distress_activate(buzzers[0]);
    }
    shutdown_state_unlock(primask);
    return actions;
}

uint8_t battery_shutdown_test_voltage_set(uint8_t enabled, uint16_t voltage_mv)
{
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
    if(enabled > 1u || (enabled && (voltage_mv < 1000u || voltage_mv > 20000u)))
        return 0u;
    test_voltage_enabled = enabled;
    if(enabled) test_voltage_mv = voltage_mv;
    return 1u;
#else
    (void)enabled;
    (void)voltage_mv;
    return 0u;
#endif
}

uint8_t battery_shutdown_test_voltage_enabled(void)
{
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
    return test_voltage_enabled;
#else
    return 0u;
#endif
}

uint16_t battery_shutdown_test_voltage_get(void)
{
#ifdef BATTERY_SHUTDOWN_DIAGNOSTIC
    return test_voltage_mv;
#else
    return 0u;
#endif
}
