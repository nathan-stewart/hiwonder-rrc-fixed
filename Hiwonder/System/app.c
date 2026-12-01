/** * @file app.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Main application logic * @version 0.1 * @date 2023-05-08 * * @copyright Copyright (c) 2023 * */

#include "cmsis_os2.h"
#include "led.h"
#include "lwmem_porting.h"
#include "global.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "global.h"
#include "adc.h"
#include "u8g2_porting.h"
#include "packet_reports.h"
#include "packet_handle.h"
#include "serial_servo.h"
#include "startup_diagnostics.h"
#ifdef RGB_LED_ENABLED
#include "rgb_led.h"
#endif


void buzzers_init(void);
void buttons_init(void);
void leds_init(void);
void motors_init(void);
void serial_servo_init(void);
void pwm_servos_init(void);
void sbus_init(void);
void chassis_init(void);


void button_event_callback(ButtonObjectTypeDef *button,  ButtonEventIDEnum event)
{
    PacketReportKeyEventTypeDef report = {
        .key_id = button->id,
        .event = (uint8_t)(int)event,
    };
    packet_transmit(&packet_controller, PACKET_FUNC_KEY, &report, sizeof(PacketReportKeyEventTypeDef));
	if(event == BUTTON_EVENT_CLICK) {
		buzzer_didi(buzzers[0], 2000, 50, 50, 1);
	}
}

void app_task_entry(void *argument)
{
#ifdef STARTUP_DIAGNOSTICS
    startup_diag_mark(STARTUP_STAGE_APP_TASK);
#endif
#ifndef SCHEDULER_BLINK_PROBE
    extern osTimerId_t led_timerHandle;
#endif
    extern osTimerId_t buzzer_timerHandle;
    extern osTimerId_t button_timerHandle;
    extern osTimerId_t battery_check_timerHandle;
    extern osMessageQueueId_t moving_ctrl_queueHandle;
    extern osMessageQueueId_t bluetooth_tx_queueHandle;

    motors_init();
    battery_shutdown_initialize();
    pwm_servos_init();
	serial_servo_init();
    leds_init();
#ifdef RGB_HARDWARE_TEST
    rgb_led_init();
#endif
    buzzers_init();
#ifdef BUZZER_GPIO_SQUARE_PROBE
    /* Bypass the buzzer queue and TIM12; test PA6 and the board buzzer circuit directly. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t half_period_cycles = SystemCoreClock / 4000U;
    for (unsigned i = 0; i < 2000; ++i) {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        uint32_t start = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - start) < half_period_cycles) { }
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        start = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - start) < half_period_cycles) { }
    }
#endif
#ifdef BUZZER_GPIO_PROBE
    /* Pulse PA6 directly to separate GPIO/board output from TIM12. */
    for (unsigned i = 0; i < 150; ++i) {
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        osDelay(1);
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        osDelay(1);
    }
#endif
    buttons_init();
	
    button_register_callback(buttons[0], button_event_callback);
    button_register_callback(buttons[1], button_event_callback);

    /* Register command handlers before low-battery monitoring can report UVLO. */
    packet_handle_init();

    /* Keep the board's active-low system LED visibly alive in normal builds. */
#ifdef STARTUP_DIAGNOSTICS
    if(led_flash(leds[0], 150u, 850u, 0u) != 0) {
        startup_diag_fault(STARTUP_FAULT_RTOS_OBJECT);
    }
#else
    (void)led_flash(leds[0], 150u, 850u, 0u);
#endif

#ifdef STARTUP_DIAGNOSTICS
    if(osTimerStart(led_timerHandle, LED_TASK_PERIOD) != osOK ||
       osTimerStart(buzzer_timerHandle, BUZZER_TASK_PERIOD) != osOK ||
       osTimerStart(button_timerHandle, BUTTON_TASK_PERIOD) != osOK ||
       osTimerStart(battery_check_timerHandle, BATTERY_TASK_PERIOD) != osOK) {
        startup_diag_fault(STARTUP_FAULT_RTOS_OBJECT);
    }
#elif !defined(SCHEDULER_BLINK_PROBE)
    osTimerStart(led_timerHandle, LED_TASK_PERIOD);
    osTimerStart(buzzer_timerHandle, BUZZER_TASK_PERIOD);
    osTimerStart(button_timerHandle, BUTTON_TASK_PERIOD);
    osTimerStart(battery_check_timerHandle, BATTERY_TASK_PERIOD);
#else
    osStatus_t buzzer_status = osTimerStart(buzzer_timerHandle, BUZZER_TASK_PERIOD);
    osStatus_t button_status = osTimerStart(button_timerHandle, BUTTON_TASK_PERIOD);
    osStatus_t battery_status = osTimerStart(battery_check_timerHandle, BATTERY_TASK_PERIOD);
#endif
#ifdef RGB_STATUS_LED
    rgb_led_status_mark_ready();
#endif
#ifdef RGB_HARDWARE_TEST
    rgb_led_hardware_test_once();
#endif
#ifdef SCHEDULER_BLINK_PROBE
    extern volatile uint32_t scheduler_probe_app_ready;
    /* The heartbeat also requires successful app initialization and timer starts. */
    scheduler_probe_app_ready = (buzzer_status == osOK && button_status == osOK &&
                                 battery_status == osOK);
#endif

//    char msg = '\0';
//    uint8_t msg_prio;
//    osMessageQueueReset(moving_ctrl_queueHandle);

//    chassis_init();
//    set_chassis_type(CHASSIS_TYPE_TI4WD);

    for(;;) {
#ifdef RGB_STATUS_LED
        rgb_led_status_service(HAL_GetTick());
        osDelay(50u);
#else
		osDelay(10000);
#endif
    }
}



