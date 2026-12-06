#ifndef __RGB_LED_H_
#define __RGB_LED_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "rgb_status_logic.h"

void rgb_led_init(void);
HAL_StatusTypeDef rgb_led_set_color(uint8_t led, uint8_t red, uint8_t green,
                                   uint8_t blue);
HAL_StatusTypeDef rgb_led_flush(void);
HAL_StatusTypeDef rgb_led_wait_for_transfer(uint32_t timeout_ms);
void rgb_led_hardware_test_once(void);

void rgb_led_status_start(void);
void rgb_led_status_mark_ready(void);
void rgb_led_status_service(uint32_t now_ms);
uint8_t rgb_led_status_accept_host_payload(const uint8_t *payload,
                                           uint8_t length, uint32_t now_ms);
void rgb_led_status_report_internal_fault(void);

#ifdef PD10_PD11_HOST_DIAGNOSTIC
typedef struct {
    uint8_t host_state;
    uint8_t host_seen;
    uint8_t final_latched;
    uint8_t final_complete;
    uint32_t final_started_ms;
    uint16_t final_grace_ms;
} RGBLedDiagnosticSnapshot;

void rgb_led_diagnostic_snapshot(uint32_t now_ms,
                                 RGBLedDiagnosticSnapshot *snapshot);
#endif

#endif
