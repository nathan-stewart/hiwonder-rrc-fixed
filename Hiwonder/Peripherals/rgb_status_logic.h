#ifndef __RGB_STATUS_LOGIC_H_
#define __RGB_STATUS_LOGIC_H_

#include <stdint.h>

#ifndef RGB_HOST_PRESENCE_TIMEOUT_MS
#define RGB_HOST_PRESENCE_TIMEOUT_MS 2000u
#endif
#ifndef RGB_DIAGNOSTIC_OVERRIDE_MS
#define RGB_DIAGNOSTIC_OVERRIDE_MS 5000u
#endif
#ifndef RGB_FINAL_SHUTDOWN_GRACE_MS
#define RGB_FINAL_SHUTDOWN_GRACE_MS 2000u
#endif

#if RGB_HOST_PRESENCE_TIMEOUT_MS == 0u || RGB_HOST_PRESENCE_TIMEOUT_MS > 2147483647u
#error "RGB host presence timeout must be in 1..2147483647 ms"
#endif
#if RGB_DIAGNOSTIC_OVERRIDE_MS == 0u || RGB_DIAGNOSTIC_OVERRIDE_MS > 2147483647u
#error "RGB diagnostic override timeout must be in 1..2147483647 ms"
#endif
#if RGB_FINAL_SHUTDOWN_GRACE_MS > 10000u
#error "RGB final shutdown grace must be in 0..10000 ms"
#endif

#define RGB_FINAL_SHUTDOWN_GRACE_MAX_MS 10000u
#define RGB_STATUS_BRIGHTNESS 8u
#define INDICATOR_HEARTBEAT_RISE_MS 500u
#define INDICATOR_HEARTBEAT_FALL_MS 500u
#define INDICATOR_HEARTBEAT_DARK_MS 1000u
#define INDICATOR_HEARTBEAT_PERIOD_MS (INDICATOR_HEARTBEAT_RISE_MS + \
                                       INDICATOR_HEARTBEAT_FALL_MS + \
                                       INDICATOR_HEARTBEAT_DARK_MS)
#define RGB_HEARTBEAT_PEAK_BRIGHTNESS 10u
#define RGB_DISCRETE_PWM_SLOTS 20u
#define RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS 8u

typedef enum {
    RGB_HOST_STATE_INITIALIZING = 0u,
    RGB_HOST_STATE_READY_IDLE = 1u,
    RGB_HOST_STATE_AUTONOMOUS = 2u,
    RGB_HOST_STATE_ASSISTANCE = 3u,
    RGB_HOST_STATE_APPLICATION_FAULT = 4u,
    RGB_HOST_STATE_SHUTDOWN = 5u,
    RGB_HOST_STATE_FINAL_SHUTDOWN = 6u,
    RGB_HOST_STATE_COUNT
} RGBHostStatusEnum;

typedef struct {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
} RGBStatusColor;

typedef struct {
    uint32_t last_host_status_ms;
    uint32_t state_started_ms;
    uint32_t final_started_ms;
    uint16_t final_grace_ms;
    uint32_t diagnostic_started_ms;
    uint8_t host_seen;
    uint8_t state;
    uint8_t final_latched;
    uint8_t diagnostic_active;
    uint8_t diagnostic_used_for_state;
    RGBStatusColor diagnostic_color;
} RGBStatusLogic;

void rgb_status_logic_init(RGBStatusLogic *logic, uint32_t now_ms);
/* Accepts function-0x01 payload only; returns 1 only for valid commands. */
uint8_t rgb_status_logic_accept(RGBStatusLogic *logic, const uint8_t *payload,
                                uint8_t length, uint32_t now_ms);
uint8_t rgb_status_logic_accept_protected(RGBStatusLogic *logic,
                                          const uint8_t *payload,
                                          uint8_t length,
                                          uint32_t now_ms,
                                          uint8_t battery_protection);
/* Shared Q15 pulse envelope: 500 ms rise, 500 ms fall, 1000 ms dark. */
uint32_t indicator_heartbeat_envelope_q15(uint32_t elapsed_ms);
RGBStatusColor rgb_status_logic_render(RGBStatusLogic *logic, uint32_t now_ms);
RGBStatusColor rgb_status_logic_render_rgb2(const RGBStatusLogic *logic,
                                            uint32_t now_ms,
                                            uint8_t ready,
                                            uint8_t undervoltage_pending,
                                            uint8_t diagnostic_voltage,
                                            uint8_t internal_fault);
void rgb_status_logic_render_rgb_pixels(RGBStatusLogic *logic,
                                        uint32_t now_ms,
                                        uint8_t ready,
                                        uint8_t undervoltage_pending,
                                        uint8_t diagnostic_voltage,
                                        uint8_t internal_fault,
                                        uint8_t battery_protection,
                                        RGBStatusColor *rgb1,
                                        RGBStatusColor *rgb2);
void rgb_status_logic_render_discrete(const RGBStatusLogic *logic,
                                      uint32_t now_ms,
                                      uint8_t battery_protection,
                                      uint32_t protection_started_ms,
                                      uint8_t *led2_slots,
                                      uint8_t *led3_slots);
uint8_t rgb_status_logic_final_display_complete(const RGBStatusLogic *logic,
                                                uint32_t now_ms);

#endif
