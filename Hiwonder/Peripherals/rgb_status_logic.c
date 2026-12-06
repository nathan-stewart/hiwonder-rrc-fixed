#include "rgb_status_logic.h"

#include <stddef.h>

#define RGB_DEVICE_RGB1 0x02u
#define RGB_OP_RAW_COLOR 0x01u
#define RGB_OP_SEMANTIC_STATUS 0x02u

static uint8_t elapsed(uint32_t now, uint32_t then, uint32_t duration)
{
    return (uint32_t)(now - then) >= duration;
}

static uint8_t host_present(const RGBStatusLogic *logic, uint32_t now_ms)
{
    return logic->host_seen &&
        !elapsed(now_ms, logic->last_host_status_ms,
                 RGB_HOST_PRESENCE_TIMEOUT_MS);
}

void rgb_status_logic_init(RGBStatusLogic *logic, uint32_t now_ms)
{
    if(logic == NULL) return;
    logic->last_host_status_ms = now_ms;
    logic->state_started_ms = now_ms;
    logic->final_started_ms = now_ms;
    logic->final_grace_ms = RGB_FINAL_SHUTDOWN_GRACE_MS;
    logic->diagnostic_started_ms = now_ms;
    logic->host_seen = 0u;
    logic->state = RGB_HOST_STATE_INITIALIZING;
    logic->final_latched = 0u;
    logic->diagnostic_active = 0u;
    logic->diagnostic_used_for_state = 0u;
    logic->diagnostic_color.red = 0u;
    logic->diagnostic_color.green = 0u;
    logic->diagnostic_color.blue = 0u;
}

uint8_t rgb_status_logic_accept(RGBStatusLogic *logic, const uint8_t *payload,
                                uint8_t length, uint32_t now_ms)
{
    if(logic == NULL || payload == NULL || length < 2u ||
       payload[0] != RGB_DEVICE_RGB1) return 0u;

    if(payload[1] == RGB_OP_RAW_COLOR) {
        if(length != 5u || logic->final_latched) return 0u;
        if(logic->diagnostic_used_for_state &&
           elapsed(now_ms, logic->diagnostic_started_ms,
                   RGB_DIAGNOSTIC_OVERRIDE_MS)) return 0u;
        logic->diagnostic_color.red = (uint8_t)(
            ((uint16_t)payload[2] * RGB_STATUS_BRIGHTNESS + 127u) / 255u);
        logic->diagnostic_color.green = (uint8_t)(
            ((uint16_t)payload[3] * RGB_STATUS_BRIGHTNESS + 127u) / 255u);
        logic->diagnostic_color.blue = (uint8_t)(
            ((uint16_t)payload[4] * RGB_STATUS_BRIGHTNESS + 127u) / 255u);
        if(!logic->diagnostic_used_for_state) {
            logic->diagnostic_started_ms = now_ms;
            logic->diagnostic_used_for_state = 1u;
        }
        logic->diagnostic_active = 1u;
        return 1u;
    }

    if(payload[1] != RGB_OP_SEMANTIC_STATUS ||
       (length != 3u && length != 5u) || payload[2] >= RGB_HOST_STATE_COUNT) {
        return 0u;
    }

    uint16_t grace_ms = RGB_FINAL_SHUTDOWN_GRACE_MS;
    if(length == 5u) {
        grace_ms = (uint16_t)payload[3] | ((uint16_t)payload[4] << 8);
        if(payload[2] != RGB_HOST_STATE_FINAL_SHUTDOWN ||
           grace_ms > RGB_FINAL_SHUTDOWN_GRACE_MAX_MS) return 0u;
    }

    /* Terminal indication is reset-only; no host status can clear it. */
    if(logic->final_latched) {
        return payload[2] == RGB_HOST_STATE_FINAL_SHUTDOWN ? 1u : 0u;
    }

    /* The first declaration after LOC reestablishes ownership over diagnostics. */
    if(!host_present(logic, now_ms)) {
        logic->diagnostic_active = 0u;
        logic->diagnostic_used_for_state = 0u;
    }

    if(payload[2] == RGB_HOST_STATE_FINAL_SHUTDOWN) {
        logic->final_latched = 1u;
        logic->final_started_ms = now_ms;
        logic->final_grace_ms = grace_ms;
        logic->diagnostic_active = 0u;
    }

    if(logic->state != payload[2]) {
        logic->state_started_ms = now_ms;
        /* A new application condition takes ownership immediately. */
        logic->diagnostic_active = 0u;
        logic->diagnostic_used_for_state = 0u;
    }
    logic->state = payload[2];
    logic->last_host_status_ms = now_ms;
    logic->host_seen = 1u;
    return 1u;
}

uint8_t rgb_status_logic_accept_protected(RGBStatusLogic *logic,
                                          const uint8_t *payload,
                                          uint8_t length,
                                          uint32_t now_ms,
                                          uint8_t battery_protection)
{
    if(battery_protection) return 0u;
    return rgb_status_logic_accept(logic, payload, length, now_ms);
}

static RGBStatusColor color(uint8_t red, uint8_t green, uint8_t blue)
{
    RGBStatusColor result = { red, green, blue };
    return result;
}

static uint8_t flash(uint32_t now_ms, uint32_t started_ms, uint16_t period_ms,
                     uint16_t on_ms)
{
    return ((uint32_t)(now_ms - started_ms) % period_ms) < on_ms;
}

static uint32_t smoothstep_q15(uint32_t t)
{
    uint64_t t2 = ((uint64_t)t * t) >> 15;
    return (uint32_t)((t2 * (98304u - 2u * t)) >> 15);
}

uint32_t indicator_heartbeat_envelope_q15(uint32_t elapsed_ms)
{
    uint32_t phase = elapsed_ms % INDICATOR_HEARTBEAT_PERIOD_MS;
    if(phase >= INDICATOR_HEARTBEAT_RISE_MS +
               INDICATOR_HEARTBEAT_FALL_MS) return 0u;

    uint32_t t;
    if(phase < INDICATOR_HEARTBEAT_RISE_MS) {
        t = (phase * 32768u) / INDICATOR_HEARTBEAT_RISE_MS;
        return smoothstep_q15(t);
    }
    phase -= INDICATOR_HEARTBEAT_RISE_MS;
    t = (phase * 32768u) / INDICATOR_HEARTBEAT_FALL_MS;
    return 32768u - smoothstep_q15(t);
}

uint8_t rgb_status_logic_final_display_complete(const RGBStatusLogic *logic,
                                                uint32_t now_ms)
{
    return logic != 0 && logic->final_latched &&
        (uint32_t)(now_ms - logic->final_started_ms) >= logic->final_grace_ms;
}

RGBStatusColor rgb_status_logic_render(RGBStatusLogic *logic, uint32_t now_ms)
{
    if(logic == NULL) return color(0u, 0u, 0u);

    if(logic->final_latched) {
        if(!rgb_status_logic_final_display_complete(logic, now_ms)) {
            return color(0u, 0u, RGB_STATUS_BRIGHTNESS);
        }
        return color(0u, 0u, 0u);
    }

    if(!host_present(logic, now_ms)) return color(RGB_STATUS_BRIGHTNESS, 0u, 0u);

    if(logic->diagnostic_active) {
        if(!elapsed(now_ms, logic->diagnostic_started_ms,
                    RGB_DIAGNOSTIC_OVERRIDE_MS)) return logic->diagnostic_color;
        logic->diagnostic_active = 0u;
    }

    switch(logic->state) {
        case RGB_HOST_STATE_INITIALIZING:
            return flash(now_ms, logic->state_started_ms, 1000u, 500u) ?
                color(0u, 0u, RGB_STATUS_BRIGHTNESS) : color(0u, 0u, 0u);
        case RGB_HOST_STATE_READY_IDLE:
        {
            uint32_t envelope = indicator_heartbeat_envelope_q15(
                (uint32_t)(now_ms - logic->state_started_ms));
            uint8_t green = (uint8_t)(
                (RGB_HEARTBEAT_PEAK_BRIGHTNESS * envelope + 16384u) >> 15);
            return color(0u, green, 0u);
        }
        case RGB_HOST_STATE_AUTONOMOUS:
            return color(0u, 0u, RGB_STATUS_BRIGHTNESS);
        case RGB_HOST_STATE_ASSISTANCE:
            return flash(now_ms, logic->state_started_ms, 1000u, 500u) ?
                color(RGB_STATUS_BRIGHTNESS, 3u, 0u) : color(0u, 0u, 0u);
        case RGB_HOST_STATE_APPLICATION_FAULT:
            return flash(now_ms, logic->state_started_ms, 250u, 125u) ?
                color(RGB_STATUS_BRIGHTNESS, 0u, 0u) : color(0u, 0u, 0u);
        case RGB_HOST_STATE_SHUTDOWN:
            return flash(now_ms, logic->state_started_ms, 333u, 166u) ?
                color(0u, 0u, RGB_STATUS_BRIGHTNESS) : color(0u, 0u, 0u);
        default:
            return color(RGB_STATUS_BRIGHTNESS, 0u, 0u);
    }
}

RGBStatusColor rgb_status_logic_render_rgb2(const RGBStatusLogic *logic,
                                            uint32_t now_ms,
                                            uint8_t ready,
                                            uint8_t undervoltage_pending,
                                            uint8_t diagnostic_voltage,
                                            uint8_t internal_fault)
{
    if(rgb_status_logic_final_display_complete(logic, now_ms)) {
        return color(0u, 0u, 0u);
    }
    if(internal_fault) {
        return flash(now_ms, 0u, 500u, 250u) ?
            color(RGB_STATUS_BRIGHTNESS, 0u, 0u) : color(0u, 0u, 0u);
    }
    if(diagnostic_voltage) {
        return (now_ms % 1000u) < 100u ?
            color(0u, 0u, RGB_STATUS_BRIGHTNESS) : color(0u, 0u, 0u);
    }
    if(undervoltage_pending) return color(RGB_STATUS_BRIGHTNESS, 3u, 0u);
    if(!ready) return color(0u, 0u, RGB_STATUS_BRIGHTNESS);
    uint32_t started = logic != 0 ? logic->state_started_ms : 0u;
    uint32_t envelope = indicator_heartbeat_envelope_q15(
        (uint32_t)(now_ms - started));
    uint8_t green = (uint8_t)(
        (RGB_HEARTBEAT_PEAK_BRIGHTNESS * envelope + 16384u) >> 15);
    return color(0u, green, 0u);
}

void rgb_status_logic_render_rgb_pixels(RGBStatusLogic *logic,
                                        uint32_t now_ms,
                                        uint8_t ready,
                                        uint8_t undervoltage_pending,
                                        uint8_t diagnostic_voltage,
                                        uint8_t internal_fault,
                                        uint8_t battery_protection,
                                        RGBStatusColor *rgb1,
                                        RGBStatusColor *rgb2)
{
    if(rgb1 == 0 || rgb2 == 0) return;
    if(battery_protection) {
        *rgb1 = color(0u, 0u, 0u);
        *rgb2 = color(0u, 0u, 0u);
        return;
    }
    *rgb1 = rgb_status_logic_render(logic, now_ms);
    *rgb2 = rgb_status_logic_render_rgb2(logic, now_ms, ready,
        undervoltage_pending, diagnostic_voltage, internal_fault);
}

void rgb_status_logic_render_discrete(const RGBStatusLogic *logic,
                                      uint32_t now_ms,
                                      uint8_t battery_protection,
                                      uint32_t protection_started_ms,
                                      uint8_t *led2_slots,
                                      uint8_t *led3_slots)
{
    if(led2_slots == 0 || led3_slots == 0) return;
    *led2_slots = 0u;
    *led3_slots = 0u;

    /* The battery FSM owns this terminal state and always has priority. */
    if(battery_protection) {
        uint32_t phase = (uint32_t)(now_ms - protection_started_ms) % 240u;
        if(phase < 120u) *led2_slots = RGB_DISCRETE_PWM_SLOTS;
        else *led3_slots = RGB_DISCRETE_PWM_SLOTS;
        return;
    }

    if(!rgb_status_logic_final_display_complete(logic, now_ms)) return;

    uint32_t envelope = indicator_heartbeat_envelope_q15(
        (uint32_t)(now_ms - logic->final_started_ms - logic->final_grace_ms));
    /* Peak 40% duty keeps the discrete blue shutdown cue low power. */
    uint8_t slots = (uint8_t)((RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS *
        envelope + 16384u) >> 15);
    if(slots > RGB_DISCRETE_PWM_SLOTS) slots = RGB_DISCRETE_PWM_SLOTS;
    *led2_slots = slots;
    *led3_slots = slots;
}
