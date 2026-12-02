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
    logic->final_display_after_ms = now_ms;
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

    /* Only a lifecycle declaration may release a prior final indication. */
    if(logic->final_latched && payload[2] != RGB_HOST_STATE_INITIALIZING) {
        logic->last_host_status_ms = now_ms;
        logic->host_seen = 1u;
        return 1u;
    }

    if(payload[2] == RGB_HOST_STATE_INITIALIZING) {
        logic->final_latched = 0u;
        logic->diagnostic_active = 0u;
        logic->diagnostic_used_for_state = 0u;
    }

    /* The first declaration after LOC reestablishes ownership over diagnostics. */
    if(!host_present(logic, now_ms)) {
        logic->diagnostic_active = 0u;
        logic->diagnostic_used_for_state = 0u;
    }

    if(payload[2] == RGB_HOST_STATE_FINAL_SHUTDOWN) {
        logic->final_latched = 1u;
        logic->final_display_after_ms = now_ms + grace_ms;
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

static uint8_t breathing_level(uint32_t now_ms)
{
    uint32_t phase = now_ms % 2000u;
    uint32_t envelope_q15;

    if(phase < 500u) {
        uint32_t t = (phase * 32768u) / 500u;
        envelope_q15 = smoothstep_q15(t);
    } else if(phase < 1000u) {
        uint32_t t = ((phase - 500u) * 32768u) / 500u;
        envelope_q15 = 32768u - smoothstep_q15(t);
    } else {
        return 0u;
    }

    return (uint8_t)((envelope_q15 * RGB_STATUS_BRIGHTNESS + 16384u) >> 15);
}

RGBStatusColor rgb_status_logic_render(RGBStatusLogic *logic, uint32_t now_ms)
{
    if(logic == NULL) return color(0u, 0u, 0u);

    if(logic->final_latched) {
        if((int32_t)(now_ms - logic->final_display_after_ms) < 0) {
            return color(0u, 0u, RGB_STATUS_BRIGHTNESS);
        }
        uint8_t level = breathing_level(now_ms - logic->final_display_after_ms);
        return color(level, 0u, 0u);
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
            return color(0u, RGB_STATUS_BRIGHTNESS, 0u);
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
