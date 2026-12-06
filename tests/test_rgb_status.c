#include "rgb_status_logic.h"
#include "motor_watchdog.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static RGBStatusColor command(RGBStatusLogic *logic, uint8_t state,
                              uint32_t now)
{
    const uint8_t payload[] = { 0x02u, 0x02u, state };
    assert(rgb_status_logic_accept(logic, payload, sizeof(payload), now));
    return rgb_status_logic_render(logic, now);
}

static void assert_brightness_limit(RGBStatusColor c)
{
    assert(c.red <= RGB_STATUS_BRIGHTNESS);
    assert(c.green <= RGB_HEARTBEAT_PEAK_BRIGHTNESS);
    assert(c.blue <= RGB_STATUS_BRIGHTNESS);
}

static void test_startup_and_presence(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    RGBStatusColor c = rgb_status_logic_render(&logic, 0u);
    assert(c.red == 8u && c.green == 0u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_INITIALIZING, 10u);
    assert(c.red == 0u && c.green == 0u && c.blue == 8u);
    c = rgb_status_logic_render(&logic, 510u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    c = rgb_status_logic_render(&logic, 2010u);
    assert(c.red == 8u && c.green == 0u && c.blue == 0u);
    /* Host status is refreshed while stationary; no motor packet is needed. */
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 1500u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    c = rgb_status_logic_render(&logic, 3500u);
    assert(c.red == 8u && c.green == 0u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 3600u);
    assert(c.red == 0u && c.green <= RGB_HEARTBEAT_PEAK_BRIGHTNESS);
}

static void test_all_semantic_states_and_host_recovery(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    RGBStatusColor c = command(&logic, RGB_HOST_STATE_READY_IDLE, 1u);
    assert(c.green == 0u);
    c = command(&logic, RGB_HOST_STATE_AUTONOMOUS, 2u);
    assert(c.blue == 8u && c.red == 0u && c.green == 0u);
    c = command(&logic, RGB_HOST_STATE_ASSISTANCE, 3u);
    assert(c.red == 8u && c.green == 3u);
    c = rgb_status_logic_render(&logic, 503u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_APPLICATION_FAULT, 600u);
    assert(c.red == 8u);
    c = rgb_status_logic_render(&logic, 725u);
    assert(c.red == 0u);
    c = command(&logic, RGB_HOST_STATE_SHUTDOWN, 800u);
    assert(c.blue == 8u);
    c = rgb_status_logic_render(&logic, 966u);
    assert(c.blue == 0u);

    /* Both a stationary and moving host lose presence on the same timeout. */
    c = rgb_status_logic_render(&logic, 2800u);
    assert(c.red == 8u && c.green == 0u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_AUTONOMOUS, 2801u);
    assert(c.blue == 8u);
}

static void test_host_heartbeat_expires_with_status_lease(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    (void)command(&logic, RGB_HOST_STATE_READY_IDLE, 100u);
    RGBStatusColor c = rgb_status_logic_render(&logic, 600u);
    assert(c.green == RGB_HEARTBEAT_PEAK_BRIGHTNESS && c.red == 0u);
    c = rgb_status_logic_render(&logic, 2099u);
    assert(c.green == 0u && c.red == 0u); /* valid lease, dark phase */
    c = rgb_status_logic_render(&logic, 2100u);
    assert(c.red == RGB_STATUS_BRIGHTNESS && c.green == 0u);
}

static void test_final_latch_is_reset_only(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    uint8_t final[] = { 2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN, 100u, 0u };
    assert(rgb_status_logic_accept(&logic, final, sizeof(final), 100u));
    RGBStatusColor c = rgb_status_logic_render(&logic, 150u);
    assert(c.blue == 8u); /* configurable grace interval */
    c = rgb_status_logic_render(&logic, 2100u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    c = rgb_status_logic_render(&logic, 2200u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    c = rgb_status_logic_render(&logic, 100800u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);

    const uint8_t raw[] = { 2u, 1u, 255u, 255u, 255u };
    const uint8_t idle[] = { 2u, 2u, RGB_HOST_STATE_READY_IDLE };
    const uint8_t initializing[] = { 2u, 2u, RGB_HOST_STATE_INITIALIZING };
    assert(!rgb_status_logic_accept(&logic, raw, sizeof(raw), 100801u));
    assert(!rgb_status_logic_accept(&logic, idle, sizeof(idle), 100801u));
    assert(!rgb_status_logic_accept(&logic, initializing, sizeof(initializing), 100802u));
    c = rgb_status_logic_render(&logic, 100900u);
    assert(c.red == 0u && c.green == 0u && c.blue == 0u);

    RGBStatusLogic wrap_logic;
    const uint32_t start = UINT32_MAX - 50u;
    rgb_status_logic_init(&wrap_logic, start);
    const uint8_t wrapped_final[] = {
        2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN, 100u, 0u
    };
    assert(rgb_status_logic_accept(&wrap_logic, wrapped_final,
        sizeof(wrapped_final), start));
    assert(!rgb_status_logic_final_display_complete(&wrap_logic, start + 99u));
    assert(rgb_status_logic_final_display_complete(&wrap_logic, start + 100u));
}

static void test_green_heartbeat_envelope(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    (void)command(&logic, RGB_HOST_STATE_READY_IDLE, 0u);
    const uint32_t phases[] = {0u, 250u, 500u, 750u, 999u,
                               1000u, 1001u, 1500u, 1999u, 2000u};
    uint8_t previous = 0u;
    for(size_t i = 0u; i < sizeof(phases) / sizeof(phases[0]); ++i) {
        RGBStatusColor rgb1 = rgb_status_logic_render(&logic, phases[i]);
        RGBStatusColor rgb2 = rgb_status_logic_render_rgb2(&logic, phases[i],
            1u, 0u, 0u, 0u);
        assert(rgb1.green == rgb2.green);
        assert(rgb1.green <= RGB_HEARTBEAT_PEAK_BRIGHTNESS);
        if(phases[i] <= INDICATOR_HEARTBEAT_RISE_MS) {
            assert(rgb1.green >= previous);
        } else if(phases[i] < INDICATOR_HEARTBEAT_RISE_MS +
                              INDICATOR_HEARTBEAT_FALL_MS) {
            assert(rgb1.green <= previous);
        } else {
            assert(rgb1.green == 0u);
        }
        if(phases[i] == INDICATOR_HEARTBEAT_RISE_MS)
            assert(rgb1.green == 10u);
        previous = rgb1.green;
    }
    assert(RGB_HEARTBEAT_PEAK_BRIGHTNESS == 10u);
    assert(indicator_heartbeat_envelope_q15(1000u) == 0u);
    for(uint32_t t = 1000u; t < INDICATOR_HEARTBEAT_PERIOD_MS; ++t)
        assert(indicator_heartbeat_envelope_q15(t) == 0u);

    const uint32_t start = UINT32_MAX - 250u;
    RGBStatusLogic wrap_logic;
    rgb_status_logic_init(&wrap_logic, start);
    const uint8_t idle[] = {2u, 2u, RGB_HOST_STATE_READY_IDLE};
    assert(rgb_status_logic_accept(&wrap_logic, idle, sizeof(idle), start));
    assert(rgb_status_logic_render(&wrap_logic, start + 500u).green == 10u);
    assert(rgb_status_logic_render(&wrap_logic, start + 1000u).green == 0u);
}

static void test_terminal_rgb_and_discrete_patterns(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    const uint8_t idle[] = {2u, 2u, RGB_HOST_STATE_READY_IDLE};
    const uint8_t final[] = {2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN, 200u, 0u};
    assert(rgb_status_logic_accept(&logic, idle, sizeof(idle), 50u));
    uint8_t led2 = 99u, led3 = 99u;
    rgb_status_logic_render_discrete(&logic, 100u, 0u, 0u, &led2, &led3);
    assert(led2 == 0u && led3 == 0u); /* normal operation stays dark */
    assert(rgb_status_logic_accept(&logic, final, sizeof(final), 100u));
    rgb_status_logic_render_discrete(&logic, 299u, 0u, 0u, &led2, &led3);
    assert(led2 == 0u && led3 == 0u); /* no cue before final host grace */
    rgb_status_logic_render_discrete(&logic, 300u, 0u, 0u, &led2, &led3);
    assert(led2 == 0u && led3 == 0u);
    rgb_status_logic_render_discrete(&logic, 550u, 0u, 0u, &led2, &led3);
    assert(led2 == led3 && led2 > 0u &&
           led2 < RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS);
    assert(led2 == (uint8_t)((RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS *
        indicator_heartbeat_envelope_q15(250u) + 16384u) >> 15));
    rgb_status_logic_render_discrete(&logic, 800u, 0u, 0u, &led2, &led3);
    assert(led2 == led3 && led2 == RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS);
    rgb_status_logic_render_discrete(&logic, 1050u, 0u, 0u, &led2, &led3);
    assert(led2 == led3 && led2 > 0u &&
           led2 < RGB_DISCRETE_HEARTBEAT_PEAK_SLOTS);
    for(uint32_t t = 1300u; t < 2300u; ++t) {
        rgb_status_logic_render_discrete(&logic, t, 0u, 0u, &led2, &led3);
        assert(led2 == 0u && led3 == 0u); /* exact 1000 ms dark pause */
    }
    rgb_status_logic_render_discrete(&logic, 2300u, 0u, 0u, &led2, &led3);
    assert(led2 == 0u && led3 == 0u); /* next cycle begins dark */

    RGBStatusColor rgb1, rgb2;
    rgb_status_logic_render_rgb_pixels(&logic, 1300u, 1u, 0u, 0u, 0u,
        0u, &rgb1, &rgb2);
    assert(rgb1.red == 0u && rgb1.green == 0u && rgb1.blue == 0u);
    assert(rgb2.red == 0u && rgb2.green == 0u && rgb2.blue == 0u);
    rgb_status_logic_render_rgb_pixels(&logic, 1300u, 1u, 0u, 0u, 0u,
        1u, &rgb1, &rgb2);
    assert(rgb1.red == 0u && rgb1.green == 0u && rgb1.blue == 0u);
    assert(rgb2.red == 0u && rgb2.green == 0u && rgb2.blue == 0u);

    /* Battery protection overrides final-host state and alternates exactly. */
    rgb_status_logic_render_discrete(&logic, 1000u, 1u, 1000u, &led2, &led3);
    assert(led2 == RGB_DISCRETE_PWM_SLOTS && led3 == 0u);
    rgb_status_logic_render_discrete(&logic, 1120u, 1u, 1000u, &led2, &led3);
    assert(led2 == 0u && led3 == RGB_DISCRETE_PWM_SLOTS);
}

static void test_lvsd_pattern_and_wraparound(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    uint8_t led2, led3;
    const uint32_t start = UINT32_MAX - 50u;
    rgb_status_logic_render_discrete(&logic, start, 1u, start, &led2, &led3);
    assert(led2 == RGB_DISCRETE_PWM_SLOTS && led3 == 0u);
    rgb_status_logic_render_discrete(&logic, start + 119u, 1u, start, &led2, &led3);
    assert(led2 == RGB_DISCRETE_PWM_SLOTS && led3 == 0u);
    rgb_status_logic_render_discrete(&logic, start + 120u, 1u, start, &led2, &led3);
    assert(led2 == 0u && led3 == RGB_DISCRETE_PWM_SLOTS);
    rgb_status_logic_render_discrete(&logic, start + 240u, 1u, start, &led2, &led3);
    assert(led2 == RGB_DISCRETE_PWM_SLOTS && led3 == 0u);

    const uint8_t idle[] = {2u, 2u, RGB_HOST_STATE_READY_IDLE};
    assert(!rgb_status_logic_accept_protected(&logic, idle, sizeof(idle),
        start + 250u, 1u));
}

static void test_diagnostic_override_and_validation(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    (void)command(&logic, RGB_HOST_STATE_READY_IDLE, 1u);
    const uint8_t raw[] = { 2u, 1u, 255u, 128u, 0u };
    assert(rgb_status_logic_accept(&logic, raw, sizeof(raw), 10u));
    RGBStatusColor c = rgb_status_logic_render(&logic, 11u);
    assert(c.red == 8u && c.green == 4u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 1000u);
    assert(c.red == 8u && c.green == 4u); /* same declaration preserves diag */
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 2500u);
    assert(c.red == 8u && c.green == 4u);
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 4000u);
    assert(c.red == 8u && c.green == 4u);
    c = rgb_status_logic_render(&logic, 5010u);
    assert(c.green <= RGB_HEARTBEAT_PEAK_BRIGHTNESS && c.red == 0u);

    const uint8_t changed[] = { 2u, 1u, 0u, 0u, 255u };
    assert(!rgb_status_logic_accept(&logic, changed, sizeof(changed), 5100u));
    c = command(&logic, RGB_HOST_STATE_APPLICATION_FAULT, 5200u);
    assert(c.red == 8u); /* real state transition cancels the override */
    assert(rgb_status_logic_accept(&logic, changed, sizeof(changed), 5201u));
    c = rgb_status_logic_render(&logic, 5201u);
    assert(c.blue == 8u);

    const uint8_t bad_device[] = { 3u, 2u, RGB_HOST_STATE_READY_IDLE };
    const uint8_t bad_state[] = { 2u, 2u, 7u };
    const uint8_t bad_len[] = { 2u, 2u, RGB_HOST_STATE_READY_IDLE, 0u };
    const uint8_t excessive_grace[] = { 2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN,
                                         0x11u, 0x2Bu };
    const uint8_t query[] = { 2u, 3u };
    assert(!rgb_status_logic_accept(&logic, bad_device, sizeof(bad_device), 1u));
    assert(!rgb_status_logic_accept(&logic, bad_state, sizeof(bad_state), 1u));
    assert(!rgb_status_logic_accept(&logic, bad_len, sizeof(bad_len), 1u));
    assert(!rgb_status_logic_accept(&logic, excessive_grace,
                                    sizeof(excessive_grace), 1u));
    assert(!rgb_status_logic_accept(&logic, query, sizeof(query), 1u));
    assert(!rgb_status_logic_accept(&logic, raw, 4u, 1u));
}

static void test_diagnostic_traffic_does_not_establish_host_presence(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    const uint8_t raw[] = { 2u, 1u, 0u, 0u, 255u };
    assert(rgb_status_logic_accept(&logic, raw, sizeof(raw), 10u));
    RGBStatusColor c = rgb_status_logic_render(&logic, 10u);
    assert(c.red == RGB_STATUS_BRIGHTNESS && c.blue == 0u);

    const uint8_t idle[] = { 2u, 2u, RGB_HOST_STATE_READY_IDLE };
    assert(rgb_status_logic_accept(&logic, idle, sizeof(idle), 20u));
    c = rgb_status_logic_render(&logic, 20u);
    assert(c.green == 0u && c.blue == 0u);
}

static void test_host_watchdog_is_independent(void)
{
    RGBStatusLogic logic;
    MotorWatchdogTypeDef motor;
    motor_watchdog_init(&motor, 0u);
    motor_watchdog_refresh(&motor, 0u); /* simulate active motion */
    rgb_status_logic_init(&logic, 0u);
    const uint8_t idle[] = { 2u, 2u, RGB_HOST_STATE_READY_IDLE };
    assert(rgb_status_logic_accept(&logic, idle, sizeof(idle), 100u));
    assert(!motor_watchdog_expire(&motor, 499u));
    assert(motor_watchdog_expire(&motor, MOTOR_WATCHDOG_TIMEOUT_MS));

    motor_watchdog_refresh(&motor, 1000u);
    assert(rgb_status_logic_accept(&logic, idle, sizeof(idle), 1400u));
    assert(motor_watchdog_expire(&motor, 1500u));
}

static void test_animation_timing_and_brightness_limits(void)
{
    for(uint8_t state = RGB_HOST_STATE_INITIALIZING;
        state <= RGB_HOST_STATE_SHUTDOWN; ++state) {
        RGBStatusLogic logic;
        rgb_status_logic_init(&logic, 0u);
        (void)command(&logic, state, 0u);
        for(uint32_t now = 0u; now < 2000u; now += 50u) {
            assert_brightness_limit(rgb_status_logic_render(&logic, now));
        }
    }

    RGBStatusLogic final_logic;
    rgb_status_logic_init(&final_logic, 0u);
    const uint8_t final[] = { 2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN, 0u, 0u };
    assert(rgb_status_logic_accept(&final_logic, final, sizeof(final), 0u));
    for(uint32_t now = 0u; now <= 2000u; now += 50u) {
        RGBStatusColor c = rgb_status_logic_render(&final_logic, now);
        assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    }
    assert(rgb_status_logic_render(&final_logic, UINT32_MAX).red == 0u);
}

int main(void)
{
    test_startup_and_presence();
    test_all_semantic_states_and_host_recovery();
    test_host_heartbeat_expires_with_status_lease();
    test_final_latch_is_reset_only();
    test_green_heartbeat_envelope();
    test_terminal_rgb_and_discrete_patterns();
    test_lvsd_pattern_and_wraparound();
    test_diagnostic_override_and_validation();
    test_diagnostic_traffic_does_not_establish_host_presence();
    test_host_watchdog_is_independent();
    test_animation_timing_and_brightness_limits();
    puts("RGB status logic tests passed");
    return 0;
}
