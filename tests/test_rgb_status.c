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
    assert(c.green <= RGB_STATUS_BRIGHTNESS);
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
    assert(c.red == 0u && c.green == 8u && c.blue == 0u);
    c = rgb_status_logic_render(&logic, 3500u);
    assert(c.red == 8u && c.green == 0u && c.blue == 0u);
    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 3600u);
    assert(c.green == 8u);
}

static void test_all_semantic_states_and_host_recovery(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    RGBStatusColor c = command(&logic, RGB_HOST_STATE_READY_IDLE, 1u);
    assert(c.green == 8u);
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

static void test_final_latch_and_explicit_startup_recovery(void)
{
    RGBStatusLogic logic;
    rgb_status_logic_init(&logic, 0u);
    uint8_t final[] = { 2u, 2u, RGB_HOST_STATE_FINAL_SHUTDOWN, 100u, 0u };
    assert(rgb_status_logic_accept(&logic, final, sizeof(final), 100u));
    RGBStatusColor c = rgb_status_logic_render(&logic, 150u);
    assert(c.blue == 8u); /* configurable grace interval */
    c = rgb_status_logic_render(&logic, 2100u);
    assert(c.red == 0u); /* one-second off interval near cycle end */
    c = rgb_status_logic_render(&logic, 2200u);
    assert(c.red == 0u); /* breathing starts at zero after grace */
    c = rgb_status_logic_render(&logic, 2700u);
    assert(c.red == RGB_STATUS_BRIGHTNESS); /* 500 ms fade-in peak */
    c = rgb_status_logic_render(&logic, 3200u);
    assert(c.red == 0u); /* 500 ms fade-out complete */
    c = rgb_status_logic_render(&logic, 3700u);
    assert(c.red == 0u); /* one-second fully-off interval */
    c = rgb_status_logic_render(&logic, 100800u);
    assert(c.red <= RGB_STATUS_BRIGHTNESS); /* LOC cannot clear final */

    c = command(&logic, RGB_HOST_STATE_READY_IDLE, 100801u);
    assert(c.red > 0u && c.blue == 0u); /* non-startup cannot clear final */
    c = command(&logic, RGB_HOST_STATE_INITIALIZING, 100802u);
    assert(c.blue == 8u && c.red == 0u); /* explicit lifecycle declaration */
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
    assert(c.green == 8u && c.red == 0u); /* expires to latest semantic state */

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
    assert(c.green == RGB_STATUS_BRIGHTNESS && c.blue == 0u);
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
    uint8_t prior = 0u;
    for(uint32_t now = 0u; now <= 500u; now += 50u) {
        RGBStatusColor c = rgb_status_logic_render(&final_logic, now);
        assert_brightness_limit(c);
        assert(c.red >= prior); /* fade in */
        prior = c.red;
    }
    assert(prior == RGB_STATUS_BRIGHTNESS);
    assert(rgb_status_logic_render(&final_logic, 250u).red >= 3u);
    for(uint32_t now = 550u; now <= 1000u; now += 50u) {
        RGBStatusColor c = rgb_status_logic_render(&final_logic, now);
        assert_brightness_limit(c);
        assert(c.red <= prior); /* fade out */
        prior = c.red;
    }
    assert(prior == 0u);
    for(uint32_t now = 1000u; now < 2000u; now += 50u) {
        RGBStatusColor c = rgb_status_logic_render(&final_logic, now);
        assert(c.red == 0u && c.green == 0u && c.blue == 0u);
    }
    assert(rgb_status_logic_render(&final_logic, 2000u).red == 0u);
    assert(rgb_status_logic_render(&final_logic, 2500u).red == RGB_STATUS_BRIGHTNESS);
}

int main(void)
{
    test_startup_and_presence();
    test_all_semantic_states_and_host_recovery();
    test_final_latch_and_explicit_startup_recovery();
    test_diagnostic_override_and_validation();
    test_diagnostic_traffic_does_not_establish_host_presence();
    test_host_watchdog_is_independent();
    test_animation_timing_and_brightness_limits();
    puts("RGB status logic tests passed");
    return 0;
}
