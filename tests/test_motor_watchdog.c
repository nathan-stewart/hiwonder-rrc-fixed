#include "motor_watchdog.h"

#include <assert.h>
#include <stdint.h>

int main(void)
{
    MotorWatchdogTypeDef watchdog;
    uint32_t start = UINT32_MAX - 200u;

    motor_watchdog_init(&watchdog, start);
    assert(!watchdog.armed);
    assert(!motor_watchdog_expire(&watchdog, start + 100u));

    /* Only the explicit valid-command refresh operation changes the timer;
     * simulated buzzer/status/unrelated packets do not call it. */
    motor_watchdog_refresh(&watchdog, start);
    assert(watchdog.armed && !watchdog.timed_out);
    for(uint32_t elapsed_ms = 100u; elapsed_ms < 500u; elapsed_ms += 100u) {
        assert(!motor_watchdog_expire(&watchdog, start + elapsed_ms));
    }
    assert(motor_watchdog_expire(&watchdog, start + 500u));
    assert(!watchdog.armed && watchdog.timed_out);
    assert(watchdog.timeout_count == 1u);
    assert(!motor_watchdog_expire(&watchdog, start + 900u));

    /* A fresh valid speed command recovers from expiry and rearms the timer. */
    motor_watchdog_refresh(&watchdog, start + 1000u);
    assert(watchdog.armed && !watchdog.timed_out);
    motor_watchdog_disarm(&watchdog);
    assert(!watchdog.armed && !watchdog.timed_out);
    assert(watchdog.timeout_count == 1u);
    motor_watchdog_refresh(&watchdog, start + 1000u);
    assert(!motor_watchdog_expire(&watchdog, start + 1499u));
    assert(motor_watchdog_expire(&watchdog, start + 1500u));
    assert(watchdog.timeout_count == 2u);

    return 0;
}
