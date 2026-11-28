#include "battery_shutdown.h"

#include <assert.h>

int main(void)
{
    BatteryShutdownStateTypeDef state;
    battery_shutdown_init(&state);
    assert(!battery_shutdown_commands_allowed(&state));
    assert(!battery_shutdown_update(&state, 10900u, 10500u, 0u));
    assert(!battery_shutdown_commands_allowed(&state));
    assert(!battery_shutdown_update(&state, 10900u, 10500u, 1u));
    assert(battery_shutdown_commands_allowed(&state));
    assert(battery_shutdown_update(&state, 10500u, 10500u, 1u));
    assert(!battery_shutdown_commands_allowed(&state));
    assert(!battery_shutdown_update(&state, 12000u, 10500u, 1u));
    assert(!battery_shutdown_commands_allowed(&state));
    return 0;
}
