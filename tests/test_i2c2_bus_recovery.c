#include <assert.h>
#include <string.h>
#include "i2c2_bus_recovery.h"

typedef struct {
    uint8_t scl_high;
    uint8_t sda_high;
    uint8_t release_sda_after;
    uint8_t scl_stuck_low;
    uint8_t restore_fails;
    uint8_t scl_release_count;
    uint8_t begin_count;
    uint8_t restore_count;
    uint32_t tick;
    I2c2RecoverySnapshot peripheral;
} RecoveryMock;

static void capture(void *context, I2c2RecoverySnapshot *snapshot)
{
    RecoveryMock *mock = context;
    *snapshot = mock->peripheral;
    snapshot->lines = (uint8_t)((mock->scl_high ? 1u : 0u) |
                               (mock->sda_high ? 2u : 0u));
}

static int begin(void *context)
{
    RecoveryMock *mock = context;
    ++mock->begin_count;
    return 0;
}

static void scl_low(void *context)
{
    RecoveryMock *mock = context;
    mock->scl_high = 0u;
}

static void scl_release(void *context)
{
    RecoveryMock *mock = context;
    ++mock->scl_release_count;
    if(!mock->scl_stuck_low) mock->scl_high = 1u;
    if(mock->release_sda_after != 0u &&
       mock->scl_release_count >= mock->release_sda_after)
        mock->sda_high = 1u;
}

static void sda_low(void *context)
{
    RecoveryMock *mock = context;
    mock->sda_high = 0u;
}

static void sda_release(void *context)
{
    (void)context;
}

static uint8_t read_scl(void *context)
{
    return ((RecoveryMock *)context)->scl_high;
}

static uint8_t read_sda(void *context)
{
    return ((RecoveryMock *)context)->sda_high;
}

static void delay_ms(void *context, uint32_t delay)
{
    ((RecoveryMock *)context)->tick += delay;
}

static int restore(void *context)
{
    RecoveryMock *mock = context;
    ++mock->restore_count;
    if(mock->restore_fails) return -1;
    mock->peripheral.hal_state = 0x20u;
    mock->peripheral.hal_mode = 0u;
    mock->peripheral.hal_error = 0u;
    mock->peripheral.cr1 = 1u;
    mock->peripheral.cr2 = 0u;
    mock->peripheral.sr1 = 0u;
    mock->peripheral.sr2 = 0u;
    return 0;
}

static uint32_t now_ms(void *context)
{
    return ((RecoveryMock *)context)->tick;
}

static const I2c2RecoveryOps ops = {
    capture, begin, scl_low, scl_release, sda_low, sda_release,
    read_scl, read_sda, delay_ms, restore,
};

static RecoveryMock mock_idle(void)
{
    RecoveryMock mock;
    memset(&mock, 0, sizeof(mock));
    mock.scl_high = 1u;
    mock.sda_high = 1u;
    mock.peripheral.hal_state = 0x20u;
    mock.peripheral.cr1 = 1u;
    return mock;
}

int main(void)
{
    RecoveryMock mock = mock_idle();
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_HEALTHY);
    assert(mock.begin_count == 0u && mock.restore_count == 0u);

    mock = mock_idle();
    mock.peripheral.sr2 = 2u; /* peripheral BUSY with physical lines released */
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_PERIPHERAL_RESET);
    assert(mock.restore_count == 1u);

    mock = mock_idle();
    mock.sda_high = 0u;
    /* First release is the initial line release; then three clock edges. */
    mock.release_sda_after = 4u;
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_BUS_CLEAR);
    assert(i2c2_recovery_diagnostics()->pulses == 3u);
    assert(mock.restore_count == 1u && mock.scl_high && mock.sda_high);

    mock = mock_idle();
    mock.sda_high = 0u;
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_SDA_LOW);
    assert(i2c2_recovery_diagnostics()->pulses == 9u);
    assert(mock.restore_count == 1u);

    mock = mock_idle();
    mock.scl_high = 0u;
    mock.scl_stuck_low = 1u;
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_SCL_LOW);
    assert(i2c2_recovery_diagnostics()->pulses == 0u);
    assert(mock.restore_count == 1u);

    mock = mock_idle();
    mock.sda_high = 0u;
    mock.restore_fails = 1u;
    assert(i2c2_recovery_run(&ops, &mock, 1u, 0u, now_ms) ==
           I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR);
    assert(mock.restore_count == 1u);

    /* NACK/AF must not request bus recovery; HAL_TIMEOUT or its error bit does. */
    assert(!i2c2_recovery_is_timeout(1, 0x04u, 3, 0x20u));
    assert(i2c2_recovery_is_timeout(3, 0u, 3, 0x20u));
    assert(i2c2_recovery_is_timeout(1, 0x20u, 3, 0x20u));
    i2c2_recovery_reset_timeout_budget();
    assert(i2c2_recovery_claim_timeout_budget());
    assert(!i2c2_recovery_claim_timeout_budget());
    return 0;
}
