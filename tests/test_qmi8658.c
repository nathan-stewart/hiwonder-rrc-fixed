#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "qmi8658.h"

static uint8_t regs[256];
static unsigned writes;
static int fail_read_reg = -1;
static unsigned fail_after_reads;
static uint8_t write_regs[32], write_values[32];
static int fail_write_reg = -1;
static int reset_completes = 1;
static uint8_t reset_ctrl7;
static unsigned elapsed_ms, stop_ms;
static int stopping;
static int stop_verified;
static int complete_commands = 1;
static unsigned poll_delay_ms;
static int command_pending;
static unsigned armed, captured;
static int fail_enable_readback;

static void arm_irq(void *context)
{
    (void)context;
    assert(regs[QMI8658_REG_CTRL7] == 0u);
    ++armed;
}
static int legacy_status1_completion = 1;

static int read_reg(void *context, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)context;
    if(reg == QMI8658_REG_CTRL7 && regs[reg] == 0x83u) {
        assert(captured == armed);
        if(fail_enable_readback) return -1;
    }
    if(reg == fail_read_reg) {
        if(fail_after_reads == 0u) return -1;
        --fail_after_reads;
    }
    if(reg == QMI8658_REG_RESET_RESULT) assert(elapsed_ms >= 15u);
    if(reg == QMI8658_REG_CTRL7 && stopping) stop_verified = 1;
    memcpy(data, &regs[reg], length);
    if(reg == QMI8658_REG_STATUS1 && regs[QMI8658_REG_REVISION_ID] == 0x79u)
        regs[QMI8658_REG_STATUS1] &= (uint8_t)~0x01u; /* legacy read-to-clear */
    return 0;
}

static int write_reg(void *context, uint8_t reg, uint8_t value)
{
    (void)context;
    assert(writes < sizeof(write_regs));
    write_regs[writes] = reg;
    write_values[writes++] = value;
    if(reg == fail_write_reg) return -1;
    regs[reg] = value;
    if(reg == QMI8658_REG_CTRL7 && value == 0x83u) {
        assert(armed == captured + 1u);
        ++captured; /* An edge before the configuration readback. */
    }
    if(reg == QMI8658_REG_RESET) {
        assert(value == 0xB0u);
        elapsed_ms = 0u;
        regs[QMI8658_REG_RESET_RESULT] = 0u;
        regs[QMI8658_REG_CTRL7] = reset_ctrl7;
        regs[QMI8658_REG_STATUSINT] = 0u;
        command_pending = 0;
    }
    if(reg == QMI8658_REG_CTRL7 && value == 0u) {
        stopping = 1;
        stop_verified = 0;
        stop_ms = elapsed_ms;
    }
    if(reg == QMI8658_REG_CAL1_L && value == 0u && stopping) {
        assert(stop_verified && elapsed_ms - stop_ms >= 18u);
        stopping = 0;
    }
    if(reg == QMI8658_REG_CTRL9 && value == 0x12u) {
        assert(regs[QMI8658_REG_CTRL7] == 0u);
        regs[QMI8658_REG_STATUSINT] &= (uint8_t)~0x80u;
        command_pending = 1;
    }
    else if(reg == QMI8658_REG_CTRL9 && value == 0u)
        { regs[QMI8658_REG_STATUSINT] &= (uint8_t)~0x80u; command_pending = 0; }
    if(reg == QMI8658_REG_CTRL8 && regs[QMI8658_REG_REVISION_ID] == 0x79u)
        regs[QMI8658_REG_CTRL8] = 0u; /* CTRL8 is reserved on this revision. */
    return 0;
}

static void delay_ms(void *context, uint32_t ms)
{
    (void)context;
    elapsed_ms += ms;
    if(reset_completes && elapsed_ms >= 15u)
        regs[QMI8658_REG_RESET_RESULT] = 0x80u;
    if(ms == 1u) {
        poll_delay_ms += ms;
        if(complete_commands && command_pending) {
            if(regs[QMI8658_REG_REVISION_ID] == 0x79u) {
                regs[QMI8658_REG_STATUSINT] |= 0x02u; /* INT1 mirror */
                if(legacy_status1_completion)
                    regs[QMI8658_REG_STATUS1] |= 0x01u;
            } else regs[QMI8658_REG_STATUSINT] |= 0x80u;
        }
    }
}

int main(void)
{
    Qmi8658 imu = {0};
    regs[QMI8658_REG_WHO_AM_I] = 0x05;
    regs[QMI8658_REG_REVISION_ID] = 0x7C;
    /* Identity is checked before the reset/configuration write sequence. */
    regs[QMI8658_REG_WHO_AM_I] = 0x68;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -2);
    assert(writes == 0u);

    regs[QMI8658_REG_WHO_AM_I] = 0x05;
    poll_delay_ms = 0u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == 0);
    assert(imu.initialized && imu.who_am_i == 0x05 && imu.revision_id == 0x7C);
    assert(imu.ctrl1 == 0x50 && imu.ctrl2 == 0x06 && imu.ctrl3 == 0x46);
    assert(imu.ctrl5 == 0x77 && imu.ctrl7 == 0x83u);
    assert(writes == 10u);
    assert(write_regs[0] == QMI8658_REG_RESET && write_values[0] == 0xB0);
    assert(write_regs[5] == QMI8658_REG_CTRL8 && write_values[5] == 0x80u);
    assert(write_regs[7] == QMI8658_REG_CTRL9);
    assert(write_regs[8] == QMI8658_REG_CTRL9 && write_values[8] == 0u);
    assert(write_regs[9] == QMI8658_REG_CTRL7 && write_values[9] == 0x83u);
    assert(imu.ctrl8 == 0x80u && imu.cal1_l == 1u);
    assert(imu.ctrl9_command == 0x12u && imu.completion_register == QMI8658_REG_STATUSINT);
    assert(imu.ack_kind == 1u);
    assert(poll_delay_ms == 1u);

    /* Native QMI order is TEMP, AX, AY, AZ, GX, GY, GZ. */
    const int16_t burst_values[7] = {-128, -16384, 1, 32767, -32768, -1, 256};
    for(unsigned i = 0; i < 7; ++i) {
        uint16_t bits = (uint16_t)burst_values[i];
        regs[QMI8658_REG_TEMP_L + 2u*i] = (uint8_t)bits;
        regs[QMI8658_REG_TEMP_L + 2u*i + 1u] = (uint8_t)(bits >> 8);
    }
    int16_t raw[7] = {0};
    fail_read_reg = QMI8658_REG_STATUSINT;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_STATUS);
    fail_after_reads = 1u;
    regs[QMI8658_REG_STATUSINT] = 0x01u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_LOCK_STATUS);
    fail_read_reg = QMI8658_REG_TEMP_L;
    regs[QMI8658_REG_STATUSINT] = 0x03u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_BURST);
    assert((regs[QMI8658_REG_STATUSINT] & 0x02u) != 0u);
    fail_read_reg = -1;
    regs[QMI8658_REG_STATUSINT] = 0x02u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_UNEXPECTED_LOCK);
    regs[QMI8658_REG_STATUSINT] = 0u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_NO_DATA);
    regs[QMI8658_REG_STATUSINT] = 0x01u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == -5);
    regs[QMI8658_REG_STATUSINT] = 0x03u;
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == 0);
    /* Driver boundary normalizes to AX, AY, AZ, TEMP, GX, GY, GZ. */
    const int16_t expected[7] = {-16384, 1, 32767, -128, -32768, -1, 256};
    assert(memcmp(raw, expected, sizeof(raw)) == 0);
    assert(qmi8658_accel_m_s2(-16384) < -9.806f && qmi8658_accel_m_s2(-16384) > -9.807f);
    assert(qmi8658_gyro_rad_s(128) > 0.01745f && qmi8658_gyro_rad_s(128) < 0.01746f);
    assert(qmi8658_temperature_c(-128) == -0.5f);

    for(unsigned cycle = 0; cycle < 3u; ++cycle) {
        writes = 0u;
        assert(qmi8658_standby(&imu, NULL, read_reg, write_reg, delay_ms) == 0);
        assert(!imu.initialized && imu.ctrl7 == 0u && imu.ctrl1 == 0x50u);
        assert(!imu.ahb_clock_gating_disabled);
        assert(write_regs[0] == QMI8658_REG_CTRL7);
        assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_INVALID);
        writes = 0u;
        assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == 0);
        assert(imu.initialized && imu.ctrl7 == 0x83u);
    }

    /* Recovery calls the same initializer with the engines still running. */
    writes = 0u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == 0);
    assert(imu.initialized && writes == 10u);

    writes = 0u;
    reset_completes = 0;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -12);
    assert(writes == 1u && !imu.initialized && imu.failure_stage == 7u);
    assert(imu.failure_register == QMI8658_REG_RESET_RESULT);
    assert(imu.failure_observed_valid && imu.failure_observed == 0u);
    assert(imu.failure_expected == 0x80u && imu.failure_elapsed_ms == 16u);
    reset_completes = 1;

    writes = 0u;
    reset_ctrl7 = 0x83u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -9);
    assert(writes == 1u && imu.failure_stage == 8u && imu.failure_observed == 0x83u);
    reset_ctrl7 = 0u;

    writes = 0u;
    fail_write_reg = QMI8658_REG_CTRL2;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -7);
    assert(writes == 3u && imu.failure_stage == 3u && imu.failure_operation == 2u);
    assert(imu.failure_register == QMI8658_REG_CTRL2 && imu.failure_expected == 0x06u);
    assert(!imu.failure_observed_valid);
    fail_write_reg = -1;

    writes = 0u;
    fail_enable_readback = 1;
    const unsigned before = captured;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -8);
    assert(captured == before + 1u && !imu.initialized && imu.failure_stage == 5u);
    assert(qmi8658_read_raw(&imu, NULL, read_reg, raw) == QMI_READ_INVALID);
    fail_enable_readback = 0;

    /* A failed readback leaves the device marked uninitialized. */
    writes = 0u;
    command_pending = 0;
    fail_read_reg = QMI8658_REG_CTRL3;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -8);
    assert(!imu.initialized);

    /* Missing CmdDone is a bounded timeout, with readbacks and condition
     * retained for GET_STATUS rather than reduced to a generic error. */
    fail_read_reg = -1;
    writes = 0u;
    command_pending = 0;
    complete_commands = 0;
    poll_delay_ms = 0u;
    regs[QMI8658_REG_STATUSINT] = 0u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == -10);
    assert(!imu.initialized && imu.configuration_readback_available);
    assert(imu.failure_stage == 6u);
    assert(imu.failure_expected == 0x80u && imu.failure_mask == 0x80u);
    assert(imu.failure_observed == 0u);
    assert(imu.failure_elapsed_ms == 100u && poll_delay_ms == 100u);
    assert(imu.ctrl1 == 0x50 && imu.ctrl2 == 0x06 && imu.ctrl3 == 0x46);
    assert(imu.ctrl5 == 0x77 && imu.ctrl7 == 0u);

    /* Early QMI8658C revision uses STATUS1.bit0 read-to-clear and reserves
     * CTRL8; verify that acknowledgement path. */
    complete_commands = 1;
    command_pending = 0;
    writes = 0u;
    poll_delay_ms = 0u;
    memset(regs, 0, sizeof(regs));
    regs[QMI8658_REG_WHO_AM_I] = 0x05u;
    regs[QMI8658_REG_REVISION_ID] = 0x79u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == 0);
    assert(imu.initialized && imu.ctrl8 == 0u);
    assert(imu.completion_register == QMI8658_REG_STATUS1 && imu.ack_kind == 2u);
    for(unsigned i = 0; i < writes; ++i) assert(write_regs[i] != QMI8658_REG_CTRL8);

    /* Later QMI8658C documentation with the same reported revision uses the
     * STATUSINT read-to-clear completion protocol. */
    writes = 0u;
    command_pending = 0;
    poll_delay_ms = 0u;
    legacy_status1_completion = 0;
    memset(regs, 0, sizeof(regs));
    regs[QMI8658_REG_WHO_AM_I] = 0x05u;
    regs[QMI8658_REG_REVISION_ID] = 0x79u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms, arm_irq) == 0);
    assert(imu.initialized && imu.completion_register == QMI8658_REG_STATUSINT);
    assert(imu.ack_kind == 3u);
    return 0;
}
