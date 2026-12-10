#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "qmi8658.h"

static uint8_t regs[256];
static unsigned writes;
static int fail_read_reg = -1;
static unsigned fail_after_reads;
static uint8_t write_regs[16], write_values[16];
static int complete_commands = 1;
static unsigned poll_delay_ms;
static int command_pending;
static int legacy_status1_completion = 1;

static int read_reg(void *context, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)context;
    if(reg == fail_read_reg) {
        if(fail_after_reads == 0u) return -1;
        --fail_after_reads;
    }
    memcpy(data, &regs[reg], length);
    if(reg == QMI8658_REG_STATUS1 && regs[QMI8658_REG_REVISION_ID] == 0x79u)
        regs[QMI8658_REG_STATUS1] &= (uint8_t)~0x01u; /* legacy read-to-clear */
    return 0;
}

static int write_reg(void *context, uint8_t reg, uint8_t value)
{
    (void)context;
    write_regs[writes] = reg;
    write_values[writes++] = value;
    regs[reg] = value;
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
    assert(ms == 1u || ms == 10u || ms >= 15u);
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
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == -2);
    assert(writes == 0u);

    regs[QMI8658_REG_WHO_AM_I] = 0x05;
    poll_delay_ms = 0u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == 0);
    assert(imu.initialized && imu.who_am_i == 0x05 && imu.revision_id == 0x7C);
    assert(imu.ctrl1 == 0x50 && imu.ctrl2 == 0x06 && imu.ctrl3 == 0x46);
    assert(imu.ctrl5 == 0x77 && imu.ctrl7 == 0x83u);
    assert(writes == 11u);
    assert(write_regs[0] == QMI8658_REG_RESET && write_values[0] == 0xB0);
    assert(write_regs[5] == QMI8658_REG_CTRL8 && write_values[5] == 0x80u);
    assert(write_regs[6] == QMI8658_REG_CTRL7 && write_values[6] == 0u);
    assert(write_regs[8] == QMI8658_REG_CTRL9);
    assert(write_regs[9] == QMI8658_REG_CTRL9 && write_values[9] == 0u);
    assert(write_regs[10] == QMI8658_REG_CTRL7 && write_values[10] == 0x83u);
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

    assert(qmi8658_set_low_power(&imu, NULL, read_reg, write_reg, delay_ms) == 0);
    assert(!imu.initialized && imu.ctrl7 == 0u && imu.ctrl1 == 0x41u);

    /* A failed readback leaves the device marked uninitialized. */
    writes = 0u;
    command_pending = 0;
    fail_read_reg = QMI8658_REG_CTRL3;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == -8);
    assert(!imu.initialized);

    /* Missing CmdDone is a bounded timeout, with readbacks and condition
     * retained for GET_STATUS rather than reduced to a generic error. */
    fail_read_reg = -1;
    writes = 0u;
    command_pending = 0;
    complete_commands = 0;
    poll_delay_ms = 0u;
    regs[QMI8658_REG_STATUSINT] = 0u;
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == -10);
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
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == 0);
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
    assert(qmi8658_init(&imu, 0x6A, NULL, read_reg, write_reg, delay_ms) == 0);
    assert(imu.initialized && imu.completion_register == QMI8658_REG_STATUSINT);
    assert(imu.ack_kind == 3u);
    return 0;
}
