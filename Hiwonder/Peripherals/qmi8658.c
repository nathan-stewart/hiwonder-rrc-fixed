#include "qmi8658.h"
#include <math.h>
#include <stddef.h>

#define QMI_WHO_AM_I_VALUE 0x05u
#define QMI_RESET_VALUE 0xB0u
#define QMI_RESET_DONE 0x80u
#define QMI_RESET_WAIT_MS 16u /* 15 ms reset limit plus tick quantization */
#define QMI_ENGINE_STOP_MS 19u /* two periods at 112.1 Hz plus tick quantization */
#define QMI_CTRL1_CONFIG 0x50u /* little endian, auto-increment, INT2 push-pull */
#define QMI_CTRL2_CONFIG 0x06u /* ±2 g, accel ODR code 6 */
#define QMI_CTRL3_CONFIG 0x46u /* ±256 dps, gyro ODR code 6 */
#define QMI_CTRL5_CONFIG 0x77u /* both LPFs enabled, mode 11 (13.37% ODR) */
#define QMI_CTRL7_CONFIG 0x83u /* accel + gyro with SyncSample data locking */
#define QMI_CTRL8_STATUSINT_HANDSHAKE 0x80u
#define QMI_STATUSINT_CMD_DONE 0x80u
#define QMI_STATUSINT_INT1_LEVEL 0x02u
#define QMI_STATUSINT_LOCKED 0x02u
#define QMI_STATUSINT_AVAILABLE 0x01u
#define QMI_STATUS1_LEGACY_CMD_DONE 0x01u
#define QMI_REVISION_C_LEGACY 0x79u
#define QMI_CTRL9_TIMEOUT_MS 100u

enum { QMI_STAGE_NONE=0u, QMI_STAGE_ID=1u, QMI_STAGE_RESET=2u,
       QMI_STAGE_FORMAT=3u, QMI_STAGE_CONFIGURATION_READBACK=4u,
       QMI_STAGE_SYNC_SAMPLE_START=5u, QMI_STAGE_AHB_CMD=6u,
       QMI_STAGE_RESET_READY=7u, QMI_STAGE_ENGINES_STOPPED=8u,
       QMI_STAGE_STANDBY=9u };

static int read_byte(void *context, Qmi8658Read read, uint8_t reg, uint8_t *value)
{
    return read(context, reg, value, 1u);
}

static int tracked_read(Qmi8658 *device, void *context, Qmi8658Read read,
                        uint8_t reg, uint8_t *value, uint8_t expected, uint8_t mask)
{
    device->failure_register = reg;
    device->failure_operation = 1u;
    device->failure_expected = expected;
    device->failure_mask = mask;
    device->failure_observed_valid = 0u;
    device->failure_observed = 0u;
    int result = read_byte(context, read, reg, value);
    if(result == 0) {
        device->failure_observed = *value;
        device->failure_observed_valid = 1u;
    }
    return result;
}

static int tracked_write(Qmi8658 *device, void *context, Qmi8658Write write,
                         uint8_t reg, uint8_t value)
{
    device->failure_register = reg;
    device->failure_operation = 2u;
    device->failure_expected = value;
    device->failure_mask = 0xFFu;
    device->failure_observed_valid = 0u;
    device->failure_observed = 0u;
    return write(context, reg, value);
}

static int set_ahb_clock_gating(Qmi8658 *device, void *context,
                                Qmi8658Read read, Qmi8658Write write,
                                Qmi8658Delay delay, uint8_t disabled)
{
    device->failure_stage = QMI_STAGE_AHB_CMD;
    uint8_t revision_has_legacy_protocol =
        (uint8_t)(device->revision_id == QMI_REVISION_C_LEGACY);
    uint8_t completion_reg = QMI8658_REG_STATUSINT;
    uint8_t completion_mask = (device->ctrl8 & 0x80u) != 0u ?
        QMI_STATUSINT_CMD_DONE : QMI_STATUSINT_INT1_LEVEL;
    device->completion_register = completion_reg;
    device->failure_elapsed_ms = 0u;
    device->cal1_l = disabled ? 1u : 0u;
    if(tracked_write(device, context, write, QMI8658_REG_CAL1_L, device->cal1_l) != 0) return -1;
    if(tracked_read(device, context, read, QMI8658_REG_CAL1_L, &device->cal1_l_readback,
                    device->cal1_l, 0xFFu) != 0) return -2;
    if(device->cal1_l_readback != device->cal1_l) return -5;
    device->ctrl9_command = 0x12u;
    if(tracked_write(device, context, write, QMI8658_REG_CTRL9, device->ctrl9_command) != 0) return -1;
    for(uint32_t elapsed = 0u; elapsed < QMI_CTRL9_TIMEOUT_MS; ++elapsed) {
        uint8_t status = 0u;
        device->failure_elapsed_ms = elapsed;
        if(tracked_read(device, context, read, completion_reg, &status,
                        completion_mask, completion_mask) != 0) return -2;
        if((status & completion_mask) != 0u) {
            if(revision_has_legacy_protocol) {
                /* Both documented C protocols can expose INT1. Check the
                 * early read-to-clear STATUS1 flag before treating the
                 * STATUSINT read as the later read-to-clear acknowledgement. */
                uint8_t legacy_status = 0u;
                if(tracked_read(device, context, read, QMI8658_REG_STATUS1, &legacy_status,
                                QMI_STATUS1_LEGACY_CMD_DONE, QMI_STATUS1_LEGACY_CMD_DONE) != 0)
                    return -2;
                if((legacy_status & QMI_STATUS1_LEGACY_CMD_DONE) != 0u) {
                    device->completion_register = QMI8658_REG_STATUS1;
                    device->ack_kind = 2u;
                } else {
                    device->completion_register = completion_reg;
                    device->ack_kind = 3u;
                }
            } else if(tracked_write(device, context, write, QMI8658_REG_CTRL9, 0x00u) != 0) return -3;
            else device->ack_kind = 1u;
            device->ahb_clock_gating_disabled = disabled;
            device->failure_stage = QMI_STAGE_NONE;
            device->failure_elapsed_ms = elapsed;
            return 0;
        }
        if(revision_has_legacy_protocol) {
            uint8_t legacy_status = 0u;
            if(tracked_read(device, context, read, QMI8658_REG_STATUS1, &legacy_status,
                                QMI_STATUS1_LEGACY_CMD_DONE, QMI_STATUS1_LEGACY_CMD_DONE) != 0) return -2;
            if((legacy_status & QMI_STATUS1_LEGACY_CMD_DONE) != 0u) {
                device->completion_register = QMI8658_REG_STATUS1;
                device->failure_elapsed_ms = elapsed;
                device->ack_kind = 2u; /* read-to-clear STATUS1 */
                device->ahb_clock_gating_disabled = disabled;
                device->failure_stage = QMI_STAGE_NONE;
                return 0;
            }
            device->completion_register = QMI8658_REG_STATUS1;
        }
        delay(context, 1u);
    }
    device->failure_elapsed_ms = QMI_CTRL9_TIMEOUT_MS;
    return -4;
}

int qmi8658_init(Qmi8658 *device, uint8_t address, void *context,
                 Qmi8658Read read, Qmi8658Write write, Qmi8658Delay delay,
                 Qmi8658BeforeEnable before_enable)
{
    if(device == NULL || read == NULL || write == NULL || delay == NULL ||
       (address != 0x6Au && address != 0x6Bu)) return -1;
    device->initialized = 0u;
    device->ahb_clock_gating_disabled = 0u;
    device->configuration_readback_available = 0u;
    device->failure_stage = QMI_STAGE_ID;
    device->failure_elapsed_ms = 0u;
    device->address = address;

    /* Identify the device before writing; identity does not indicate reset readiness. */
    if(tracked_read(device, context, read, QMI8658_REG_WHO_AM_I, &device->who_am_i,
                    QMI_WHO_AM_I_VALUE, 0xFFu) != 0 ||
       device->who_am_i != QMI_WHO_AM_I_VALUE) return -2;
    if(tracked_read(device, context, read, QMI8658_REG_REVISION_ID,
                    &device->revision_id, 0u, 0u) != 0) return -3;

    device->failure_stage = QMI_STAGE_RESET;
    if(tracked_write(device, context, write, QMI8658_REG_RESET, QMI_RESET_VALUE) != 0)
        return -4;
    delay(context, QMI_RESET_WAIT_MS);
    /* Check reset-result before CTRL9 or enabling either engine can overwrite it.
     * A transfer error aborts immediately. A successful read without the marker
     * at the documented deadline is a device reset-completion timeout. */
    device->failure_stage = QMI_STAGE_RESET_READY;
    device->failure_elapsed_ms = QMI_RESET_WAIT_MS;
    uint8_t reset_result = 0u;
    if(tracked_read(device, context, read, QMI8658_REG_RESET_RESULT, &reset_result,
                    QMI_RESET_DONE, 0xFFu) != 0) return -11;
    if(reset_result != QMI_RESET_DONE) return -12;

    device->failure_stage = QMI_STAGE_ID;
    if(tracked_read(device, context, read, QMI8658_REG_WHO_AM_I, &device->who_am_i,
                    QMI_WHO_AM_I_VALUE, 0xFFu) != 0 ||
       device->who_am_i != QMI_WHO_AM_I_VALUE) return -5;
    if(tracked_read(device, context, read, QMI8658_REG_REVISION_ID,
                    &device->revision_id, 0u, 0u) != 0) return -6;

    device->failure_stage = QMI_STAGE_ENGINES_STOPPED;
    if(tracked_read(device, context, read, QMI8658_REG_CTRL7, &device->ctrl7,
                    0u, 0xFFu) != 0) return -8;
    if(device->ctrl7 != 0u) return -9;

    const struct { uint8_t reg, value; uint8_t *readback; } format[] = {
        {QMI8658_REG_CTRL1, QMI_CTRL1_CONFIG, &device->ctrl1},
        {QMI8658_REG_CTRL2, QMI_CTRL2_CONFIG, &device->ctrl2},
        {QMI8658_REG_CTRL3, QMI_CTRL3_CONFIG, &device->ctrl3},
        {QMI8658_REG_CTRL5, QMI_CTRL5_CONFIG, &device->ctrl5},
    };
    device->failure_stage = QMI_STAGE_FORMAT;
    for(size_t i = 0; i < sizeof(format) / sizeof(format[0]); ++i) {
        if(tracked_write(device, context, write, format[i].reg, format[i].value) != 0)
            return -7;
    }
    /* Legacy C revisions reserve CTRL8 and use the STATUS1 acknowledgement. */
    if(device->revision_id != QMI_REVISION_C_LEGACY &&
       tracked_write(device, context, write, QMI8658_REG_CTRL8,
                     QMI_CTRL8_STATUSINT_HANDSHAKE) != 0) return -7;

    device->failure_stage = QMI_STAGE_CONFIGURATION_READBACK;
    uint8_t handshake_mask = device->revision_id == QMI_REVISION_C_LEGACY ?
        0u : QMI_CTRL8_STATUSINT_HANDSHAKE;
    if(tracked_read(device, context, read, QMI8658_REG_CTRL8, &device->ctrl8,
                    handshake_mask, handshake_mask) != 0) return -8;
    if((device->ctrl8 & handshake_mask) != handshake_mask) return -9;
    for(size_t i = 0; i < sizeof(format) / sizeof(format[0]); ++i) {
        if(tracked_read(device, context, read, format[i].reg, format[i].readback,
                        format[i].value, 0xFFu) != 0) return -8;
        if(*format[i].readback != format[i].value) return -9;
    }
    device->configuration_readback_available = 1u;

    if(set_ahb_clock_gating(device, context, read, write, delay, 1u) != 0) return -10;
    device->failure_stage = QMI_STAGE_SYNC_SAMPLE_START;
    if(before_enable != NULL) before_enable(context);
    if(tracked_write(device, context, write, QMI8658_REG_CTRL7, QMI_CTRL7_CONFIG) != 0)
        return -7;
    delay(context, 10u);
    if(tracked_read(device, context, read, QMI8658_REG_CTRL7, &device->ctrl7,
                    QMI_CTRL7_CONFIG, 0xFFu) != 0) return -8;
    if(device->ctrl7 != QMI_CTRL7_CONFIG) return -9;
    device->initialized = 1u;
    device->failure_stage = QMI_STAGE_NONE;
    return 0;
}

int qmi8658_read_raw(Qmi8658 *device, void *context, Qmi8658Read read,
                     int16_t canonical[7])
{
    if(device == NULL || !device->initialized || read == NULL || canonical == NULL)
        return QMI_READ_INVALID;
    /* STATUSINT starts the SyncSample handshake. A failed transfer may
     * have reached the device. Treat an unknown or retained lock as unsafe
     * to retry until the caller runs the reset and initialization sequence. */
    uint8_t status = 0u;
    if(read_byte(context, read, QMI8658_REG_STATUSINT, &status) != 0)
        return QMI_READ_STATUS;
    if((status & QMI_STATUSINT_AVAILABLE) == 0u)
        return (status & QMI_STATUSINT_LOCKED) != 0u ?
            QMI_READ_UNEXPECTED_LOCK : QMI_READ_NO_DATA;
    for(uint8_t attempt = 0u; (status & QMI_STATUSINT_LOCKED) == 0u && attempt < 4u; ++attempt) {
        if(read_byte(context, read, QMI8658_REG_STATUSINT, &status) != 0)
            return QMI_READ_LOCK_STATUS;
    }
    if((status & QMI_STATUSINT_LOCKED) == 0u) return QMI_READ_LOCK_TIMEOUT;
    /* Only a complete burst through GZ_H releases a confirmed lock. */
    uint8_t bytes[14];
    if(read(context, QMI8658_REG_TEMP_L, bytes, sizeof(bytes)) != 0)
        return QMI_READ_BURST;
    int16_t burst[7];
    for(uint8_t i = 0u; i < 7u; ++i) {
        uint16_t bits = (uint16_t)bytes[2u*i] | ((uint16_t)bytes[2u*i + 1u] << 8);
        burst[i] = (int16_t)bits;
    }
    /* Native QMI8658 burst order is TEMP, AX, AY, AZ, GX, GY, GZ.
     * Normalize here so the shared RRC wire format remains AX, AY, AZ,
     * TEMP, GX, GY, GZ for both supported devices. Values remain native. */
    canonical[0] = burst[1];
    canonical[1] = burst[2];
    canonical[2] = burst[3];
    canonical[3] = burst[0];
    canonical[4] = burst[4];
    canonical[5] = burst[5];
    canonical[6] = burst[6];
    return 0;
}

int qmi8658_standby(Qmi8658 *device, void *context, Qmi8658Read read,
                    Qmi8658Write write, Qmi8658Delay delay)
{
    if(device == NULL || read == NULL || write == NULL || delay == NULL) return -1;
    device->initialized = 0u;
    device->failure_stage = QMI_STAGE_STANDBY;
    device->failure_elapsed_ms = 0u;
    if(tracked_write(device, context, write, QMI8658_REG_CTRL7, 0u) != 0) return -2;
    if(tracked_read(device, context, read, QMI8658_REG_CTRL7, &device->ctrl7,
                    0u, 0xFFu) != 0 || device->ctrl7 != 0u) return -3;
    delay(context, QMI_ENGINE_STOP_MS);
    if(device->ahb_clock_gating_disabled &&
       set_ahb_clock_gating(device, context, read, write, delay, 0u) != 0) return -4;

    device->failure_stage = QMI_STAGE_STANDBY;
    /* SensorDisable stays clear. Preserve the configured interface and INT2
     * routing. With CTRL7 cleared the stopped engines generate no data-ready. */
    if(tracked_write(device, context, write, QMI8658_REG_CTRL1, QMI_CTRL1_CONFIG) != 0)
        return -5;
    if(tracked_read(device, context, read, QMI8658_REG_CTRL1, &device->ctrl1,
                    QMI_CTRL1_CONFIG, 0xFFu) != 0 || device->ctrl1 != QMI_CTRL1_CONFIG)
        return -6;
    device->failure_stage = QMI_STAGE_NONE;
    return 0;
}

float qmi8658_accel_m_s2(int16_t raw)
{
    return ((float)raw * 9.80665f) / 16384.0f;
}

float qmi8658_gyro_rad_s(int16_t raw)
{
    return ((float)raw / 128.0f) * (float)(3.14159265358979323846 / 180.0);
}

float qmi8658_temperature_c(int16_t raw)
{
    return (float)raw / 256.0f;
}
