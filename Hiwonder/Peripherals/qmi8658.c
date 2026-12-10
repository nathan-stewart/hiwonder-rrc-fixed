#include "qmi8658.h"
#include <math.h>
#include <stddef.h>

#define QMI_WHO_AM_I_VALUE 0x05u
#define QMI_RESET_VALUE 0xB0u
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
       QMI_STAGE_SYNC_SAMPLE_START=5u, QMI_STAGE_AHB_CMD=6u };

static int read_byte(void *context, Qmi8658Read read, uint8_t reg, uint8_t *value)
{
    return read(context, reg, value, 1u);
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
    device->failure_expected = completion_mask;
    device->failure_mask = completion_mask;
    device->failure_observed = 0u;
    device->failure_elapsed_ms = 0u;
    device->cal1_l = disabled ? 1u : 0u;
    if(write(context, QMI8658_REG_CAL1_L, device->cal1_l) != 0) return -1;
    uint8_t cal_readback = 0u;
    if(read_byte(context, read, QMI8658_REG_CAL1_L, &cal_readback) != 0) return -2;
    device->cal1_l_readback = cal_readback;
    if(cal_readback != device->cal1_l) {
        device->failure_expected = device->cal1_l;
        device->failure_mask = 0xFFu;
        device->failure_observed = cal_readback;
        return -5;
    }
    device->ctrl9_command = 0x12u;
    if(write(context, QMI8658_REG_CTRL9, device->ctrl9_command) != 0) return -1;
    for(uint32_t elapsed = 0u; elapsed < QMI_CTRL9_TIMEOUT_MS; ++elapsed) {
        uint8_t status = 0u;
        if(read_byte(context, read, completion_reg, &status) != 0) return -2;
        device->failure_observed = status;
        device->failure_elapsed_ms = elapsed;
        if((status & completion_mask) != 0u) {
            if(revision_has_legacy_protocol) {
                /* Both documented C protocols can expose INT1. Check the
                 * early read-to-clear STATUS1 flag before treating the
                 * STATUSINT read as the later read-to-clear acknowledgement. */
                uint8_t legacy_status = 0u;
                if(read_byte(context, read, QMI8658_REG_STATUS1, &legacy_status) != 0)
                    return -2;
                if((legacy_status & QMI_STATUS1_LEGACY_CMD_DONE) != 0u) {
                    device->completion_register = QMI8658_REG_STATUS1;
                    device->failure_expected = QMI_STATUS1_LEGACY_CMD_DONE;
                    device->failure_mask = QMI_STATUS1_LEGACY_CMD_DONE;
                    device->failure_observed = legacy_status;
                    device->ack_kind = 2u;
                } else {
                    device->completion_register = completion_reg;
                    device->failure_expected = completion_mask;
                    device->failure_mask = completion_mask;
                    device->failure_observed = status;
                    device->ack_kind = 3u;
                }
            } else if(write(context, QMI8658_REG_CTRL9, 0x00u) != 0) return -3;
            else device->ack_kind = 1u;
            device->ahb_clock_gating_disabled = disabled;
            device->failure_stage = QMI_STAGE_NONE;
            device->failure_elapsed_ms = elapsed;
            return 0;
        }
        if(revision_has_legacy_protocol) {
            uint8_t legacy_status = 0u;
            if(read_byte(context, read, QMI8658_REG_STATUS1, &legacy_status) != 0) return -2;
            if((legacy_status & QMI_STATUS1_LEGACY_CMD_DONE) != 0u) {
                device->completion_register = QMI8658_REG_STATUS1;
                device->failure_expected = QMI_STATUS1_LEGACY_CMD_DONE;
                device->failure_mask = QMI_STATUS1_LEGACY_CMD_DONE;
                device->failure_observed = legacy_status;
                device->failure_elapsed_ms = elapsed;
                device->ack_kind = 2u; /* read-to-clear STATUS1 */
                device->ahb_clock_gating_disabled = disabled;
                device->failure_stage = QMI_STAGE_NONE;
                return 0;
            }
            device->completion_register = QMI8658_REG_STATUS1;
            device->failure_expected = QMI_STATUS1_LEGACY_CMD_DONE;
            device->failure_mask = QMI_STATUS1_LEGACY_CMD_DONE;
            device->failure_observed = legacy_status;
        }
        delay(context, 1u);
    }
    device->failure_elapsed_ms = QMI_CTRL9_TIMEOUT_MS;
    return -4;
}

int qmi8658_init(Qmi8658 *device, uint8_t address, void *context,
                 Qmi8658Read read, Qmi8658Write write, Qmi8658Delay delay)
{
    if(device == NULL || read == NULL || write == NULL || delay == NULL ||
       (address != 0x6Au && address != 0x6Bu)) return -1;
    device->initialized = 0u;
    device->ahb_clock_gating_disabled = 0u;
    device->configuration_readback_available = 0u;
    device->failure_stage = QMI_STAGE_ID;
    device->failure_expected = QMI_WHO_AM_I_VALUE;
    device->failure_mask = 0xFFu;
    device->failure_observed = 0u;
    device->failure_elapsed_ms = 0u;
    device->address = address;

    /* Validate identity before any write, including reset. */
    if(read_byte(context, read, QMI8658_REG_WHO_AM_I, &device->who_am_i) != 0 ||
       device->who_am_i != QMI_WHO_AM_I_VALUE) return -2;
    if(read_byte(context, read, QMI8658_REG_REVISION_ID, &device->revision_id) != 0)
        return -3;
    device->failure_stage = QMI_STAGE_RESET;
    if(write(context, QMI8658_REG_RESET, QMI_RESET_VALUE) != 0) return -4;
    delay(context, 20u);
    if(read_byte(context, read, QMI8658_REG_WHO_AM_I, &device->who_am_i) != 0 ||
       device->who_am_i != QMI_WHO_AM_I_VALUE) return -5;
    if(read_byte(context, read, QMI8658_REG_REVISION_ID, &device->revision_id) != 0)
        return -6;

    /* Keep sensors stopped while setting format, ranges, ODRs, and filters. */
    device->failure_stage = QMI_STAGE_FORMAT;
    if(write(context, QMI8658_REG_CTRL1, QMI_CTRL1_CONFIG) != 0 ||
       write(context, QMI8658_REG_CTRL2, QMI_CTRL2_CONFIG) != 0 ||
       write(context, QMI8658_REG_CTRL3, QMI_CTRL3_CONFIG) != 0 ||
       write(context, QMI8658_REG_CTRL5, QMI_CTRL5_CONFIG) != 0) return -7;
    /* QMI8658C revision 0.6 predates CTRL8 handshake selection and documents
     * STATUS1.bit0 as the read-to-clear CmdDone acknowledgement. Newer C and A
     * revisions support CTRL8.bit7; verify that the selected route stuck. */
    if(device->revision_id != QMI_REVISION_C_LEGACY &&
       write(context, QMI8658_REG_CTRL8, QMI_CTRL8_STATUSINT_HANDSHAKE) != 0) return -7;
    if(read_byte(context, read, QMI8658_REG_CTRL8, &device->ctrl8) != 0) return -8;

    /* Read back the selected ranges/ODRs/filter settings before a later stage
     * can fail, so GET_STATUS retains useful configuration evidence. */
    device->failure_stage = QMI_STAGE_CONFIGURATION_READBACK;
    if(read_byte(context, read, QMI8658_REG_CTRL1, &device->ctrl1) != 0 ||
       read_byte(context, read, QMI8658_REG_CTRL2, &device->ctrl2) != 0 ||
       read_byte(context, read, QMI8658_REG_CTRL3, &device->ctrl3) != 0 ||
       read_byte(context, read, QMI8658_REG_CTRL5, &device->ctrl5) != 0) {
        (void)qmi8658_set_low_power(device, context, read, write, delay);
        return -8;
    }
    device->configuration_readback_available = 1u;
    if(device->ctrl1 != QMI_CTRL1_CONFIG || device->ctrl2 != QMI_CTRL2_CONFIG ||
       device->ctrl3 != QMI_CTRL3_CONFIG || device->ctrl5 != QMI_CTRL5_CONFIG) {
        device->failure_expected = device->ctrl1 != QMI_CTRL1_CONFIG ? QMI_CTRL1_CONFIG :
            (device->ctrl2 != QMI_CTRL2_CONFIG ? QMI_CTRL2_CONFIG :
             (device->ctrl3 != QMI_CTRL3_CONFIG ? QMI_CTRL3_CONFIG : QMI_CTRL5_CONFIG));
        device->failure_observed = device->ctrl1 != QMI_CTRL1_CONFIG ? device->ctrl1 :
            (device->ctrl2 != QMI_CTRL2_CONFIG ? device->ctrl2 :
             (device->ctrl3 != QMI_CTRL3_CONFIG ? device->ctrl3 : device->ctrl5));
        device->failure_mask = 0xFFu;
        return -9;
    }
    /* The manufacturer's sequence applies AHB gating with the sensor engines
     * stopped, then enables SyncSample. The CTRL9 command is not a data-ready
     * operation and should not be issued while the engines are running. */
    device->failure_stage = QMI_STAGE_SYNC_SAMPLE_START;
    device->failure_expected = 0x00u;
    device->failure_mask = 0xFFu;
    device->failure_observed = 0u;
    /* CTRL9 commands are issued with both engines stopped, as in the QST
     * sequence. SyncSample is enabled only after the handshake completes. */
    if(write(context, QMI8658_REG_CTRL7, 0x00u) != 0) return -7;
    if(read_byte(context, read, QMI8658_REG_CTRL7, &device->ctrl7) != 0) return -8;
    if(device->ctrl7 != 0u) {
        device->failure_expected = 0u;
        device->failure_observed = device->ctrl7;
        device->failure_mask = 0xFFu;
        return -9;
    }
    if(set_ahb_clock_gating(device, context, read, write, delay, 1u) != 0) return -10;
    device->failure_stage = QMI_STAGE_SYNC_SAMPLE_START;
    device->failure_expected = QMI_CTRL7_CONFIG;
    device->failure_mask = 0xFFu;
    if(write(context, QMI8658_REG_CTRL7, QMI_CTRL7_CONFIG) != 0) return -7;
    delay(context, 10u);
    if(read_byte(context, read, QMI8658_REG_CTRL7, &device->ctrl7) != 0) return -8;
    if(device->ctrl7 != QMI_CTRL7_CONFIG) {
        device->failure_expected = QMI_CTRL7_CONFIG;
        device->failure_mask = 0xFFu;
        device->failure_observed = device->ctrl7;
        return -9;
    }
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

int qmi8658_set_low_power(Qmi8658 *device, void *context, Qmi8658Read read,
                          Qmi8658Write write, Qmi8658Delay delay)
{
    if(device == NULL || read == NULL || write == NULL || delay == NULL) return -1;
    if(write(context, QMI8658_REG_CTRL7, 0x00u) != 0) return -2;
    device->ctrl7 = 0u;
    if(device->ahb_clock_gating_disabled &&
       set_ahb_clock_gating(device, context, read, write, delay, 0u) != 0) return -3;
    if(write(context, QMI8658_REG_CTRL1, 0x41u) != 0) return -4;
    device->ctrl1 = 0x41u;
    device->initialized = 0u;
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
