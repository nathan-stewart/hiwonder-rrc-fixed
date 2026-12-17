#ifndef QMI8658_H
#define QMI8658_H

#include <stdint.h>

enum {
    QMI8658_REG_WHO_AM_I = 0x00,
    QMI8658_REG_REVISION_ID = 0x01,
    QMI8658_REG_CTRL1 = 0x02,
    QMI8658_REG_CTRL2 = 0x03,
    QMI8658_REG_CTRL3 = 0x04,
    QMI8658_REG_CTRL5 = 0x06,
    QMI8658_REG_CTRL7 = 0x08,
    QMI8658_REG_CTRL8 = 0x09,
    QMI8658_REG_CTRL9 = 0x0A,
    QMI8658_REG_CAL1_L = 0x0B,
    QMI8658_REG_STATUSINT = 0x2D,
    QMI8658_REG_STATUS0 = 0x2E,
    QMI8658_REG_STATUS1 = 0x2F,
    QMI8658_REG_TEMP_L = 0x33,
    QMI8658_REG_RESET_RESULT = 0x4D,
    QMI8658_REG_RESET = 0x60,
};

/* Runtime read errors. Only NO_DATA confirms both status bits are clear.
 * Ambiguous failures require a reset/reconfiguration before another read. */
enum {
    QMI_READ_INVALID = -1, QMI_READ_STATUS = -2, QMI_READ_NO_DATA = -3,
    QMI_READ_LOCK_STATUS = -4, QMI_READ_LOCK_TIMEOUT = -5, QMI_READ_BURST = -6,
    QMI_READ_UNEXPECTED_LOCK = -7,
};

typedef int (*Qmi8658Read)(void *context, uint8_t reg, uint8_t *data, uint16_t length);
typedef int (*Qmi8658Write)(void *context, uint8_t reg, uint8_t value);
typedef void (*Qmi8658BeforeEnable)(void *context);
typedef void (*Qmi8658Delay)(void *context, uint32_t ms);

typedef struct {
    uint8_t address;
    uint8_t who_am_i;
    uint8_t revision_id;
    uint8_t ctrl1, ctrl2, ctrl3, ctrl5, ctrl7;
    uint8_t ctrl8, cal1_l, cal1_l_readback, ctrl9_command, completion_register, ack_kind;
    uint8_t ahb_clock_gating_disabled;
    uint8_t initialized;
    /* Retained post-mortem initialization context. Values are meaningful when
     * failure_stage is nonzero; timeout_ms is elapsed bounded poll time. */
    uint8_t configuration_readback_available;
    uint8_t failure_stage;
    uint8_t failure_expected;
    uint8_t failure_mask;
    uint8_t failure_observed;
    uint8_t failure_register;
    uint8_t failure_operation; /* 1 read, 2 write */
    uint8_t failure_observed_valid;
    uint32_t failure_elapsed_ms;
} Qmi8658;

int qmi8658_init(Qmi8658 *device, uint8_t address, void *context,
                 Qmi8658Read read, Qmi8658Write write, Qmi8658Delay delay,
                 Qmi8658BeforeEnable before_enable);
int qmi8658_read_raw(Qmi8658 *device, void *context, Qmi8658Read read,
                     int16_t canonical[7]);
int qmi8658_standby(Qmi8658 *device, void *context, Qmi8658Read read,
                          Qmi8658Write write, Qmi8658Delay delay);
float qmi8658_accel_m_s2(int16_t raw);
float qmi8658_gyro_rad_s(int16_t raw);
float qmi8658_temperature_c(int16_t raw);

#endif
