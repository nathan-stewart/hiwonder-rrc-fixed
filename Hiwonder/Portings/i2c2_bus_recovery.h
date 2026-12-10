#ifndef I2C2_BUS_RECOVERY_H
#define I2C2_BUS_RECOVERY_H

#include <stdint.h>

enum {
    I2C2_RECOVERY_REASON_STARTUP = 1u,
    I2C2_RECOVERY_REASON_TIMEOUT = 2u,
    I2C2_RECOVERY_REASON_ACQUISITION = 3u,
};

enum {
    I2C2_RECOVERY_RESULT_HEALTHY = 0u,
    I2C2_RECOVERY_RESULT_PERIPHERAL_RESET = 1u,
    I2C2_RECOVERY_RESULT_BUS_CLEAR = 2u,
    I2C2_RECOVERY_RESULT_SCL_LOW = 3u,
    I2C2_RECOVERY_RESULT_SDA_LOW = 4u,
    I2C2_RECOVERY_RESULT_PERIPHERAL_ERROR = 5u,
    I2C2_RECOVERY_RESULT_GPIO_ERROR = 6u,
};

typedef struct {
    uint8_t lines; /* bit 0 SCL, bit 1 SDA */
    uint8_t hal_state;
    uint8_t hal_mode;
    uint8_t addr_flag_cleared;
    uint32_t hal_error;
    uint16_t cr1;
    uint16_t cr2;
    uint16_t sr1;
    uint16_t sr2;
    uint16_t ccr;
    uint16_t trise;
} I2c2RecoverySnapshot;

typedef struct {
    void (*capture)(void *context, I2c2RecoverySnapshot *snapshot);
    int (*begin_gpio_clear)(void *context);
    void (*drive_scl_low)(void *context);
    void (*release_scl)(void *context);
    void (*drive_sda_low)(void *context);
    void (*release_sda)(void *context);
    uint8_t (*read_scl)(void *context);
    uint8_t (*read_sda)(void *context);
    void (*delay_ms)(void *context, uint32_t delay_ms);
    int (*restore_and_reinitialize)(void *context);
} I2c2RecoveryOps;

typedef struct {
    uint8_t reason;
    uint8_t result;
    uint8_t pulses;
    I2c2RecoverySnapshot initial;
    I2c2RecoverySnapshot final;
    uint32_t attempts;
    uint32_t successes;
    uint32_t failures;
    uint32_t elapsed_ms;
} I2c2RecoveryDiagnostics;

uint8_t i2c2_recovery_run(const I2c2RecoveryOps *ops, void *context,
                          uint8_t reason, uint32_t start_ms,
                          uint32_t (*now_ms)(void *context));
uint8_t i2c2_recovery_is_timeout(int hal_status, uint32_t hal_error,
                                 int timeout_status, uint32_t timeout_error);
void i2c2_recovery_reset_timeout_budget(void);
uint8_t i2c2_recovery_claim_timeout_budget(void);
const I2c2RecoveryDiagnostics *i2c2_recovery_diagnostics(void);

#endif
