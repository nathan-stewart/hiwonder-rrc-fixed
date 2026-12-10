#ifndef I2C2_BUS_RECOVERY_STM32_H
#define I2C2_BUS_RECOVERY_STM32_H

#include <stdint.h>
#include "i2c2_bus_recovery.h"

/* Caller must hold i2c_bus_mutexHandle for the entire recovery operation. */
uint8_t i2c2_bus_recover(uint8_t reason);

#endif
