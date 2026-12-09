#ifndef STARTUP_DIAGNOSTICS_H
#define STARTUP_DIAGNOSTICS_H

#include <stdint.h>

enum {
    STARTUP_STAGE_GPIO = 1u,
    STARTUP_STAGE_PERIPHERALS = 2u,
    STARTUP_STAGE_RTOS_OBJECTS = 3u,
    STARTUP_STAGE_SCHEDULER = 4u,
    STARTUP_STAGE_APP_TASK = 5u,
};

enum {
    STARTUP_FAULT_ERROR_HANDLER = 1u,
    STARTUP_FAULT_MALLOC = 2u,
    STARTUP_FAULT_STACK_OVERFLOW = 3u,
    STARTUP_FAULT_HARDFAULT = 4u,
    STARTUP_FAULT_MEMMANAGE = 5u,
    STARTUP_FAULT_BUS = 6u,
    STARTUP_FAULT_USAGE = 7u,
    STARTUP_FAULT_ASSERT = 8u,
    STARTUP_FAULT_RTOS_OBJECT = 9u,
    STARTUP_FAULT_KERNEL_START = 10u,
};

#ifdef STARTUP_DIAGNOSTICS
typedef struct {
    volatile uint32_t magic;
    volatile uint32_t reason;
    volatile uint32_t last_stage;
    volatile uint32_t exc_return;
    volatile uint32_t stacked_sp;
    volatile uint32_t cfsr;
    volatile uint32_t hfsr;
    volatile uint32_t dfsr;
    volatile uint32_t mmfar;
    volatile uint32_t bfar;
    volatile uint32_t afsr;
    volatile uint32_t r0;
    volatile uint32_t r1;
    volatile uint32_t r2;
    volatile uint32_t r3;
    volatile uint32_t r12;
    volatile uint32_t lr;
    volatile uint32_t pc;
    volatile uint32_t xpsr;
} StartupDiagFaultRecord;

extern volatile StartupDiagFaultRecord startup_diag_fault_record;
extern volatile uint32_t startup_diag_last_stage;

void startup_diag_mark(uint32_t stage);
void startup_diag_note(uint32_t reason);
__attribute__((noreturn)) void startup_diag_fault(uint32_t reason);
__attribute__((noreturn)) void startup_diag_fault_from_exception(
    const uint32_t *stacked_frame, uint32_t exc_return, uint32_t reason);
#else
#define startup_diag_mark(stage) ((void)(stage))
#define startup_diag_note(reason) ((void)(reason))
#endif

#endif
