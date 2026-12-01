#include "startup_diagnostics.h"

#ifdef STARTUP_DIAGNOSTICS
#include "main.h"

#define STARTUP_DIAG_MAGIC 0x53544152u
#define STARTUP_DIAG_ON_MS 45u
#define STARTUP_DIAG_OFF_MS 75u
#define STARTUP_DIAG_GAP_MS 350u
#define STARTUP_DIAG_FAULT_GAP_MS 900u

volatile StartupDiagFaultRecord startup_diag_fault_record
    __attribute__((section(".noinit")));
volatile uint32_t startup_diag_last_stage;
static volatile uint8_t startup_diag_stage_lock;

static void startup_diag_gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;
    GPIOD->MODER = (GPIOD->MODER & ~(3u << 20)) | (1u << 20);
    GPIOD->OTYPER &= ~(1u << 10);
    GPIOD->PUPDR &= ~(3u << 20);
    GPIOD->BSRR = (1u << 26); /* PD10 high is LED off. */
}

static void startup_diag_led(uint8_t on)
{
    GPIOD->BSRR = on ? (1u << 26) : (1u << 10);
}

static void startup_diag_delay_ms(uint32_t milliseconds)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t cycles_per_ms = SystemCoreClock / 1000u;
    if(cycles_per_ms == 0u) cycles_per_ms = 16000u;
    uint32_t duration = cycles_per_ms * milliseconds;
    uint32_t start = DWT->CYCCNT;
    while((uint32_t)(DWT->CYCCNT - start) < duration) {
        __NOP();
    }
}

static void startup_diag_pulse_group(uint32_t pulses)
{
    for(uint32_t i = 0; i < pulses; ++i) {
        startup_diag_led(1u);
        startup_diag_delay_ms(STARTUP_DIAG_ON_MS);
        startup_diag_led(0u);
        startup_diag_delay_ms(STARTUP_DIAG_OFF_MS);
    }
}

void startup_diag_mark(uint32_t stage)
{
    for(;;) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if(!startup_diag_stage_lock) {
            startup_diag_stage_lock = 1u;
            __set_PRIMASK(primask);
            break;
        }
        __set_PRIMASK(primask);
    }
    startup_diag_gpio_init();
    startup_diag_last_stage = stage;
    startup_diag_pulse_group(stage);
    startup_diag_delay_ms(STARTUP_DIAG_GAP_MS);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    startup_diag_stage_lock = 0u;
    __set_PRIMASK(primask);
}

static void startup_diag_record(uint32_t reason, const uint32_t *frame,
                                uint32_t exc_return)
{
    const uint32_t *core_frame = frame;
    if(frame != 0 && (exc_return & (1u << 4)) == 0u) {
        core_frame += 18u; /* Skip the extended floating-point exception frame. */
    }
    startup_diag_fault_record.magic = STARTUP_DIAG_MAGIC;
    startup_diag_fault_record.reason = reason;
    startup_diag_fault_record.last_stage = startup_diag_last_stage;
    startup_diag_fault_record.exc_return = exc_return;
    startup_diag_fault_record.stacked_sp = (uint32_t)(uintptr_t)frame;
    startup_diag_fault_record.cfsr = SCB->CFSR;
    startup_diag_fault_record.hfsr = SCB->HFSR;
    startup_diag_fault_record.dfsr = SCB->DFSR;
    startup_diag_fault_record.mmfar = SCB->MMFAR;
    startup_diag_fault_record.bfar = SCB->BFAR;
    startup_diag_fault_record.afsr = SCB->AFSR;
    if(core_frame != 0 && (uintptr_t)core_frame >= 0x20000000u &&
       (uintptr_t)core_frame <= 0x2001FFE0u) {
        startup_diag_fault_record.r0 = core_frame[0];
        startup_diag_fault_record.r1 = core_frame[1];
        startup_diag_fault_record.r2 = core_frame[2];
        startup_diag_fault_record.r3 = core_frame[3];
        startup_diag_fault_record.r12 = core_frame[4];
        startup_diag_fault_record.lr = core_frame[5];
        startup_diag_fault_record.pc = core_frame[6];
        startup_diag_fault_record.xpsr = core_frame[7];
    }
    __DSB();
}

static void startup_diag_fault_loop(uint32_t reason)
{
    startup_diag_gpio_init();
    uint32_t pulses = (reason >= STARTUP_FAULT_ERROR_HANDLER &&
                       reason <= STARTUP_FAULT_KERNEL_START) ? reason : 10u;
    for(;;) {
        startup_diag_pulse_group(pulses);
        startup_diag_delay_ms(STARTUP_DIAG_FAULT_GAP_MS);
    }
}

void startup_diag_fault(uint32_t reason)
{
    startup_diag_record(reason, 0, 0u);
    startup_diag_fault_loop(reason);
}

void startup_diag_fault_from_exception(const uint32_t *stacked_frame,
                                       uint32_t exc_return, uint32_t reason)
{
    startup_diag_record(reason, stacked_frame, exc_return);
    startup_diag_fault_loop(reason);
}
#endif
