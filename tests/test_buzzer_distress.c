#include "buzzer.h"

#include <assert.h>
#include <stdint.h>

static uint32_t last_frequency;
static uint32_t changes;

static void fake_pwm(BuzzerObjectTypeDef *self, uint32_t frequency)
{
    (void)self;
    last_frequency = frequency;
    ++changes;
}

static int empty_queue(BuzzerObjectTypeDef *self, BuzzerCtrlTypeDef *ctrl)
{
    (void)self;
    (void)ctrl;
    return -1;
}

static int full_queue(BuzzerObjectTypeDef *self, BuzzerCtrlTypeDef *ctrl)
{
    (void)self;
    (void)ctrl;
    return 0;
}

static void advance_to(BuzzerObjectTypeDef *buzzer, uint64_t elapsed_ms)
{
    while(buzzer->distress_elapsed_ms + 30u <= elapsed_ms) {
        buzzer_task_handler(buzzer, 30u);
    }
    assert(buzzer->distress_elapsed_ms == elapsed_ms);
}

int main(void)
{
    BuzzerObjectTypeDef buzzer = {0};
    buzzer_object_init(&buzzer);
    buzzer.set_pwm = fake_pwm;
    buzzer.get_ctrl_block = empty_queue;
    buzzer.put_ctrl_block = full_queue;

    buzzer_distress_activate(&buzzer);
    assert(last_frequency == 2500u);
    uint32_t change_count = changes;
    buzzer_distress_activate(&buzzer); /* repeated activation is a no-op */
    assert(changes == change_count);

    buzzer_task_handler(&buzzer, 30u);
    assert(last_frequency == 2500u);
    buzzer_task_handler(&buzzer, 30u);
    assert(last_frequency == 0u); /* first 60 ms pulse ended */
    buzzer_task_handler(&buzzer, 60u);
    assert(last_frequency == 2500u); /* second pulse */
    buzzer_task_handler(&buzzer, 60u);
    assert(last_frequency == 0u);
    buzzer_task_handler(&buzzer, 60u);
    assert(last_frequency == 2500u); /* third pulse */
    buzzer_task_handler(&buzzer, 60u);
    assert(last_frequency == 0u);
    buzzer_task_handler(&buzzer, 60u);
    assert(last_frequency == 2500u); /* sustained call tone begins at 360 ms */

    /* A normal queued buzzer command cannot replace the distress waveform. */
    buzzer_task_handler(&buzzer, 3000u);
    assert(last_frequency == 0u); /* call ended after task-period quantization */
    buzzer_task_handler(&buzzer, 3000u);
    assert(last_frequency == 0u);
    buzzer_task_handler(&buzzer, 24000u);
    assert(last_frequency == 2500u); /* next call starts at 30 s */

    /* The 64-bit elapsed scheduler remains monotonic across a uint32 wrap. */
    buzzer.distress_elapsed_ms = UINT32_MAX - 15u;
    buzzer.distress_call_start_ms = buzzer.distress_elapsed_ms - 2360u;
    buzzer.distress_call_started = 1u;
    buzzer.distress_phase = 1u;
    buzzer_task_handler(&buzzer, 30u);
    assert(buzzer.distress_elapsed_ms == (uint64_t)UINT32_MAX + 15u);
    assert(last_frequency == 0u);

    /* Escalation is start-to-start and never relaxes after a boundary. */
    buzzer_object_init(&buzzer);
    buzzer.set_pwm = fake_pwm;
    buzzer.get_ctrl_block = empty_queue;
    buzzer.put_ctrl_block = full_queue;
    buzzer_distress_activate(&buzzer);
    advance_to(&buzzer, 30000u);
    assert(buzzer.distress_call_start_ms == 30000u);
    advance_to(&buzzer, 60000u);
    assert(buzzer.distress_call_start_ms == 60000u);
    advance_to(&buzzer, 80010u);
    assert(buzzer.distress_call_start_ms == 80010u);
    advance_to(&buzzer, 180060u);
    assert(buzzer.distress_call_start_ms == 180060u);
    advance_to(&buzzer, 195060u);
    assert(buzzer.distress_call_start_ms == 195060u);
    advance_to(&buzzer, 300060u);
    assert(buzzer.distress_call_start_ms == 300060u);
    advance_to(&buzzer, 310080u);
    assert(buzzer.distress_call_start_ms == 310080u);

    buzzer_distress_stop(&buzzer);
    assert(!buzzer_distress_is_active(&buzzer));
    buzzer_task_handler(&buzzer, 30u);
    assert(last_frequency == 0u);
    buzzer_distress_activate(&buzzer);
    assert(!buzzer_distress_is_active(&buzzer));
    return 0;
}
