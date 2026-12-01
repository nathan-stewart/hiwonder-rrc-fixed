/** * @file buzzer.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware- and OS-independent buzzer control * @version 0.1 * @date 2023-05-18 * * @copyright Copyright (c) 2023 * */
#include "buzzer.h"

#define DISTRESS_FREQUENCY_HZ 2500u
#define DISTRESS_CALL_DURATION_MS 2360u

static uint32_t distress_interval_ms(uint64_t elapsed_ms)
{
    if(elapsed_ms < 60000u) return 30000u;
    if(elapsed_ms < 180000u) return 20000u;
    if(elapsed_ms < 300000u) return 15000u;
    return 10000u;
}

void buzzer_distress_activate(BuzzerObjectTypeDef *self)
{
    if(self == 0 || self->distress_active || self->distress_terminated) return;
    self->distress_active = 1u;
    self->distress_elapsed_ms = 0u;
    self->distress_call_start_ms = 0u;
    self->distress_next_call_ms = 30000u;
    self->distress_call_started = 1u;
    self->distress_phase = 1u;
    self->set_pwm(self, DISTRESS_FREQUENCY_HZ);
}

void buzzer_distress_stop(BuzzerObjectTypeDef *self)
{
    if(self == 0 || !self->distress_active) return;
    self->distress_active = 0u;
    self->distress_terminated = 1u;
    self->distress_call_started = 0u;
    self->set_pwm(self, 0u);
}

uint8_t buzzer_distress_is_active(const BuzzerObjectTypeDef *self)
{
    return self != 0 && self->distress_active;
}

static void buzzer_distress_tick(BuzzerObjectTypeDef *self, uint32_t period)
{
    self->distress_elapsed_ms += period;
    if(!self->distress_call_started) {
        if(self->distress_elapsed_ms < self->distress_next_call_ms) return;
        self->set_pwm(self, DISTRESS_FREQUENCY_HZ);
        self->distress_call_started = 1u;
        self->distress_call_start_ms = self->distress_elapsed_ms;
        self->distress_phase = 1u;
    }
    uint64_t call_ms = self->distress_elapsed_ms - self->distress_call_start_ms;
    if(call_ms >= DISTRESS_CALL_DURATION_MS) {
        self->set_pwm(self, 0u);
        self->distress_call_started = 0u;
        self->distress_next_call_ms = self->distress_call_start_ms +
            distress_interval_ms(self->distress_call_start_ms);
        return;
    }
    uint8_t phase = call_ms < 60u || (call_ms >= 120u && call_ms < 180u) ||
                    (call_ms >= 240u && call_ms < 300u) || call_ms >= 360u;
    if(phase != self->distress_phase) {
        self->set_pwm(self, phase ? DISTRESS_FREQUENCY_HZ : 0u);
        self->distress_phase = phase;
    }
}

void buzzer_task_handler(BuzzerObjectTypeDef *self, uint32_t period)
{
    if(self->distress_terminated) {
        self->set_pwm(self, 0u);
        return;
    }
    if(self->distress_active) {
        buzzer_distress_tick(self, period);
        return;
    }
    /* Try to dequeue new control data; on success, reset the state machine and start a new control cycle */
    if(self->get_ctrl_block(self, &self->ctrl_structure) == 0) {
        self->stage = BUZZER_STAGE_START_NEW_CYCLE;
    }
    /* State-machine handling */
    switch(self->stage) {
        case BUZZER_STAGE_START_NEW_CYCLE: {
            if(self->ctrl_structure.ticks_on > 0 && self->ctrl_structure.freq > 0) {
                self->set_pwm(self, self->ctrl_structure.freq); /* Sound buzzer */
                if(self->ctrl_structure.ticks_off > 0) {/* Nonzero silent-time means beep; otherwise sound continuously */
                    self->ticks_count = 0;
                    self->stage = BUZZER_STAGE_WATTING_OFF; /* Wait for buzzer on-time to end */
                }else{
					self->stage = BUZZER_STAGE_IDLE; /* Continuous-on mode; enter idle */
				}
            } else { /* On-time of 0 means mute */
                self->set_pwm(self, 0);
				self->stage = BUZZER_STAGE_IDLE;  /* Continuous-silent mode; enter idle */
            }
            break;
        }
        case BUZZER_STAGE_WATTING_OFF: {
            self->ticks_count += period;
            if(self->ticks_count >= self->ctrl_structure.ticks_on) { /* Buzzer on-time has ended */
                self->set_pwm(self, 0);
                self->stage = BUZZER_STAGE_WATTING_PERIOD_END;
            }
            break;
        }
        case BUZZER_STAGE_WATTING_PERIOD_END: { /* Wait for period to end */
            self->ticks_count += period;
            if(self->ticks_count >= (self->ctrl_structure.ticks_off + self->ctrl_structure.ticks_on)) {
                self->ticks_count -= (self->ctrl_structure.ticks_off + self->ctrl_structure.ticks_on);
                if(self->ctrl_structure.repeat == 1) { /* When one repeat remains, this control operation can finish */
                    self->set_pwm(self, 0);
                    self->stage = BUZZER_STAGE_IDLE;
                } else {
                    self->set_pwm(self, self->ctrl_structure.freq);
                    self->ctrl_structure.repeat = self->ctrl_structure.repeat == 0 ? 0 : self->ctrl_structure.repeat - 1;
                    self->stage = BUZZER_STAGE_WATTING_OFF;
                }
            }
            break;
        }
        case BUZZER_STAGE_IDLE: {
            break;
        }
        default:
            break;
    }
}


int buzzer_on( BuzzerObjectTypeDef *self, uint32_t freq)
{
    BuzzerCtrlTypeDef ctrl_structure = {
        .freq = freq,
        .ticks_on = 1,  
        .ticks_off = 0, /* Silent-time 0 means continuous tone */
        .repeat = 0,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}

int buzzer_off(BuzzerObjectTypeDef *self)
{
    BuzzerCtrlTypeDef ctrl_structure = {
        .freq = 0,
        .ticks_on = 0, /* On-time 0 means mute */
        .ticks_off = 0,
        .repeat = 0,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}

int buzzer_didi(BuzzerObjectTypeDef *self, uint32_t freq, uint32_t ticks_on, uint32_t ticks_off, uint32_t repeat)
{
    BuzzerCtrlTypeDef ctrl_structure = {
        .freq = freq,
        .ticks_on = ticks_on,
        .ticks_off = ticks_off,
        .repeat = repeat,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}


void buzzer_object_init(BuzzerObjectTypeDef *self)
{
    self->stage = BUZZER_STAGE_IDLE;
    self->distress_active = 0u;
    self->distress_terminated = 0u;
    self->distress_elapsed_ms = 0u;
    self->distress_call_start_ms = 0u;
    self->distress_next_call_ms = 0u;
    self->distress_call_started = 0u;
    self->distress_phase = 0u;
}

