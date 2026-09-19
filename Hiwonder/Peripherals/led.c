/** * @file led.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent LED blink control * @version 0.1 * @date 2023-05-13 * * @copyright Copyright (c) 2023 * */

#include "led.h"

void led_task_handler(LEDObjectTypeDef *self, uint32_t period)
{
    /* Try to dequeue new control data; on success, reset the state machine and start a new control cycle */
    if(self->get_ctrl_block(self, &self->ctrl_structure) == 0) {
        self->stage = LED_STAGE_START_NEW_CYCLE;
    }
    /* State-machine handling */
    switch(self->stage) {
        case LED_STAGE_START_NEW_CYCLE: {
            if(self->ctrl_structure.ticks_on > 0) {
                self->set_pin(self, 1);
                if(self->ctrl_structure.ticks_off > 0) { /* Nonzero off-time means blink; otherwise remain continuously on */
                    self->ticks_count = 0;
                    self->stage = LED_STAGE_WATTING_OFF; /* Wait for LED on-time to end */
                }else{
					self->stage = LED_STAGE_IDLE; /* Continuous-on mode; enter idle */
				}
            } else { /* On-time of 0 means continuously off */
                self->set_pin(self, 0);
				self->stage = LED_STAGE_IDLE; /* Continuous-off mode; enter idle */
            }
            break;
        }
        case LED_STAGE_WATTING_OFF: {
            self->ticks_count += period;
            if(self->ticks_count >= self->ctrl_structure.ticks_on) { /* LED on-time has ended */
                self->set_pin(self, 0);
                self->stage = LED_STAGE_WATTING_PERIOD_END;
            }
            break;
        }
        case LED_STAGE_WATTING_PERIOD_END: { /* Wait for period to end */
            self->ticks_count += period;
            if(self->ticks_count >= (self->ctrl_structure.ticks_off + self->ctrl_structure.ticks_on)) {
				 self->ticks_count -= (self->ctrl_structure.ticks_off + self->ctrl_structure.ticks_on);
                if(self->ctrl_structure.repeat == 1) { /* When one repeat remains, this control operation can finish */
                    self->set_pin(self, 0);
                    self->stage = LED_STAGE_IDLE;  /* Repeat count exhausted; enter idle */
                } else {
                    self->set_pin(self, 1);
                    self->ctrl_structure.repeat = self->ctrl_structure.repeat == 0 ? 0 : self->ctrl_structure.repeat - 1;
                    self->stage = LED_STAGE_WATTING_OFF;
                }
            }
            break;
        }
        case LED_STAGE_IDLE: {
            break;
        }
        default:
            break;
    }
}

int led_on(LEDObjectTypeDef *self)
{
    LEDCtrlTypeDef ctrl_structure = {
        .ticks_on = 1,
        .ticks_off = 0,
        .repeat = 0,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}

int led_off(LEDObjectTypeDef *self)
{
    LEDCtrlTypeDef ctrl_structure = {
        .ticks_on = 0,
        .ticks_off = 0,
        .repeat = 0,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}

int led_flash(LEDObjectTypeDef *self, uint32_t ticks_on, uint32_t ticks_off, uint32_t repeat)
{
    LEDCtrlTypeDef ctrl_structure = {
        .ticks_on = ticks_on,
        .ticks_off = ticks_off,
        .repeat = repeat,
    };
    return self->put_ctrl_block(self, &ctrl_structure);
}


void led_object_init(LEDObjectTypeDef *self)
{
    self->stage = LED_STAGE_IDLE;
}


