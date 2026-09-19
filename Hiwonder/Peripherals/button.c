/** * @file button.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent button detection * @version 0.1 * @date 2023-05-08 * * @copyright Copyright (c) 2023 * */
#include "button.h"


void button_task_handler(ButtonObjectTypeDef *self, uint32_t period)
{
    self->ticks_count += period;

    uint32_t pin = self->read_pin(self);
    if(pin != self->last_pin_raw)  { /* If two consecutive raw GPIO states differ, consider the button unstable; save the new raw state and return */
        self->last_pin_raw = pin;
        return;
    }
	
	/* Button state did not change, so the state machine does not transition; return immediately */
    if(self->last_pin_filtered == self->last_pin_raw && self->stage != BUTTON_STAGE_PRESS && self->stage != BUTTON_STAGE_LONGPRESS) { 
        return;
    }

    self->last_pin_filtered = self->last_pin_raw; /* Save the new button state */
    switch(self->stage) {
        case BUTTON_STAGE_NORMAL: {
            if(self->last_pin_filtered) {
                self->event_callback(self, BUTTON_EVENT_PRESSED); /* Emit button-pressed event */
                if(self->ticks_count < self->combin_th && self->combin_counter > 0) { /* Multi-click handling is active only when the click counter is nonzero */
                    self->combin_counter += 1;
                    if(self->combin_counter == 2) {  /* Double-click callback */
                        self->event_callback(self, BUTTON_EVENT_DOUBLE_CLICK);
                    }
                    if(self->combin_counter == 3) {  /* Triple-click callback */
                        self->event_callback(self, BUTTON_EVENT_TRIPLE_CLICK);
                    }
                }
                self->ticks_count = 0;
                self->stage = BUTTON_STAGE_PRESS;
            } else {
                if(self->ticks_count > self->combin_th && self->combin_counter != 0) {
                    self->combin_counter = 0;
                    self->ticks_count = 0;
                }
            }
            break;
		}
        case BUTTON_STAGE_PRESS: {
            if(self->last_pin_filtered) {
                if(self->ticks_count > self->lp_th) { /* Long-press threshold exceeded */
                    self->event_callback(self, BUTTON_EVENT_LONGPRESS); /* Emit long-press event */
                    self->ticks_count = 0;
                    self->stage = BUTTON_STAGE_LONGPRESS; /* Enter long-press state */
                }
            } else { /* Button released */
                self->event_callback(self, BUTTON_EVENT_RELEASE_FROM_SP); /* Emit short-press-release event */
                self->event_callback(self, BUTTON_EVENT_CLICK);  /* Emit click event */
                self->combin_counter = self->combin_counter == 0 ? 1 : self->combin_counter; /* Multi-click handling is active only when the click counter is nonzero */
                self->stage = BUTTON_STAGE_NORMAL;
            }
            break;
		}
        case BUTTON_STAGE_LONGPRESS: {
            if(self->last_pin_filtered) {
                if(self->ticks_count > self->repeat_th)  {
                    self->event_callback(self, BUTTON_EVENT_LONGPRESS_REPEAT); /* Emit long-press-repeat event */
                    self->ticks_count = 0; /* Restart timing for the next repeat event */
                }
            } else { /* Button released */
                self->event_callback(self, BUTTON_EVENT_RELEASE_FROM_LP);  /* Emit long-press-release event */
                self->combin_counter = 0;                /* Long presses cannot be part of a multi-click; a zero click counter disables multi-click counting */
                self->ticks_count = self->combin_th + 1; /* Long presses cannot be part of a multi-click; force the multi-click timer to expire */
                self->stage = BUTTON_STAGE_NORMAL;
            }
            break;
		}
    }
}


void button_register_callback(ButtonObjectTypeDef *self, ButtonEventCallbackFuncTypeDef callback)
{
    if(NULL == callback) {
        return;
    }
    self->event_callback = callback;
}

void button_defalut_event_callback(ButtonObjectTypeDef *self,  ButtonEventIDEnum event)
{
}

void button_object_init(ButtonObjectTypeDef *self)
{
    self->stage = BUTTON_STAGE_NORMAL;
    self->last_pin_raw = 0;
	self->last_pin_filtered = 0;
    self->combin_counter = 0;
    self->ticks_count = 0;

    /* config */
    self->combin_th = 400; 
    self->lp_th = 2000;  
    self->repeat_th = 500;
    self->event_callback = button_defalut_event_callback;
}

