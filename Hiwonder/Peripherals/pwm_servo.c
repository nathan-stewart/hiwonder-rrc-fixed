/** * @file pwm_servo.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent PWM-servo driver code * @version 0.1 * @date 2023-05-07 * * @copyright Copyright (c) 2023 * */

#include "pwm_servo.h"
#include <string.h>

void pwm_servo_duty_compare(PWMServoObjectTypeDef *self)   //Pulse-width change comparison and speed control
{
    // Recalculate servo control parameters for the new target
    if(self->duty_changed) {
        self->duty_changed = false;
        self->inc_times = self->duration / 20; // Compute required number of increments
        if(self->target_duty > self->current_duty) { /* Compute total position change */
            self->duty_inc = (float)(-(self->target_duty - self->current_duty));
        } else {
            self->duty_inc = (float)(self->current_duty - self->target_duty);
        }
        self->duty_inc /= (float)self->inc_times; /* Compute position increment per control period */
        self->is_running = true;  // Servo movement starts
    }
		
		// The servo must move to reach the new position
    if(self->is_running) {
        --self->inc_times;
        if(self->inc_times == 0) {
            self->current_duty = self->target_duty;   //On the final increment, assign the target directly to the current value to guarantee the final position
            self->is_running = false; //Target position reached; stop servo movement
        } else {
            self->current_duty = self->target_duty + (int)(self->duty_inc * self->inc_times);
        }
    }
    self->duty_raw = self->current_duty + self->offset; // Apply the servo offset to the commanded position
}

void pwm_servo_set_position (PWMServoObjectTypeDef *self, uint32_t duty, uint32_t duration)
{
    duration = duration < 20 ? 20 : (duration > 30000 ? 30000 : duration); /* Clamp minimum/maximum movement time */
	duty = duty > 2500 ? 2500 : (duty < 500 ? 500 : duty); /* Clamp maximum/minimum pulse width */
    self->target_duty = duty;
    self->duration = duration;
    self->duty_changed = true; /* Mark target position as changed so pwm_servo_duty_compare computes new motion parameters */
}

void pwm_servo_set_offset(PWMServoObjectTypeDef *self, int offset)
{
    offset = offset < -100 ? -100 : (offset > 100 ? 100 : offset); /* Clamp the minimum/maximum offset. Limits vary by servo, but 100 is a reasonable choice*/
    self->offset = offset;
}

void pwm_servo_object_init(PWMServoObjectTypeDef *obj)
{
    memset(obj, 0, sizeof(PWMServoObjectTypeDef));
    obj->current_duty = 1500; /* Default position */
    obj->duty_raw = 1500;     /* Default actual pulse width */
}
