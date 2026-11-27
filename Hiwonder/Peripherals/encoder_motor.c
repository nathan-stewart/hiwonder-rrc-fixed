/** * @file encoder_motor.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent encoder-motor code * @version 0.1 * @date 2023-07-12 * * @copyright Copyright (c) 2023 * */


#include "encoder_motor.h"
#include <math.h>

/** * @brief Update encoder-motor speed measurement * @detials * @param self encoder-motor object pointer * @param period Time since previous update (update period), in seconds * @param counter current encoder count * @retval None.
*/
void encoder_update(EncoderMotorObjectTypeDef *self, float period, int64_t counter)
{
    counter = counter + self->overflow_num * self->ticks_overflow; /* Total count; 60000 depends on the configured timer overflow value */
    int delta_count = counter - self->counter;
    self->counter = counter; /* Store new count value */
    self->tps = (float)delta_count / period * 0.9f + self->tps * 0.1f; /* Compute pulse frequency */
    self->rps = self->tps / self->ticks_per_circle; /* Compute speed in rps */
}

/** * @brief Encoder-motor speed-control task * @detials Encoder-motor speed PID task; must be called periodically to update PID control * @param self encoder-motor object pointer * @param period Time since previous update (update period), in seconds * @retval None.
*/
void encoder_motor_control(EncoderMotorObjectTypeDef *self, float period)
{
    float pulse = 0;

    /* STOP is a controller-disabled state: keep PWM at 0 regardless of encoder feedback. */
    if(!self->control_enabled) {
        self->set_pulse(self, 0);
        self->current_pulse = 0;
        self->applied_pulse = 0;
        return;
    }

    /* * Zero speed is still normal closed-loop control, but once the motor is near standstill, * The accumulated PWM state must be cleared. The original implementation could leave it unchanged after PID output returned to 0, * leaving current_pulse nonzero and causing the motor to continue turning after a 0-rps command. */
    if(fabsf(self->pid_controller.set_point) < 0.0001f && fabsf(self->rps) < 0.02f) {
        self->pid_controller.previous_0_err = 0;
        self->pid_controller.previous_1_err = 0;
        self->pid_controller.output = 0;
        self->current_pulse = 0;
        self->applied_pulse = 0;
        self->set_pulse(self, 0);
        return;
    }

    pid_controller_update(&self->pid_controller, self->rps, period);   /* Update PID controller */
    pulse = self->current_pulse + self->pid_controller.output; /* Compute new PWM value */

    /* Clamp the PWM output according to timer configuration; in this example timer duty cycle 0-100 corresponds to command 0-1000 */
    pulse = pulse > 1000 ?  1000 : pulse;
    pulse = pulse < -1000 ? -1000 : pulse;
    self->applied_pulse = pulse > -250 && pulse < 250 ? 0 : (int)pulse;
    self->set_pulse(self, self->applied_pulse); /* Set the new PWM value and enforce a minimum magnitude; too little PWM only makes the motor buzz without moving */
    self->current_pulse = pulse; /* Record new PWM value */
}


/** * @brief Set encoder-motor PID target speed * @param self self encoder-motor object pointer * @param rps Target speed in revolutions per second * @retval None. */
void encoder_motor_set_speed(EncoderMotorObjectTypeDef *self, float rps)
{
    rps = rps > self->rps_limit ? self->rps_limit : (rps < -self->rps_limit ? -self->rps_limit : rps); /* Clamp speed */
    self->control_enabled = 1;
    self->pid_controller.set_point = rps; /* Set PID controller target */
}

void encoder_motor_stop(EncoderMotorObjectTypeDef *self)
{
    self->control_enabled = 0;
    self->pid_controller.set_point = 0;
    self->pid_controller.previous_0_err = 0;
    self->pid_controller.previous_1_err = 0;
    self->pid_controller.output = 0;
    self->current_pulse = 0;
    self->applied_pulse = 0;
    if(self->set_pulse != NULL) {
        self->set_pulse(self, 0);
    }
}


/** * @breif Initialize encoder-motor object * @param self encoder-motor object pointer * @retval None.
*/
void encoder_motor_object_init(EncoderMotorObjectTypeDef *self)
{
    self->counter = 0;
    self->overflow_num = 0;
    self->tps = 0;
    self->rps = 0;
    self->current_pulse = 0;
    self->applied_pulse = 0;
    self->control_enabled = 1;
    self->ticks_overflow = 0;
    self->ticks_per_circle = 9999; /* Encoder counts per output-shaft revolution; set according to the actual motor */
    pid_controller_init(&self->pid_controller, 0, 0, 0);
}

