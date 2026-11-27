/** * @file encoder_motor.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Encoder-motor control header * @version 0.1 * @date 2023-05-12 * * @copyright Copyright (c) 2023 * */

#ifndef __ENCODER_MOTOR_H_
#define __ENCODER_MOTOR_H_

#include <stdint.h>
#include "pid.h"

typedef struct EncoderMotorObject EncoderMotorObjectTypeDef;

/** * @brief Encoder-motor object structure
*/
struct EncoderMotorObject{
    int64_t counter;        /**< @brief Total count; 64 bits is assumed not to overflow */
    int64_t overflow_num;   /**< @brief overflow count */
    int32_t ticks_overflow; /**< @brief counter overflow value */
    float tps;              /**< @brief ticks per second counter frequency */
    float rps;              /**< @brief revolutions per second output-shaft speed in revolutions per second */
    int current_pulse;      /**< @brief Current PWM output; sign selects direction */
    int applied_pulse;      /**< @brief Last signed pulse passed to the hardware callback */
    uint8_t control_enabled; /**< @brief Closed-loop speed-control enable; STOP clears this flag. */
    PID_ControllerTypeDef pid_controller; /**< @brief PID controller */

    /** Portable hardware interface **/
    int32_t ticks_per_circle; /**< @brief Encoder counts per output-shaft revolution; set according to the actual motor */
	float rps_limit;  /**< @brief Motor speed limit; normally set slightly below the speed at 100% PWM duty so the PID controller retains control authority */
    /** * @brief Set motor speed, -1000 to 1000 * @param self encoder-motor object * @param pulse new PWM value, -1000 to 1000, corresponding to 0-100% speed in either direction * @retval None. */
    void (*set_pulse)(EncoderMotorObjectTypeDef *self, int pulse);
};


/** * @breif Initialize encoder-motor object * @param self encoder-motor object pointer * @retval None.
*/
void encoder_motor_object_init(EncoderMotorObjectTypeDef *self);


/** * @brief Update encoder-motor speed measurement * @detials * @param self encoder-motor object * @param period Time since previous call, in seconds * @param counter current encoder count * @retval None.
*/
void encoder_update(EncoderMotorObjectTypeDef *self, float period, int64_t new_counter);


/** * @brief Encoder-motor speed-control task * @detials Encoder-motor speed PID task; must be called periodically to update PID control * @param self encoder-motor object * @param period Time since previous update (update period), in seconds * @retval None.
*/
void encoder_motor_control(EncoderMotorObjectTypeDef *self, float period);


/** * @brief Set encoder-motor PID target speed * @param rps Target speed in revolutions per second * @retval None.
*/
void encoder_motor_set_speed(EncoderMotorObjectTypeDef *self, float rps);

/** * @brief Immediately stop the motor and disable closed-loop speed output. * @details Unlike setting the speed target to 0, this function immediately clears PWM and resets PID history. * The next encoder_motor_set_speed() call re-enables closed-loop speed control. * @param self encoder-motor object pointer * @retval None. */
void encoder_motor_stop(EncoderMotorObjectTypeDef *self);

#endif

