/** * @file pid.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief PID data structures and method declarations * @version 0.1 * @date 2023-07-12 * * @copyright Copyright (c) 2023 * */

#ifndef _PID_H
#define _PID_H

#include <stdint.h>

/** * @brief PID controller structure * */
typedef struct {
	float set_point; /**< @brief setpoint */
	float kp;        /**< @brief proportional gain */
	float ki;        /**< @brief integral gain */
	float kd;        /**< @brief derivative gain */
	
	float previous_0_err; /**< @brief previous error */
	float previous_1_err; /**< @brief error from two updates ago */
	
	float output; /**< @brief PID output */
}PID_ControllerTypeDef;



/** * @brief Update PID control * @param self PID controller pointer * @param actual current measured value * @param time since the previous update * @retval None. */
void pid_controller_update(PID_ControllerTypeDef *self, float actual, float time_delta);



/** * @brief Initialize PID controller * @param self PID controller pointer to initialize * @param kp proportional gain * @param ki integral gain * @param kd derivative gain * @retval None. */
void pid_controller_init(PID_ControllerTypeDef *self, float kp, float ki, float kd);

#endif
