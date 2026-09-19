/** * @file pwm_servo.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief ST7735 display driver * @version 0.1 * @date 2023-05-05 * * @copyright Copyright (c) 2023 * */

#ifndef __PWM_SERVO_H_
#define __PWM_SERVO_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct PWMServoObject  PWMServoObjectTypeDef;

/** * @brief PWM-servo object structure */
struct PWMServoObject {
    int id;     /**< @brief servo ID */
    int offset; /**< @brief servo offset */
    int target_duty;  /**< @brief target pulse width */
    int current_duty; /**< @brief current pulse width */
    int duty_raw;     /**< @brief Hardware pulse width ultimately written to the timer; includes offset, i.e. current_duty + offset */

    /* Variables required for speed control */
    uint32_t duration;    /**< @brief Time for the servo to move from the current angle to the target angle; controls speed, in ms */
    float duty_inc; /**< @brief Pulse-width increment per position update */
    int  inc_times; /**< @brief Number of increments required */
    bool is_running;  /**< @brief Whether the servo is moving */
    bool duty_changed; /**< @brief Whether pulse width changed */

    /* Externally provided hardware-abstraction interface */
    void (*write_pin)(uint32_t new_state); /* Set GPIO level */
};

/** * @brief Initialize servo object * @param object Pointer to servo object to initialize * @retval None.
*/
void pwm_servo_object_init(PWMServoObjectTypeDef *object);

/** * @brief Servo pulse-width control * @detials Compute pulse-width changes and the pulse width required for the current speed; call every 50 ms * @param self Pointer to servo object to control * @retval None.
*/
void pwm_servo_duty_compare(PWMServoObjectTypeDef *self);

/** * @brief Set servo angle * @detials Sets the servo angle by updating internal servo-object variables; hardware movement does not occur immediately. pwm_servo_duty_compare computes and performs the actual control * @param self Pointer to servo object to control * @param new servo pulse width, integer from 500 to 2500 * @param None.
*/
void pwm_servo_set_position (PWMServoObjectTypeDef *self, uint32_t duty, uint32_t duration);


/** * @brief Set servo offset * @param self Pointer to servo object to control * @param new servo offset * @param None.
*/
void pwm_servo_set_offset(PWMServoObjectTypeDef *self, int offset);

#endif

