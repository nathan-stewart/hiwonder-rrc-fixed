/** * @file buzzer.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware- and OS-independent buzzer control function/data-structure declarations * @version 0.1 * @date 2023-05-18 * * @copyright Copyright (c) 2023 * */

#ifndef __BUZZER_H_
#define __BUZZER_H_

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    BUZZER_STAGE_START_NEW_CYCLE,
    BUZZER_STAGE_WATTING_OFF,
    BUZZER_STAGE_WATTING_PERIOD_END,
    BUZZER_STAGE_IDLE,
} BuzzerStageEnum;


/**
  *@defgroup Buzzer Buzzer
  * @{
*/


/** * @brief Buzzer control parameter structure *
*/
typedef struct {
    uint16_t freq;      /**< @brief buzzer frequency */
    uint32_t ticks_on;  /**< @brief Buzzer on-time within each period, ms */
    uint32_t ticks_off; /**< @brief Buzzer silent-time within each period, ms */
    uint16_t repeat;    /**< @brief Buzzer beep repeat count */
} BuzzerCtrlTypeDef;


/** * @brief Buzzer object structure *
*/
typedef struct BuzzerObject BuzzerObjectTypeDef;
struct BuzzerObject {
	uint32_t id;

    BuzzerStageEnum stage;   /**< @brief Current buzzer-control state-machine state */
    uint32_t ticks_count;    /**< @brief Millisecond counter used to advance the state machine */
    uint8_t distress_active;
    uint8_t distress_terminated;
    uint64_t distress_elapsed_ms;
    uint64_t distress_call_start_ms;
    uint64_t distress_next_call_ms;
    uint8_t distress_call_started;
    uint8_t distress_phase;
    BuzzerCtrlTypeDef ctrl_structure; /**< @brief Buzzer control parameters */

    // Porting interface
    /** * @brief Dequeue a control block * @attention This function must be nonblocking * @param [out] p pointer to memory for dequeued data * @retval 0 success * @retval !=0 failure */
    int (*get_ctrl_block)(BuzzerObjectTypeDef *self, BuzzerCtrlTypeDef *p);
    /** * @brief Enqueue a control block * @param p pointer to control block to enqueue * @retval 0 success * @retval !=0 failure */
    int (*put_ctrl_block)(BuzzerObjectTypeDef *self, BuzzerCtrlTypeDef *p);

    /** * @brief Set the toggle frequency of the buzzer GPIO * @param freq new toggle frequency * @retval None. */
    void (*set_pwm)(BuzzerObjectTypeDef *self, uint32_t freq);
};

/** * @brief Initialize a BuzzerObjectTypeDef instance with default values * @param self pointer to object to initialize * @retval None.
*/
void buzzer_object_init(BuzzerObjectTypeDef *self);

/** * @brief Buzzer task handler * @attention Call this function periodically to process buzzer operation * @param self Buzzer object pointer * @param period Milliseconds since previous call * @retval None.
*/
void buzzer_task_handler(BuzzerObjectTypeDef *self, uint32_t period);
void buzzer_distress_activate(BuzzerObjectTypeDef *self);
void buzzer_distress_stop(BuzzerObjectTypeDef *self);
uint8_t buzzer_distress_is_active(const BuzzerObjectTypeDef *self);

/** * @brief Sound buzzer continuously * @param self Buzzer object pointer * @param freq buzzer frequency * @retval 0 success * @retval !=0 failure
*/
int buzzer_on(BuzzerObjectTypeDef *self, uint32_t freq);

/** * @brief Mute buzzer * @param self Buzzer object pointer * @retval 0 success * @retval !=0 failure
*/
int buzzer_off(BuzzerObjectTypeDef *self);

/** * @brief Beep buzzer with a fixed period and duty cycle * @param self Buzzer object pointer * @param freq buzzer frequency * @param ticks_on Buzzer on-time within each period, ms * @param ticks_off Buzzer silent-time within each period, ms * @param repeat Beep repeat count; 0 means beep continuously * @retval 0 success * @retval !=0 failure */
int buzzer_didi(BuzzerObjectTypeDef *self, uint32_t freq, uint32_t ticks_on, uint32_t ticks_off, uint32_t repeat);

/** @} */
#endif

