/** * @file led.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent LED blink-control function and data-structure declarations * @version 0.1 * @date 2023-05-13 * * @copyright Copyright (c) 2023 * */


#ifndef __LED_H_
#define __LED_H_

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    LED_STAGE_START_NEW_CYCLE,
    LED_STAGE_WATTING_OFF,
    LED_STAGE_WATTING_PERIOD_END,
    LED_STAGE_IDLE,
} LEDStageEnum;



/**
  *@defgroup LED LED
  * @{
*/


/** * @brief LED control parameter structure *
*/
typedef struct {
    uint32_t ticks_on;  /**< @brief LED on-time within each period, ms */
    uint32_t ticks_off; /**< @brief LED off-time within each period, ms */
    uint16_t repeat;    /**< @brief LED blink repeat count */
} LEDCtrlTypeDef;


/** * @brief LED object structure *
*/
typedef struct LEDObjectObject LEDObjectTypeDef;
struct LEDObjectObject {
	uint32_t id;
	
    LEDStageEnum stage;   /**< @brief Current LED-control state-machine state */
    uint32_t ticks_count;    /**< @brief Millisecond counter used to advance the state machine */
    LEDCtrlTypeDef ctrl_structure; /**< @brief LED control parameters */

    // Porting interface
    /** * @brief Dequeue a control block * @attention This function must be nonblocking * @param [out] p pointer to memory for dequeued data * @retval 0 success * @retval !=0 failure */
    int (*get_ctrl_block)(LEDObjectTypeDef *self, LEDCtrlTypeDef *p);
    /** * @brief Enqueue a control block * @param p pointer to control block to enqueue * @retval 0 success * @retval !=0 failure */
    int (*put_ctrl_block)(LEDObjectTypeDef *self, LEDCtrlTypeDef *p);

    /** * @brief Set LED on/off state * @param new_state new LED state @attention Regardless of whether the physical LED is active-high or active-low, this function must implement 1 = on and 0 = off * @retval None. */
    void (*set_pin)(LEDObjectTypeDef *self, uint32_t new_state);
};



/** * @brief Initialize an LEDObjectTypeDef instance with default values * @param self pointer to object to initialize * @retval None.
*/
void led_object_init(LEDObjectTypeDef *self);

/** * @brief LED task handler * @attention Call this function periodically to process LED operation * @param self LED object pointer * @param period Milliseconds since previous call * @retval None.
*/
void led_task_handler(LEDObjectTypeDef *self, uint32_t period);

/** * @brief Turn LED on continuously * @param self LED object pointer * @retval 0 success * @retval !=0 failure
*/
int led_on(LEDObjectTypeDef *self);

/** * @brief Turn LED off * @param self LED object pointer * @retval 0 success * @retval !=0 failure
*/
int led_off(LEDObjectTypeDef *self);


/** * @brief Blink LED with a fixed period and duty cycle * @param self LED object pointer * @param ticks_on LED on-time within each period, ms * @param ticks_off LED off-time within each period, ms * @param repeat Blink repeat count; 0 means blink continuously * @retval 0 success * @retval !=0 failure */
int led_flash(LEDObjectTypeDef *self, uint32_t ticks_on, uint32_t ticks_off, uint32_t repeat);

/** @} */
#endif

