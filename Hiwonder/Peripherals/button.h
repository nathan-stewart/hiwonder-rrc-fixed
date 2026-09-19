/** * @file button.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief Hardware-independent button detection code and data structures * @version 0.1 * @date 2023-05-08 * * @copyright Copyright (c) 2023 * */
#ifndef __BUTTON_H_
#define __BUTTON_H_

#include <stdio.h>
#include <stdint.h>

typedef enum {
    BUTTON_STAGE_NORMAL,
    BUTTON_STAGE_PRESS,
    BUTTON_STAGE_LONGPRESS,
} ButtonStageEnum;

/**
  *@defgroup Button Button
  * @{
*/

/** * @brief Button-event enumeration *
*/
typedef enum {
    BUTTON_EVENT_PRESSED = 0x01,           /**< @brief Button pressed */
    BUTTON_EVENT_LONGPRESS = 0x02,         /**< @brief Button long-pressed */
    BUTTON_EVENT_LONGPRESS_REPEAT = 0x04,  /**< @brief Button long-press repeat */
    BUTTON_EVENT_RELEASE_FROM_LP = 0x08,   /**< @brief Button released from long press */
    BUTTON_EVENT_RELEASE_FROM_SP = 0x10,   /**< @brief Button released from short press */
    BUTTON_EVENT_CLICK = 0x20,             /**< @brief Button clicked */
    BUTTON_EVENT_DOUBLE_CLICK = 0x40,      /**< @brief Button double-clicked */
    BUTTON_EVENT_TRIPLE_CLICK = 0x80,      /**< @brief Button triple-clicked */
} ButtonEventIDEnum;



typedef struct ButtonObject ButtonObjectTypeDef;

/** * @brief Button-event object structure *
*/
typedef struct {
    ButtonObjectTypeDef *button; /**< @brief Pointer to button object that triggered the event */
    ButtonEventIDEnum event; /**< @brief Button event ID */
} ButtonEventObjectTypeDef;

/** * @brief Button-event callback type *
*/
typedef void (*ButtonEventCallbackFuncTypeDef)(ButtonObjectTypeDef *self,  ButtonEventIDEnum event);

/** * @brief Button object structure *
*/
struct ButtonObject {
	uint32_t id;

    ButtonStageEnum stage;  /**< @brief Current button-scan state-machine state */
    uint32_t last_pin_raw; /**< @brief Previous raw GPIO state */
	uint32_t last_pin_filtered; /**< @brief Previous debounced GPIO state */
    uint32_t combin_counter; /**< @brief multi-click count */
	uint32_t ticks_count; /**< @brief millisecond timing counter */

    /* config */
    uint32_t combin_th; /**< @brief maximum multi-click interval, ms*/
    uint32_t lp_th;     /**< @brief long-press threshold, ms */
    uint32_t repeat_th; /**< @brief long-press repeat interval, ms */
    ButtonEventCallbackFuncTypeDef event_callback; /**< @brief Event callback function pointer */

    /* Porting interface */
    /** * @brief Read button GPIO state * @attention Implementations of this interface must return 1 when pressed and 0 when released * @retval 0 button not pressed * @retval 1 button pressed */
    uint32_t (*read_pin)(ButtonObjectTypeDef *self);

};


/** * @brief Initialize a ButtonObjectTypeDef instance with default values * @param self pointer to object to initialize * @retval None.
*/
void button_object_init(ButtonObjectTypeDef *self);

/** * @brief Button task handler * @attention Call this function periodically to scan buttons * @param self button object pointer * @param period Milliseconds since previous call * @retval None.
*/
void button_task_handler(ButtonObjectTypeDef *self, uint32_t period);

/** * @brief Register button-event callback * @param self button object pointer * @param callback callback function pointer * @retval None.
*/
void button_register_callback(ButtonObjectTypeDef *self, ButtonEventCallbackFuncTypeDef callback);


/** * @brief Default button-event callback * @param self button object that triggered the callback * @param event event that triggered this callback */
void button_defalut_event_callback(ButtonObjectTypeDef *self,  ButtonEventIDEnum event);

/** @} */
#endif

