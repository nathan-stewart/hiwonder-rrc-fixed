/** * @file led_portting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief On-board LED control instance and interface implementation * @version 0.1 * @date 2023-05-23 * * @copyright Copyright (c) 2023 * */

#include "led.h"
#include "global_conf.h"
#include "packet.h"
#include "lwmem_porting.h"

/* System-wide global variables */
LEDObjectTypeDef *leds[1];
static osMessageQueueId_t led1_ctrl_ququeHandle; /* LED1 control-queue handle */

static void led_set_pin(LEDObjectTypeDef *self, uint32_t level);   /* Disabled legacy physical output */
static int put_ctrl_block(LEDObjectTypeDef *self, LEDCtrlTypeDef *p);   /* control enqueue interface */
static int get_ctrl_block(LEDObjectTypeDef *self, LEDCtrlTypeDef *p);   /* control dequeue interface */

/** * @brief Initialize LED-related memory and variables * @retval None.
*/
int leds_init(void)
{
	/* Create LED1 control queue */
	const osMessageQueueAttr_t led1_ctrl_quque_attributes = { .name = "led1_ctrl_quque" };
	led1_ctrl_ququeHandle = osMessageQueueNew (5, sizeof(LEDCtrlTypeDef), &led1_ctrl_quque_attributes);
	if(led1_ctrl_ququeHandle == NULL) return -1;
	
	leds[0] = LWMEM_CCM_MALLOC(sizeof(LEDObjectTypeDef)); 
	if(leds[0] == NULL) return -1;
	led_object_init(leds[0]);
	leds[0]->id = 1;
	leds[0]->set_pin = led_set_pin;
	leds[0]->get_ctrl_block = get_ctrl_block;
	leds[0]->put_ctrl_block = put_ctrl_block;
	return 0;

   // packet_register_callback(&packet_controller, PACKET_FUNC_LED, packet_handler);
}

/** * @brief Timer callback * @detials Periodically refresh LED state * @retval None. *
*/
static void led_set_pin(LEDObjectTypeDef *self, uint32_t level)
{
    /* Legacy LED task is no longer linked; PD10/PD11 are terminal indicators. */
    (void)self;
    (void)level;
}


/** * @brief LED control-queue enqueue interface * @param [in] p pointer to control-parameter structure to dequeue * @retval 0 success * @retval !=0 failure *
*/
static int put_ctrl_block(LEDObjectTypeDef *self, LEDCtrlTypeDef *p) {
	return (int)osMessageQueuePut(led1_ctrl_ququeHandle, p, 0, 0);
}

/** * @brief LED control-queue dequeue interface * @param [out] p pointer for dequeued data * @retval 0 success * @retval !=0 failure *
*/
static int get_ctrl_block(LEDObjectTypeDef *self, LEDCtrlTypeDef *p) {
	return (int)osMessageQueueGet(led1_ctrl_ququeHandle, p, 0, 0);
}

