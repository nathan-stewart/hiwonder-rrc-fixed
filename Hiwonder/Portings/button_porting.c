/** * @file button_portting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief On-board button instance and interface * @version 0.1 * @date 2023-05-18 * * @copyright Copyright (c) 2023 * */

#include "button.h"
#include "global_conf.h"
#include "packet_reports.h"
#include "cmsis_os2.h"
#include "stm32f4xx.h"
#include "gpio.h"
#include "lwmem_porting.h"

// System-wide global variables
ButtonObjectTypeDef* buttons[2];
static uint32_t button_read_pin(ButtonObjectTypeDef *self); /* Read button GPIO state */


void buttons_init(void)
{
	for(int i = 0; i < 2; ++i) {
		buttons[i] = LWMEM_CCM_MALLOC(sizeof(ButtonObjectTypeDef));
		button_object_init(buttons[i]);
		buttons[i]->id = i + 1;
	    buttons[i]->read_pin = button_read_pin;
		buttons[i]->combin_th = 300; 
		buttons[i]->lp_th = 1500;  
		buttons[i]->repeat_th = 400;
	}
}

static uint32_t button_read_pin(ButtonObjectTypeDef *self)
{
    switch(self->id) {
        case 1:
            return ((uint32_t)HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin)) ^ 1;
        case 2:
            return ((uint32_t)HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin)) ^ 1;
        default:
            return 0;
    }
}



/** * @brief Timer callback for button scanning * * @param argument */
void button_timer_callback(void *argument)
{
	button_task_handler(buttons[0], BUTTON_TASK_PERIOD);
	button_task_handler(buttons[1], BUTTON_TASK_PERIOD);
#ifdef SCHEDULER_BLINK_PROBE
    extern volatile uint32_t scheduler_probe_button_scans;
    /* Count completed scans, so the heartbeat detects a stalled callback too. */
    ++scheduler_probe_button_scans;
#endif
}





