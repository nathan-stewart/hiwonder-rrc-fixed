#ifndef __PACKET_HANDLE
#define __PACKET_HANDLE

#include "packet.h"
#include "global.h"
#include "led.h"
#include "buzzer.h"


/**
* @brief UART command callback handling
* @param frame data frame
* @retval void
*/
void packet_led_handle(struct PacketRawFrame *frame);

/**
* @brief UART command callback handling
* @param frame data frame
* @retval void
*/
void packet_buzzer_handle(struct PacketRawFrame *frame);

/**
* @brief UART command callback handling
* @param frame data frame
* @retval void
*/

void packet_motor_handle(struct PacketRawFrame *frame);

void motor_diagnostics_capture_from_isr(void);
uint64_t motor_monotonic_timestamp_us(void);


void packet_handle_init(void);

#endif
