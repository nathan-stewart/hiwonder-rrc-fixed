#ifndef PACKET_SERVO_HANDLE_H
#define PACKET_SERVO_HANDLE_H

#include "packet.h"

void packet_serial_servo_handle(struct PacketRawFrame *frame);
void packet_servo_handle_register(struct PacketController *controller);

#endif
