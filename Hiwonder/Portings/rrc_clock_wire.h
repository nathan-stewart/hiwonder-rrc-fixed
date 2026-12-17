#ifndef RRC_CLOCK_WIRE_H
#define RRC_CLOCK_WIRE_H

#include <stdint.h>

#define RRC_CLOCK_REQUEST 0x30u
#define RRC_CLOCK_REPLY 0x31u
#define RRC_CLOCK_REQUEST_LENGTH 6u
#define RRC_CLOCK_REPLY_LENGTH 22u
#define RRC_CLOCK_VERSION 1u

static inline void rrc_clock_write_us(uint8_t *output, uint64_t value)
{
    for(unsigned i = 0; i < 8u; ++i) output[i] = (uint8_t)(value >> (8u * i));
}

#endif
