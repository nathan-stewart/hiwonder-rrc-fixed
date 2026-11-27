#ifndef __ENCODER_COUNT_H_
#define __ENCODER_COUNT_H_

#include <stdint.h>

/* Return the shortest signed delta between samples of a modulo counter. */
int encoder_count_delta(uint32_t previous, uint32_t current,
                        uint32_t modulus, int32_t *delta);

/* Add a validated delta without invoking signed integer overflow. */
void encoder_count_accumulate(int64_t *total, int32_t delta);

#endif
