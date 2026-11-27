#include "encoder_count.h"

#include <limits.h>

int encoder_count_delta(uint32_t previous, uint32_t current,
                        uint32_t modulus, int32_t *delta)
{
    int64_t difference;
    int64_t half_modulus;

    if(delta == 0 || modulus < 2u || previous >= modulus || current >= modulus ||
       modulus > (uint32_t)INT32_MAX) {
        return 0;
    }

    difference = (int64_t)current - (int64_t)previous;
    half_modulus = (int64_t)modulus / 2;
    if(difference > half_modulus) {
        difference -= modulus;
    } else if(difference < -half_modulus) {
        difference += modulus;
    }

    *delta = (int32_t)difference;
    return 1;
}

void encoder_count_accumulate(int64_t *total, int32_t delta)
{
    if(total == 0) {
        return;
    }

    if(delta > 0 && *total > INT64_MAX - delta) {
        *total = INT64_MAX;
    } else if(delta < 0 && *total < INT64_MIN - delta) {
        *total = INT64_MIN;
    } else {
        *total += delta;
    }
}
