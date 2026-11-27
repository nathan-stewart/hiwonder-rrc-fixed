#include "encoder_count.h"

#include <assert.h>
#include <limits.h>
#include <stdint.h>

int main(void)
{
    int32_t delta = 0;
    int64_t total = 0;

    /* ARR=60000 means the counter cycles through 60001 values. */
    assert(encoder_count_delta(60000u, 0u, 60001u, &delta));
    assert(delta == 1);
    assert(encoder_count_delta(0u, 60000u, 60001u, &delta));
    assert(delta == -1);
    assert(encoder_count_delta(120u, 125u, 60001u, &delta));
    assert(delta == 5);
    assert(encoder_count_delta(125u, 120u, 60001u, &delta));
    assert(delta == -5);
    assert(!encoder_count_delta(60001u, 0u, 60001u, &delta));

    encoder_count_accumulate(&total, 1234);
    encoder_count_accumulate(&total, -34);
    assert(total == 1200);
    total = INT64_MAX;
    encoder_count_accumulate(&total, 1);
    assert(total == INT64_MAX);
    total = INT64_MIN;
    encoder_count_accumulate(&total, -1);
    assert(total == INT64_MIN);

    return 0;
}
