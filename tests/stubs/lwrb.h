#ifndef TEST_LWRB_H
#define TEST_LWRB_H
#include <stddef.h>
#include <stdint.h>
typedef struct { uint8_t *buffer; size_t size; size_t used; } lwrb_t;
void lwrb_init(lwrb_t *, void *, size_t);
size_t lwrb_write(lwrb_t *, const void *, size_t);
size_t lwrb_get_full(lwrb_t *);
size_t lwrb_read(lwrb_t *, void *, size_t);
#endif
