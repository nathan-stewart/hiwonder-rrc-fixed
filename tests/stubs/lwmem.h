#ifndef TEST_LWMEM_H
#define TEST_LWMEM_H
#include <stddef.h>
typedef struct { int unused; } lwmem_region_t;
void *lwmem_malloc_ex(void *, void *, size_t);
void lwmem_free(void *);
#endif
