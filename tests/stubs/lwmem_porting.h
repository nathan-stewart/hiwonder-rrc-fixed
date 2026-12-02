#ifndef TEST_LWMEM_PORTING_H
#define TEST_LWMEM_PORTING_H
#include "lwmem.h"
#define LWMEM_CCM_MALLOC(size) lwmem_malloc_ex(NULL, NULL, (size))
#define LWMEM_RAM_MALLOC(size) lwmem_malloc_ex(NULL, NULL, (size))
#endif
