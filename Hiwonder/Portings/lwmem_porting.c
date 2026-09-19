/** * @file lwmem_porting.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief lwmem porting interface and memory-region definitions * @version 0.1 * @date 2023-06-02 * * @copyright Copyright (c) 2023 * */

#include "lwmem.h"

uint8_t lwmem_ram[1024 * 38];

lwmem_region_t lwmem_regions[] = {
    { (void*)0x10000000, 1024 * 64 }, /* Order must not change: CCMRAM has a lower address than RAM and must appear first or memory initialization will fail*/
    { (void*)lwmem_ram,  1024 * 38 },
    { NULL, 0}
};
