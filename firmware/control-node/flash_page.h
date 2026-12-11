// Data that survives a power cycle: one 2 KB flash page per record, excluded from FLASH in
// STM32F303VCTX_FLASH.ld, so the program never lands there. A programmer's full-chip erase clears them.

#ifndef FLASH_PAGE_H
#define FLASH_PAGE_H

#include <stdint.h>
#include "result.h"

#define FLASH_PAGE_CURVE  0x0803F800u       // last page: calibration curve (curve.c)
#define FLASH_PAGE_SETUPS 0x0803F000u       // the one before: controller list (controller.c)

// Erases the page and writes `size` bytes (even). RES_ERR_HW if it reads back different.
// Blocks the CPU for about 20-40 ms (page erase): only while the LinMot stands.
Result FlashPage_Write(uint32_t page, const void *data, uint32_t size);

#endif
