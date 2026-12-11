#include <stdbool.h>
#include <string.h>
#include "stm32f3xx_hal.h"
#include "flash_page.h"

Result FlashPage_Write(uint32_t page, const void *data, uint32_t size)
{
    FLASH_EraseInitTypeDef erase = { .TypeErase = FLASH_TYPEERASE_PAGES, .PageAddress = page, .NbPages = 1 };
    uint32_t pageError;
    bool ok = HAL_FLASH_Unlock() == HAL_OK && HAL_FLASHEx_Erase(&erase, &pageError) == HAL_OK;
    const uint16_t *half = (const uint16_t *)data;
    for (uint32_t i = 0; ok && i < size / 2u; i++)          // the F3 programs 16 bits at a time
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, page + 2u * i, half[i]) == HAL_OK;
    HAL_FLASH_Lock();
    return (ok && memcmp((const void *)page, data, size) == 0) ? RESULT(RES_OK) : RESULT(RES_ERR_HW);
}
