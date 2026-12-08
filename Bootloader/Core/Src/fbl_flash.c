#include "fbl_flash.h"
#include "stm32f7xx_hal.h"

#include <string.h>

static void fbl_flush_dcache(void)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanInvalidateDCache();
    }
#endif
}

uint32_t get_stm32f767_sector(uint32_t addr)
{
    /* STM32F767IGT6 Single-Bank 1 MB Organization (nDBANK = 1) */
    if (addr < 0x08008000U) { return FLASH_SECTOR_0; } /* 32 KB  */
    if (addr < 0x08010000U) { return FLASH_SECTOR_1; } /* 32 KB  */
    if (addr < 0x08018000U) { return FLASH_SECTOR_2; } /* 32 KB  */
    if (addr < 0x08020000U) { return FLASH_SECTOR_3; } /* 32 KB  */
    if (addr < 0x08040000U) { return FLASH_SECTOR_4; } /* 128 KB */
    if (addr < 0x08080000U) { return FLASH_SECTOR_5; } /* 256 KB */
    if (addr < 0x080C0000U) { return FLASH_SECTOR_6; } /* 256 KB */
    return FLASH_SECTOR_7;                             /* 256 KB */
}

SYN_Status syn_port_flash_read(uint32_t addr, void *buf, size_t len)
{
    if (buf == NULL) {
        return SYN_INVALID_PARAM;
    }
    memcpy(buf, (const void *)addr, len);
    return SYN_OK;
}

SYN_Status syn_port_flash_write_word(uint32_t addr, const void *buf, size_t len)
{
    if (buf == NULL) {
        return SYN_INVALID_PARAM;
    }

    const uint8_t *data = (const uint8_t *)buf;
    size_t i = 0U;

    HAL_FLASH_Unlock();
    while ((i + 4U) <= len) {
        uint32_t word_val;
        memcpy(&word_val, &data[i], 4U);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + (uint32_t)i, (uint64_t)word_val) !=
            HAL_OK) {
            HAL_FLASH_Lock();
            fbl_flush_dcache();
            return SYN_ERROR;
        }
        i += 4U;
    }

    if (i < len) {
        uint32_t word_val = 0xFFFFFFFFU;
        memcpy(&word_val, &data[i], len - i);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + (uint32_t)i, (uint64_t)word_val) !=
            HAL_OK) {
            HAL_FLASH_Lock();
            fbl_flush_dcache();
            return SYN_ERROR;
        }
    }

    HAL_FLASH_Lock();
    fbl_flush_dcache();
    return SYN_OK;
}

SYN_Status syn_port_flash_write(uint32_t addr, const void *buf, size_t len)
{
    return syn_port_flash_write_word(addr, buf, len);
}

SYN_Status syn_port_flash_erase(uint32_t addr)
{
    uint32_t sector = get_stm32f767_sector(addr);
    FLASH_EraseInitTypeDef erase_init = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Sector       = sector,
        .NbSectors    = 1U,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3
    };
    uint32_t sector_error = 0U;

    HAL_FLASH_Unlock();
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase_init, &sector_error);
    HAL_FLASH_Lock();
    fbl_flush_dcache();

    return (status == HAL_OK) ? SYN_OK : SYN_ERROR;
}

uint32_t syn_port_flash_sector_size(uint32_t addr)
{
    if (addr < 0x08020000U) {
        return 32U * 1024U;  /* Sectors 0..3 */
    }
    if (addr < 0x08040000U) {
        return 128U * 1024U; /* Sector 4 */
    }
    return 256U * 1024U;     /* Sectors 5..7 */
}
