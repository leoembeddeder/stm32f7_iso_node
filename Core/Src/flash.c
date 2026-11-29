#include "flash.h"

/* ── STM32 HAL Flash Programming Size Modes (BYTE, HALFWORD, WORD, DOUBLEWORD) ─ */

/**
 * @brief Write Flash using 8-bit Byte Mode (FLASH_TYPEPROGRAM_BYTE).
 */
SYN_Status syn_port_flash_write_byte(uint32_t addr, const void *buf, size_t len)
{
    if (buf == NULL) return SYN_INVALID_PARAM;

    HAL_FLASH_Unlock();
    const uint8_t *data = (const uint8_t *)buf;

    for (size_t i = 0U; i < len; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, addr + i, (uint64_t)data[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
    }

    HAL_FLASH_Lock();
    return SYN_OK;
}



/**
 * @brief Write Flash using 16-bit Halfword Mode (FLASH_TYPEPROGRAM_HALFWORD).
 */
SYN_Status syn_port_flash_write_halfword(uint32_t addr, const void *buf, size_t len)
{
    if (buf == NULL) return SYN_INVALID_PARAM;

    HAL_FLASH_Unlock();
    const uint8_t *data = (const uint8_t *)buf;
    size_t i = 0U;

    /* Write 16-bit halfword chunks */
    while (i + 2U <= len) {
        uint16_t halfword_val;
        memcpy(&halfword_val, &data[i], 2U);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr + i, (uint64_t)halfword_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
        i += 2U;
    }

    /* Write trailing byte if length is odd */
    if (i < len) {
        uint16_t halfword_val = 0xFF00U | data[i];
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr + i, (uint64_t)halfword_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
    }

    HAL_FLASH_Lock();
    return SYN_OK;
}


/**
 * @brief Write Flash using 32-bit Word Mode (FLASH_TYPEPROGRAM_WORD).
 */
SYN_Status syn_port_flash_write_word(uint32_t addr, const void *buf, size_t len)
{
    if (buf == NULL) return SYN_INVALID_PARAM;

    HAL_FLASH_Unlock();
    const uint8_t *data = (const uint8_t *)buf;
    size_t i = 0U;

    /* Write 32-bit word chunks */
    while (i + 4U <= len) {
        uint32_t word_val;
        memcpy(&word_val, &data[i], 4U);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i, (uint64_t)word_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
        i += 4U;
    }

    /* Write trailing bytes */
    if (i < len) {
        uint32_t word_val = 0xFFFFFFFFU;
        memcpy(&word_val, &data[i], len - i);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i, (uint64_t)word_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
    }

    HAL_FLASH_Lock();
    return SYN_OK;
}


/**
 * @brief Write Flash using 64-bit Doubleword Mode (FLASH_TYPEPROGRAM_DOUBLEWORD).
 */
SYN_Status syn_port_flash_write_doubleword(uint32_t addr, const void *buf, size_t len)
{
    if (buf == NULL) return SYN_INVALID_PARAM;

    HAL_FLASH_Unlock();
    const uint8_t *data = (const uint8_t *)buf;
    size_t i = 0U;

    /* Write 64-bit doubleword chunks */
    while (i + 8U <= len) {
        uint64_t dword_val;
        memcpy(&dword_val, &data[i], 8U);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i, dword_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
        i += 8U;
    }

    /* Write trailing bytes */
    if (i < len) {
        uint64_t dword_val = 0xFFFFFFFFFFFFFFFFULL;
        memcpy(&dword_val, &data[i], len - i);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i, dword_val) != HAL_OK) {
            HAL_FLASH_Lock();
            return SYN_ERROR;
        }
    }

    HAL_FLASH_Lock();
    return SYN_OK;
}


/* ── STM32 HAL Flash Programming Size Modes (BYTE, HALFWORD, WORD, DOUBLEWORD) ─ */


/**
 * @brief Helper to map flash memory address to STM32F767 Sector number.
 */
uint32_t get_stm32f767_sector(uint32_t addr)
{
    /* Single Bank Organization (1 Mbyte) */
    if (addr < 0x08008000U) return FLASH_SECTOR_0; /* 32 KB  */
    if (addr < 0x08010000U) return FLASH_SECTOR_1; /* 32 KB  */
    if (addr < 0x08018000U) return FLASH_SECTOR_2; /* 32 KB  */
    if (addr < 0x08020000U) return FLASH_SECTOR_3; /* 32 KB  */
    if (addr < 0x08040000U) return FLASH_SECTOR_4; /* 128 KB */
    if (addr < 0x08080000U) return FLASH_SECTOR_5; /* 256 KB */
    if (addr < 0x080C0000U) return FLASH_SECTOR_6; /* 256 KB */
    return FLASH_SECTOR_7;                         /* 256 KB */
}



/* ── 1. Flash Porting Adapter for STM32F767 HAL ────────────────────────────── */

SYN_Status syn_port_flash_read(uint32_t addr, void *buf, size_t len)
{
    if (buf == NULL) return SYN_INVALID_PARAM;
    memcpy(buf, (const void *)addr, len);
    return SYN_OK;
}

SYN_Status syn_port_flash_write(uint32_t addr, const void *buf, size_t len)
{
    return (syn_port_flash_write_word(addr, buf, len) == SYN_OK) ? SYN_OK : SYN_ERROR;
}

SYN_Status syn_port_flash_erase(uint32_t addr)
{
    uint32_t sector = get_stm32f767_sector(addr);
    FLASH_EraseInitTypeDef erase_init = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Sector = sector,
        .NbSectors = 1,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3
    };
    uint32_t sector_error = 0;
    
    HAL_FLASH_Unlock();
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase_init, &sector_error);
    HAL_FLASH_Lock();
    
    return (status == HAL_OK) ? SYN_OK : SYN_ERROR;
}

uint32_t syn_port_flash_sector_size(uint32_t addr)
{
    (void)addr;
    return 128U * 1024U; /* 128 KB Sector 5/6 size on STM32F767 */
}

/* ── 2. DTC Flash Persistence Data Structure & Handlers ────────────────────── */

/* DTC Flash Record Layout for persistent storage */
typedef struct {
    uint32_t dtc;     /* 24-bit DTC code */
    uint8_t status;   /* ISO 14229-1 DTCStatusByte */
    uint8_t severity; /* DTCSeverityByte */
} AppDTCRecord;

typedef struct {
    uint8_t count;
    AppDTCRecord records[SYN_UDS_MAX_DTCS];
} AppDTCStorage;

static SYN_ParamStore g_dtc_store;
static AppDTCStorage g_dtc_storage;

/**
 * @brief Save current UDS DTC statuses to STM32F767 Flash via wear-leveling store
 */
SYN_Status app_dtc_save_to_flash(SYN_UDS_Server *server)
{
    if (server == NULL) {
        return SYN_INVALID_PARAM;
    }

    g_dtc_storage.count = server->dtc_count;
    for (uint8_t i = 0U; i < server->dtc_count; i++) {
        g_dtc_storage.records[i].dtc = server->dtc_table[i].dtc;
        g_dtc_storage.records[i].status = server->dtc_table[i].status;
        g_dtc_storage.records[i].severity = server->dtc_table[i].severity;
    }

    return syn_param_save(&g_dtc_store, &g_dtc_storage);
}

/**
 * @brief Restore UDS DTC statuses from STM32F767 Flash
 */
SYN_Status app_dtc_load_from_flash(SYN_UDS_Server *server)
{
    if (server == NULL) {
        return SYN_INVALID_PARAM;
    }

    SYN_Status st = syn_param_load(&g_dtc_store, &g_dtc_storage);
    if (st != SYN_OK) {
        return st;
    }

    /* Restore matched DTC statuses from Flash record */
    for (uint8_t i = 0U; i < server->dtc_count; i++) {
        for (uint8_t j = 0U; j < g_dtc_storage.count; j++) {
            if (server->dtc_table[i].dtc == g_dtc_storage.records[j].dtc) {
                server->dtc_table[i].status = g_dtc_storage.records[j].status;
                server->dtc_table[i].severity = g_dtc_storage.records[j].severity;
                break;
            }
        }
    }

    return SYN_OK;
}

/**
 * @brief Initialize UDS DTC table & Flash persistence
 */
void syn_uds_set_dtc(SYN_UDS_Server *server)
{
    if (server == NULL) {
        return;
    }

    /* 1. Register 7 target DTCs for ClearDTC (0x14) & ReadDTCInformation (0x19) */
    syn_uds_register_dtc(server, 0x911717U, 0x09U, 0x00U); /* B111717: Battery voltage too high */
    syn_uds_register_dtc(server, 0x911716U, 0x09U, 0x00U); /* B111716: Battery voltage too low */
    syn_uds_register_dtc(server, 0xC13100U, 0x09U, 0x00U); /* U013100: Lost comm with EPS */
    syn_uds_register_dtc(server, 0xC10100U, 0x09U, 0x00U); /* U010100: Lost comm with TCU */
    syn_uds_register_dtc(server, 0xC12100U, 0x09U, 0x00U); /* U012100: Lost comm with ABS/ESP */
    syn_uds_register_dtc(server, 0xC12600U, 0x09U, 0x00U); /* U012600: Lost comm with SAS */
    syn_uds_register_dtc(server, 0xC12300U, 0x09U, 0x00U); /* U012300: Lost comm with YRS */

    /* 2. Initialize wear-leveling store on STM32F767 Flash Sector 6 (0x08080000, 2 sectors) */
    uint32_t flash_sector_addr = 0x08080000U;
    uint8_t sector_count = 2U;
    syn_param_init(&g_dtc_store, flash_sector_addr, sector_count, sizeof(AppDTCStorage));

    /* 3. Restore persisted DTC states if valid Flash record exists */
    if (app_dtc_load_from_flash(server) == SYN_OK) {
        printf("DTC states successfully restored from Flash!\n");
    } else {
        printf("No valid DTC record in Flash. Saving initial defaults...\n");
        app_dtc_save_to_flash(server);
    }
}

/**
 * @brief Update DTC status dynamically and persist to STM32F767 Flash
 */
void app_update_dtc_status(SYN_UDS_Server *server, uint32_t dtc, uint8_t new_status)
{
    if (server == NULL) {
        return;
    }

    for (uint8_t i = 0U; i < server->dtc_count; i++) {
        if (server->dtc_table[i].dtc == (dtc & 0xFFFFFFU)) {
            server->dtc_table[i].status = new_status;
            app_dtc_save_to_flash(server);
            printf("DTC 0x%06X updated status to 0x%02X & saved to Flash\n", dtc, new_status);
            return;
        }
    }
}















/* Define user parameter structure to store persistently */
typedef struct {
    uint32_t boot_count;
    uint32_t baud_rate;
    uint8_t device_name[16];
} AppSettings;

static SYN_ParamStore g_param_store;
static AppSettings g_settings;

void app_init_wear_leveling(void)
{
    /* Use Sector 5 (0x08040000) with 2 sectors for wear leveling */
    uint32_t flash_start_addr = 0x08040000U;
    uint8_t sector_count = 2U;

    /* 1. Initialize wear-leveling store */
    syn_param_init(&g_param_store, flash_start_addr, sector_count, sizeof(AppSettings));

    /* 2. Load latest valid parameter record or set defaults */
    if (syn_param_load(&g_param_store, &g_settings) != SYN_OK) {
        printf("No valid settings found in Flash. Initializing defaults...\n");
        g_settings.boot_count = 1U;
        g_settings.baud_rate = 115200U;
        strncpy((char *)g_settings.device_name, "STM32F767_Device", sizeof(g_settings.device_name));

        syn_param_save(&g_param_store, &g_settings);
    } else {
        printf("Settings loaded successfully! Boot count: %u\n", g_settings.boot_count);
		//printf("Settings loaded successfully! baud_rate: %u\n", g_settings.baud_rate);
		//printf("Settings loaded successfully! device_name: %s\n", g_settings.device_name);
        g_settings.boot_count++;
        syn_param_save(&g_param_store, &g_settings);
    }

	printf("\r\n");
}


