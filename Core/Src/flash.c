#include "flash.h"
#if APP_USE_BOOTLOADER
#include "fbl_shared.h"
#endif

static void flash_flush_dcache(void)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanInvalidateDCache();
    }
#endif
}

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
    flash_flush_dcache();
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
    flash_flush_dcache();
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
    flash_flush_dcache();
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
    flash_flush_dcache();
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
    flash_flush_dcache();

    return (status == HAL_OK) ? SYN_OK : SYN_ERROR;
}

uint32_t syn_port_flash_sector_size(uint32_t addr)
{
    /* Match STM32F767 single-bank physical sector sizes (get_stm32f767_sector). */
    if (addr < 0x08020000U) {
        return 32U * 1024U;  /* Sectors 0..3: 32 KB */
    }
    if (addr < 0x08040000U) {
        return 128U * 1024U; /* Sector 4: 128 KB */
    }
    return 256U * 1024U;     /* Sectors 5..7: 256 KB */
}

/* ── 2. DTC Flash Persistence Data Structure & Handlers ────────────────────── */

typedef struct {
    uint8_t count;
    uint8_t _pad[3];
    ApplicationDTCRecord records[MAX_APP_DTCS];
} AppDTCStorage;

static SYN_ParamStore g_dtc_store;
static AppDTCStorage g_dtc_storage;
static ApplicationDTCRecord g_dtc_db[MAX_APP_DTCS];
static uint8_t g_dtc_count = 0U;

static bool app_dtc_in_group(uint32_t dtc, uint32_t group)
{
    uint32_t masked = dtc & 0xFFFFFFU;
    uint32_t g = group & 0xFFFFFFU;
    if ((g == SYN_UDS_DTC_GROUP_ALL) || (masked == g)) {
        return true;
    }
    if (g == SYN_UDS_DTC_GROUP_EMISSIONS) {
        return masked <= 0x0FFFFFU;
    }
    if (g == SYN_UDS_DTC_GROUP_POWERTRAIN) {
        return (masked >= 0x100000U) && (masked <= 0x3FFFFFU);
    }
    if (g == SYN_UDS_DTC_GROUP_CHASSIS) {
        return (masked >= 0x400000U) && (masked <= 0x7FFFFFU);
    }
    if (g == SYN_UDS_DTC_GROUP_BODY) {
        return (masked >= 0x800000U) && (masked <= 0xBFFFFFU);
    }
    return (g == SYN_UDS_DTC_GROUP_NETWORK) && (masked >= 0xC00000U) && (masked <= 0xFEFFFFU);
}

ApplicationDTCRecord *app_dtc_find_record(uint32_t code)
{
    uint32_t masked = code & 0xFFFFFFU;
    for (uint8_t i = 0U; i < g_dtc_count; i++) {
        if (g_dtc_db[i].dtc_code == masked) {
            return &g_dtc_db[i];
        }
    }
    return NULL;
}

ApplicationDTCRecord *app_dtc_add_record(uint32_t code)
{
    uint32_t masked = code & 0xFFFFFFU;
    ApplicationDTCRecord *rec = app_dtc_find_record(masked);
    if (rec != NULL) {
        return rec;
    }
    if (g_dtc_count >= MAX_APP_DTCS) {
        return NULL;
    }

    rec = &g_dtc_db[g_dtc_count++];
    memset(rec, 0, sizeof(*rec));
    rec->dtc_code = masked;
    return rec;
}

const ApplicationDTCRecord *app_dtc_get_table(uint8_t *out_count)
{
    if (out_count != NULL) {
        *out_count = g_dtc_count;
    }
    return g_dtc_db;
}

void app_dtc_capture_freeze_frame(ApplicationDTCRecord *rec, uint16_t voltage_mv,
                                  uint32_t uptime_sec)
{
    if (rec == NULL) {
        return;
    }

    /* Capture into next free snapshot slot (record numbers 1..3) */
    for (uint8_t i = 0U; i < DTC_MAX_SNAPSHOT_RECORDS; i++) {
        if (!rec->snapshots[i].captured) {
            rec->snapshots[i].record_num = (uint8_t)(i + 1U);
            rec->snapshots[i].voltage_mv = voltage_mv;
            rec->snapshots[i].uptime_sec = uptime_sec;
            rec->snapshots[i].captured = true;
            break;
        }
    }
}

/**
 * @brief Save current UDS DTC statuses and freeze-frame database to STM32F767 Flash
 */
SYN_Status app_dtc_save_to_flash(SYN_UDS_Server *server)
{
    if (server == NULL) {
        return SYN_INVALID_PARAM;
    }

    memset(&g_dtc_storage, 0, sizeof(g_dtc_storage));
    g_dtc_storage.count = g_dtc_count;
    for (uint8_t i = 0U; i < g_dtc_count; i++) {
        uint8_t status = g_dtc_db[i].saved_status;
        uint8_t aging_cnt = g_dtc_db[i].aging_cnt;
        int8_t fault_cnt = g_dtc_db[i].fault_cnt;
        int8_t max_fault_cnt = g_dtc_db[i].max_fault_cnt;
        (void)syn_uds_dtc_get_status(server, g_dtc_db[i].dtc_code, &status);
        (void)syn_uds_dtc_get_aging_counter(server, g_dtc_db[i].dtc_code, &aging_cnt);
        (void)syn_uds_dtc_get_fault_counter(server, g_dtc_db[i].dtc_code, &fault_cnt);
        (void)syn_uds_dtc_get_max_fault_counter(server, g_dtc_db[i].dtc_code, &max_fault_cnt);
        g_dtc_db[i].saved_status = status;
        g_dtc_db[i].aging_cnt = aging_cnt;
        g_dtc_db[i].fault_cnt = fault_cnt;
        g_dtc_db[i].max_fault_cnt = max_fault_cnt;

        for (uint8_t k = 0U; k < server->dtc_count; k++) {
            if (server->dtc_table[k].dtc == g_dtc_db[i].dtc_code) {
                g_dtc_db[i].severity = server->dtc_table[k].severity;
                break;
            }
        }

        g_dtc_storage.records[i] = g_dtc_db[i];
    }

    return syn_param_save(&g_dtc_store, &g_dtc_storage);
}

/**
 * @brief Restore UDS DTC statuses and freeze-frame database from STM32F767 Flash
 */
SYN_Status app_dtc_load_from_flash(SYN_UDS_Server *server)
{
    if (server == NULL) {
        return SYN_INVALID_PARAM;
    }

    SYN_Status st = syn_param_load(&g_dtc_store, &g_dtc_storage);
    if ((st != SYN_OK) || (g_dtc_storage.count > MAX_APP_DTCS)) {
        return SYN_ERROR;
    }

    /* Restore matched DTC records into RAM database and UDS server table */
    for (uint8_t i = 0U; i < g_dtc_count; i++) {
        for (uint8_t j = 0U; j < g_dtc_storage.count; j++) {
            if (g_dtc_db[i].dtc_code == g_dtc_storage.records[j].dtc_code) {
                g_dtc_db[i] = g_dtc_storage.records[j];
                break;
            }
        }
    }

    for (uint8_t k = 0U; k < server->dtc_count; k++) {
        for (uint8_t j = 0U; j < g_dtc_storage.count; j++) {
            if (server->dtc_table[k].dtc == g_dtc_storage.records[j].dtc_code) {
                uint8_t status = g_dtc_storage.records[j].saved_status;
                server->dtc_table[k].status = status;
                server->dtc_table[k].severity = g_dtc_storage.records[j].severity;
                server->dtc_table[k].aging_cnt = g_dtc_storage.records[j].aging_cnt;
                server->dtc_table[k].fault_cnt = g_dtc_storage.records[j].fault_cnt;
                server->dtc_table[k].max_fault_cnt = g_dtc_storage.records[j].max_fault_cnt;
                server->dtc_table[k].confirm_cnt =
                    ((status & (uint8_t)SYN_UDS_DTC_STATUS_CONFIRMED_DTC) != 0U) ? 1U : 0U;
                break;
            }
        }
    }

    return SYN_OK;
}

void app_dtc_evaluate_status(SYN_UDS_Server *server, uint32_t code, bool is_fault_active,
                             uint16_t voltage_mv, uint32_t uptime_sec)
{
    if (server == NULL) {
        return;
    }

    ApplicationDTCRecord *rec = app_dtc_add_record(code);
    if (rec == NULL) {
        return;
    }

    uint8_t prev_status = 0U;
    uint8_t new_status = 0U;
    (void)syn_uds_dtc_get_status(server, code, &prev_status);

    if (!syn_uds_dtc_report_test_result(server, code, is_fault_active)) {
        return;
    }

    (void)syn_uds_dtc_get_status(server, code, &new_status);
    (void)syn_uds_dtc_get_fault_counter(server, code, &rec->fault_cnt);
    (void)syn_uds_dtc_get_max_fault_counter(server, code, &rec->max_fault_cnt);

    if (((prev_status & (uint8_t)SYN_UDS_DTC_STATUS_TEST_FAILED) == 0U) &&
        ((new_status & (uint8_t)SYN_UDS_DTC_STATUS_TEST_FAILED) != 0U)) {
        rec->occurrence_cnt++;
        rec->occurrence_time = app_rtc_get_packed_now();
        app_dtc_capture_freeze_frame(rec, voltage_mv, uptime_sec);
    }

    if (prev_status != new_status) {
        (void)app_dtc_save_to_flash(server);
    }
}

void app_dtc_on_clear(SYN_UDS_Server *server, uint32_t group_of_dtc)
{
    if (server == NULL) {
        return;
    }

    for (uint8_t i = 0U; i < g_dtc_count; i++) {
        if (app_dtc_in_group(g_dtc_db[i].dtc_code, group_of_dtc)) {
            g_dtc_db[i].occurrence_cnt = 0U;
            g_dtc_db[i].occurrence_time = 0U;
            g_dtc_db[i].aging_cnt = 0U;
            g_dtc_db[i].fault_cnt = 0;
            g_dtc_db[i].max_fault_cnt = 0;
            g_dtc_db[i].saved_status =
                (uint8_t)(SYN_UDS_DTC_STATUS_TEST_NOT_COMPLETED_SINCE_LAST_CLEAR |
                          SYN_UDS_DTC_STATUS_TEST_NOT_COMPLETED_THIS_OP_CYCLE);
            memset(g_dtc_db[i].snapshots, 0, sizeof(g_dtc_db[i].snapshots));
        }
    }

    (void)app_dtc_save_to_flash(server);
}

/**
 * @brief Initialize UDS DTC table & Flash persistence
 */
void syn_uds_set_dtc(SYN_UDS_Server *server)
{
    static const uint32_t target_dtcs[74] = {
        /* ── Core 7 Vehicle / Network DTCs ─────────────────────────────────── */
        0x911717U, /* B111717: Battery voltage too high */
        0x911716U, /* B111716: Battery voltage too low */
        0xC13100U, /* U013100: Lost comm with EPS */
        0xC10100U, /* U010100: Lost comm with TCU */
        0xC12100U, /* U012100: Lost comm with ABS/ESP */
        0xC12600U, /* U012600: Lost comm with SAS */
        0xC12300U, /* U012300: Lost comm with YRS */

        /* ── Extended DTCs from Diagnostic_sheet.xlsx ($19 DTC list) ──────── */
        0xF00614U, /* U300614: ASW_DTC_BatteryVoltHighWarn */
        0xF00615U, /* U300615: ASW_DTC_BatteryVoltLowWarn */
        0xD00616U, /* C100616: ASW_DTC_BatteryVoltHigh */
        0xD00617U, /* C100617: ASW_DTC_BatteryVoltLow */
        0xD00618U, /* C100618: ASW_DTC_CanBusOff */
        0xD00619U, /* C100619: ASW_DTC_SysPrs_SigLost */
        0xD00620U, /* C100620: ASW_DTC_SysPrs_OverLimit */
        0xD00621U, /* C100621: ASW_DTC_SysPrs_JumpErr */
        0xD00622U, /* C100622: ASW_DTC_AccuPrs_SigLost */
        0xD00623U, /* C100623: ASW_DTC_AccuPrs_OverLimit */
        0xD00624U, /* C100624: ASW_DTC_AccuPrs_JumpErr */
        0xD00625U, /* C100625: ASW_DTC_PfsPrs_SigLost */
        0xD00626U, /* C100626: ASW_DTC_PfsPrs_OverLimit */
        0xD00627U, /* C100627: ASW_DTC_PfsPrs_JumpErr */
        0xD00628U, /* C100628: ASW_DTC_PipeLineErrFL */
        0xD00629U, /* C100629: ASW_DTC_PipeLineErrFR */
        0xD00630U, /* C100630: ASW_DTC_PipeLineErrRL */
        0xD00631U, /* C100631: ASW_DTC_PipeLineErrRR */
        0xD00632U, /* C100632: ASW_DTC_WssFL_Err */
        0xD00633U, /* C100633: ASW_DTC_WssFR_Err */
        0xD00634U, /* C100634: ASW_DTC_WssRL_Err */
        0xD00635U, /* C100635: ASW_DTC_WssRR_Err */
        0xD00636U, /* C100636: ASW_DTC_AccuLowPrs_Err */
        0xD00637U, /* C100637: ASW_DTC_AccuPrsHoldErr */
        0xD00638U, /* C100638: ASW_DTC_PconErr */
        0xD00639U, /* C100639: ASW_DTC_AccuPump_DG */
        0xD00640U, /* C100640: ASW_DTC_PumpMotLockedRotFault */
        0xD00641U, /* C100641: ASW_DTC_AccuPump_Err */
        0xD00642U, /* C100642: ASW_DTC_PTS_Err */
        0xD00643U, /* C100643: ASW_DTC_PTS_Chanl_1Err */
        0xD00644U, /* C100644: ASW_DTC_PTS_Chanl_2Err */
        0xD00645U, /* C100645: ASW_DTC_MC_OutleakFault */
        0xD00646U, /* C100646: ASW_DTC_MC_InleakFault */
        0xD00647U, /* C100647: ASW_DTC_IMUyawrateSignalErrLevel */
        0xD00648U, /* C100648: ASW_DTC_IMUaySignalErrLevel */
        0xD00649U, /* C100649: ASW_DTC_IMUaxSignalErrLevel */
        0xD00650U, /* C100650: ASW_DTC_SASSignalErrLevel */
        0xD00651U, /* C100651: ASW_DTC_BrkConValveDriverFault */
        0xD00652U, /* C100652: ASW_DTC_WhelPrsConValveDriverFault */
        0xD00653U, /* C100653: ASW_DTC_ISV1_Fault */
        0xD00654U, /* C100654: ASW_DTC_ISV1_OverTempWarn */
        0xD00655U, /* C100655: ASW_DTC_ISV2_Fault */
        0xD00656U, /* C100656: ASW_DTC_ISV2_OverTempWarn */
        0xD00657U, /* C100657: ASW_DTC_ISV3_Fault */
        0xD00658U, /* C100658: ASW_DTC_ISV3_OverTempWarn */
        0xD00659U, /* C100659: ASW_DTC_ISV4_Fault */
        0xD00660U, /* C100660: ASW_DTC_ISV4_OverTempWarn */
        0xD00661U, /* C100661: ASW_DTC_PAV_Fault */
        0xD00662U, /* C100662: ASW_DTC_PAV_OverTempWarn */
        0xD00663U, /* C100663: ASW_DTC_PRV_Fault */
        0xD00664U, /* C100664: ASW_DTC_PRV_OverTempWarn */
        0xD00665U, /* C100665: ASW_DTC_BAV_Fault */
        0xD00666U, /* C100666: ASW_DTC_CSV_Fault */
        0xD00667U, /* C100667: ASW_DTC_SSV_Fault */
        0xD00668U, /* C100668: ASW_DTC_USV_Fault */
        0xD00670U, /* C100669: ASW_DTC_SASangErr */
        0xD00671U, /* C100670: ASW_DTC_BrkSwitchErr */
        0xD00672U, /* C100671: ASW_DTC_PowerSysErr */
        0xD00673U, /* C100672: ASW_DTC_AccPosErr */
        0xD00674U, /* C100673: ASW_DTC_GearPosErr */
        0xD00675U, /* C100674: ASW_DTC_BtrErr */
        0xD00676U, /* C100675: ASW_DTC_BrkFluidLevel_Low */
        0xD00677U, /* C100676: ASW_DTC_SeatBltErr */
        0xD00678U, /* C100677: ASW_DTC_DoorsErr */
        0xD00679U, /* C100678: ASW_DTC_AdasConnectErr */
        0xD00680U, /* C100679: ASW_DTC_ExternalEPBErr */
        0xD00681U  /* Row 69 ASW_DTC_FrontCameraErr (sequential code; sheet hex blank) */
    };

    if (server == NULL) {
        return;
    }

    g_dtc_count = 0U;
    memset(g_dtc_db, 0, sizeof(g_dtc_db));

    /* 1. Register all target DTCs for ClearDTC (0x14) & ReadDTCInformation (0x19) */
    for (size_t i = 0U; i < (sizeof(target_dtcs) / sizeof(target_dtcs[0])); i++) {
        (void)syn_uds_register_dtc(server, target_dtcs[i], 0x09U, 0x00U);
        ApplicationDTCRecord *rec = app_dtc_add_record(target_dtcs[i]);
        if (rec != NULL) {
            rec->saved_status = 0x09U;
        }
    }

#if APP_USE_BOOTLOADER
    /* Under FBL A/B partitioning, store DTCs in dedicated shared Sector 7 (256 KB) */
    uint32_t flash_sector_addr = FBL_APP_DTC_FLASH_ADDR;
#else
    /* Standalone modbus: store DTCs in Sector 6 (0x08080000, 256 KB physical sector) */
    uint32_t flash_sector_addr = 0x08080000U;
#endif
    uint8_t sector_count = 1U;
    syn_param_init(&g_dtc_store, flash_sector_addr, sector_count, (uint16_t)sizeof(AppDTCStorage));

    /* 3. Restore persisted DTC states if valid Flash record exists */
    if (app_dtc_load_from_flash(server) == SYN_OK) {
        printf("DTC states successfully restored from Flash!\n");
    } else {
        uint32_t now_packed = app_rtc_get_packed_now();
        for (uint8_t i = 0U; i < g_dtc_count; i++) {
            if ((g_dtc_db[i].saved_status &
                 (uint8_t)(SYN_UDS_DTC_STATUS_TEST_FAILED | SYN_UDS_DTC_STATUS_CONFIRMED_DTC)) !=
                0U) {
                g_dtc_db[i].occurrence_cnt = 1U;
                g_dtc_db[i].occurrence_time = now_packed;
                g_dtc_db[i].fault_cnt =
                    ((g_dtc_db[i].saved_status & (uint8_t)SYN_UDS_DTC_STATUS_TEST_FAILED) != 0U)
                        ? 127
                        : 0;
                g_dtc_db[i].max_fault_cnt = g_dtc_db[i].fault_cnt;
                app_dtc_capture_freeze_frame(&g_dtc_db[i], 12000U, 0U);
            }
        }
        printf("No valid DTC record in Flash. Saving initial defaults...\n");
        (void)app_dtc_save_to_flash(server);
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

    uint32_t masked = dtc & 0xFFFFFFU;
    for (uint8_t i = 0U; i < server->dtc_count; i++) {
        if (server->dtc_table[i].dtc == masked) {
            server->dtc_table[i].status = new_status;
            server->dtc_table[i].fault_cnt =
                ((new_status & (uint8_t)SYN_UDS_DTC_STATUS_TEST_FAILED) != 0U) ? 127 : 0;
            if (server->dtc_table[i].fault_cnt > server->dtc_table[i].max_fault_cnt) {
                server->dtc_table[i].max_fault_cnt = server->dtc_table[i].fault_cnt;
            }
            ApplicationDTCRecord *rec = app_dtc_find_record(masked);
            if (rec != NULL) {
                rec->saved_status = new_status;
                rec->fault_cnt = server->dtc_table[i].fault_cnt;
                rec->max_fault_cnt = server->dtc_table[i].max_fault_cnt;
                if ((new_status & (uint8_t)SYN_UDS_DTC_STATUS_TEST_FAILED) != 0U) {
                    rec->occurrence_time = app_rtc_get_packed_now();
                }
            }
            (void)app_dtc_save_to_flash(server);
            printf("DTC 0x%06lX updated status to 0x%02X & saved to Flash\n",
                   (unsigned long)masked, (unsigned int)new_status);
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
#if APP_USE_BOOTLOADER
    /* Under FBL A/B partitioning, use Sector 4 (0x08020000, 128 KB) so Bank A/B stay free */
    uint32_t flash_start_addr = FBL_APP_SETTINGS_ADDR;
#else
    /* Standalone modbus: use Sector 5 (0x08040000, 256 KB physical sector) */
    uint32_t flash_start_addr = 0x08040000U;
#endif
    uint8_t sector_count = 1U;

    /* 1. Initialize wear-leveling store */
    syn_param_init(&g_param_store, flash_start_addr, sector_count, sizeof(AppSettings));

    /* 2. Load latest valid parameter record or set defaults */
    if (syn_param_load(&g_param_store, &g_settings) != SYN_OK) {
        printf("No valid settings found in Flash. Initializing defaults...\n");
        g_settings.boot_count = 1U;
        g_settings.baud_rate = 115200U;
        memset(g_settings.device_name, 0, sizeof(g_settings.device_name));
        memcpy(g_settings.device_name, "STM32F767_Dev", sizeof("STM32F767_Dev") - 1U);

        syn_param_save(&g_param_store, &g_settings);
    } else {
        printf("Settings loaded successfully! Boot count: %lu\n",
               (unsigned long)g_settings.boot_count);
		//printf("Settings loaded successfully! baud_rate: %u\n", g_settings.baud_rate);
		//printf("Settings loaded successfully! device_name: %s\n", g_settings.device_name);
        g_settings.boot_count++;
        syn_param_save(&g_param_store, &g_settings);
    }

	printf("\r\n");
}


