#include "can.h"
#include "tim.h"
#include "app.h"
#include "syn_aes_cmac.h"
#include "syn_isotp.h"
#include "syn_uds.h"
#if APP_ENABLE_AUTOSAR_NM
#include "AutoSarNm.h"
#include "NMmain.h"
#endif

#include <string.h>

#if APP_ENABLE_DEBUG_PRINTF
#include <stdio.h>
#define APP_LOG(...) printf(__VA_ARGS__)
#else
#define APP_LOG(...) ((void)0)
#endif

#define APP_ISOTP_BUF_SIZE      2048U
#define APP_RX_RING_SIZE        32U
#define APP_FUNC_REQ_ID         0x7DFU
#define APP_FLASH_DL_BASE       0x080C0000U /* STM32F767 Sector 7 (256 KB dedicated UDS slot) */
#define APP_FLASH_DL_END        0x08100000U

extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim2;

static SYN_ISOTP_Link isotp_link;
static SYN_UDS_Server g_uds;

static uint8_t rx_buffer[APP_ISOTP_BUF_SIZE];
static uint8_t tx_buffer[APP_ISOTP_BUF_SIZE];
static uint8_t s_req_payload[APP_ISOTP_BUF_SIZE];
static uint8_t s_resp_buf[APP_ISOTP_BUF_SIZE];
static uint8_t s_pending_resp[APP_ISOTP_BUF_SIZE];
static uint16_t s_pending_resp_len = 0U;
static bool s_pending_resp_active = false;
static uint32_t s_uds_us_accum = 0U;
static uint32_t s_seed_counter = 0U;

/* SPSC lock-free RX ring buffer written by CAN RX0 ISR and drained in main loop. */
static SYN_CAN_Frame s_rx_ring[APP_RX_RING_SIZE];
static volatile uint32_t s_rx_head = 0U;
static volatile uint32_t s_rx_tail = 0U;
static volatile uint32_t s_rx_overflow = 0U;

/* Register Data Identifiers (DIDs) */
static uint8_t g_vin_did[17] = "SYN1234567890ABCD";
static uint8_t g_battery_volts[2] = {0x00, 0x78}; /* 12.0 Volts */
static uint8_t g_Software_version[6] = "V1.0.0";  /* V1.0.0 */
#if APP_ENABLE_AUTOSAR_NM
static uint8_t g_nm_status_did[6] = {0U};
static uint8_t g_nm_kl15_did[1]   = {NM_KL15_START_ACTIVE};
#endif

#if APP_USE_BOOTLOADER
#if defined(__CC_ARM) || (defined(__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050))
#define APP_HDR_SECTION __attribute__((section(".app_header"), used))
#else
#define APP_HDR_SECTION __attribute__((section(".app_header"), used))
#endif

const SYN_FBL_AppHeaderBlock g_app_header_block APP_HDR_SECTION = {
    .hdr = {
        .magic         = FBL_HEADER_MAGIC,
        .version_major = (uint16_t)APP_VERSION_MAJOR,
        .version_minor = (uint16_t)APP_VERSION_MINOR,
        .version_patch = (uint16_t)APP_VERSION_PATCH,
        .reserved      = (uint16_t)(APP_SLOT_ID + 1U),
        .image_size    = 65536U,
        .crc32         = 0U,
        .image_state   = SYN_FBL_IMAGE_STATE_VALID,
        .padding       = {0xFFU, 0xFFU, 0xFFU}
    }
};

static SYN_FBL_BootMeta s_boot_meta;
static uint8_t s_fingerprint[9] = {0x26U, 0x01U, 0x01U, 'S', 'Y', 'N', 'A', 'P', 'P'};
static uint8_t s_slot_info[4];
static uint8_t s_stage_geom[8];
static bool     s_pending_fbl_jump = false;
static uint32_t s_fbl_jump_wait_us = 0U;
static uint32_t s_fbl_tx_idle_us = 0U;
static bool     s_app_comm_disabled = false;

static void app_write_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24U);
    p[1] = (uint8_t)(v >> 16U);
    p[2] = (uint8_t)(v >> 8U);
    p[3] = (uint8_t)v;
}
#endif

/* Dedicated 128-bit AES-CMAC key (distinct from dynamic SecurityAccess seeds). */
static const uint8_t g_aes128_secret_key[16] = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
                                                0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};

static void refresh_security_seed(void)
{
    uint32_t us = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t ms = HAL_GetTick();
    uint32_t seq = ++s_seed_counter;
    uint8_t entropy[16];
    uint8_t seed[16];

    memcpy(&entropy[0], &us, sizeof(us));
    memcpy(&entropy[4], &ms, sizeof(ms));
    memcpy(&entropy[8], &seq, sizeof(seq));
    entropy[12] = (uint8_t)(g_uds.active_seed_bytes[0] ^ (uint8_t)us);
    entropy[13] = (uint8_t)(g_uds.active_seed_bytes[5] ^ (uint8_t)(ms >> 8));
    entropy[14] = (uint8_t)(seq >> 8);
    entropy[15] = 0xA5U;

    (void)syn_aes_cmac(g_aes128_secret_key, entropy, sizeof(entropy), seed);
    (void)syn_uds_set_security_seed_bytes(&g_uds, seed);
}


/////////////////////////////Default confication///////////////////////////////////////////////////
/* 1. Service 0x83 AccessTimingParameter Callback (#95) */
static bool on_access_timing(SYN_UDS_AccessTimingType timing_type, uint16_t *p2_max_ms,
                             uint16_t *p2_star_max_10ms, void *ctx)
{
    (void)ctx;
    switch (timing_type) {
    case SYN_UDS_TIMING_READ_EXTENDED:
    case SYN_UDS_TIMING_READ_ACTIVE:
        if (p2_max_ms != NULL) *p2_max_ms = 50U;
        if (p2_star_max_10ms != NULL) *p2_star_max_10ms = 500U;
        return true;
    case SYN_UDS_TIMING_SET_TO_DEFAULT:
        if (p2_max_ms != NULL) *p2_max_ms = 50U;
        if (p2_star_max_10ms != NULL) *p2_star_max_10ms = 500U;
        return true;
    case SYN_UDS_TIMING_SET_TO_GIVEN:
        return (p2_max_ms != NULL && *p2_max_ms >= 10U);
    default:
        return false;
    }
}

/* 2. Service 0x84 SecuredDataTransmission Callback (#101) */
static bool on_secured_data(const uint8_t *in_data, uint16_t in_len, uint8_t *out_buf,
                            uint16_t max_out_len, uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (in_len == 0 || max_out_len < in_len) {
        return false;
    }
    /* Basic payload decryption / processing */
    for (uint16_t i = 0; i < in_len; i++) {
        out_buf[i] = in_data[i] ^ 0xAA;
    }
    *out_len = in_len;
    return true;
}

/* 3. Service 0x31 RoutineControl Callback (#104) */
static bool on_routine_control(uint8_t subfunction, uint16_t routine_id, const uint8_t *in_data,
                               uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                               uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)ctx;
    if (routine_id == 0x0201) { /* Example #1-3: Wiring Harness Intermittent Test */
        if (subfunction == 0x01) { /* startRoutine */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x32; /* routineStatusRecord: Started OK */
            *out_len = 1;
            return true;
        } else if (subfunction == 0x02) { /* stopRoutine */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x30; /* routineStatusRecord: Stopped OK */
            *out_len = 1;
            return true;
        } else if (subfunction == 0x03) { /* requestRoutineResults */
            if (max_out_len < 2) return false;
            out_buf[0] = 0x30; /* routineStatusRecord: Test Finished */
            out_buf[1] = 0x33; /* Result code: All harness signals OK */
            *out_len = 2;
            return true;
        }
    } else if (routine_id == 0x0202) { /* Example #4: Transmission Gear Calibration */
        if (subfunction == 0x01) { /* startRoutine with routineControlOption */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x00; /* Calibration started */
            *out_len = 1;
            return true;
        }
    }
    return false;
}

/* 4. Service 0x2F InputOutputControlByIdentifier Callback (#100)
 * syn_uds_sid_io_control already encodes resp_buf[1..3] = {did_hi, did_lo, control_opt};
 * write ONLY controlStatusRecord bytes into out_buf (&resp_buf[4]). */
static bool on_io_control(uint16_t did, uint8_t control_opt, const uint8_t *in_data,
                          uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                          uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (did == 0x9B00) { /* Example #1: Air Inlet Door Position */
        if (control_opt == 0x03 && in_len >= 1 && max_out_len >= 1) { /* shortTermAdjustment */
            out_buf[0] = in_data[0]; /* Apply requested door position % */
            *out_len = 1;
            return true;
        } else if (control_opt == 0x00 && max_out_len >= 1) { /* returnControlToECU */
            out_buf[0] = 0x50; /* ECU normal automatic mode (50%) */
            *out_len = 1;
            return true;
        } else if (control_opt == 0x01 && max_out_len >= 1) { /* resetToDefault */
            out_buf[0] = 0x00; /* Default position 0% */
            *out_len = 1;
            return true;
        } else if (control_opt == 0x02 && max_out_len >= 1) { /* freezeCurrentState */
            out_buf[0] = 0x1E; /* Frozen state 30% */
            *out_len = 1;
            return true;
        }
    } else if (did == 0x0155) { /* Example #2: EGR & IAC Composite Actuator Control */
        if (control_opt == 0x03 && in_len >= 5 && max_out_len >= 5) { /* shortTermAdjustment */
            memcpy(out_buf, in_data, 5); /* IAC Pintle, RPM, Pedal A/B, EGR Duty Cycle */
            *out_len = 5;
            return true;
        } else if (control_opt == 0x00 && max_out_len >= 5) { /* returnControlToECU */
            out_buf[0] = 0x0A;
            out_buf[1] = 0x07;
            out_buf[2] = 0xD0;
            out_buf[3] = 0x11;
            out_buf[4] = 0x20;
            *out_len = 5;
            return true;
        }
    }
    return false;
}

/* 5. Service 0x87 LinkControl Callback (#103)
 * uds_sid_link_control already encodes resp_buf[1] = subfunction. */
static bool on_link_control(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                            uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)out_buf; (void)max_out_len; (void)ctx;
    *out_len = 0U;

    if ((subfunction >= 0x01U) && (subfunction <= 0x03U)) {
        return true;
    }
    return false;
}

/* 6. Service 0x86 ResponseOnEvent Callback (#102) */
static bool on_response_on_event(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                                 uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                                 void *ctx)
{
    (void)ctx;
    if (max_out_len < 2 + in_len) return false;
    out_buf[0] = 0x01; /* numberOfIdentifiedEvents = 1 */
    out_buf[1] = (in_len >= 1) ? in_data[0] : 0x02; /* eventWindowTime (e.g. 0x08 = 80s or 0x02 = infinite) */
    if (in_len > 1) {
        memcpy(&out_buf[2], &in_data[1], in_len - 1); /* Echo eventTypeRecord & serviceToRespondToRecord */
        *out_len = 1 + in_len;
    } else {
        *out_len = 2;
    }
    (void)subfunction;
    return true;
}

/* 7. Service 0x24 ReadScalingDataByIdentifier Callback (#97) */
static bool on_scaling_data(uint16_t did, uint8_t *out_buf, uint16_t max_out_len,
                            uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (did == 0xF190 && max_out_len >= 2) { /* Example #1: VIN (0xF190) ASCII scaling */
        out_buf[0] = 0x6F; /* ASCII, 15 data bytes */
        out_buf[1] = 0x62; /* ASCII, 2 data bytes */
        *out_len = 2;
        return true;
    } else if (did == 0x0105 && max_out_len >= 9) { /* Example #2: Vehicle Speed (0x0105) Formula */
        out_buf[0] = 0x01; /* Unsigned numeric, 1 data byte */
        out_buf[1] = 0x95; /* Formula, 5 data bytes */
        out_buf[2] = 0x00; /* FormulaIdentifier: C0 * x + C1 */
        out_buf[3] = 0xE0; /* C0 high byte (75 * 10^-2) */
        out_buf[4] = 0x4B; /* C0 low byte */
        out_buf[5] = 0x00; /* C1 high byte (30 * 10^0) */
        out_buf[6] = 0x1E; /* C1 low byte */
        out_buf[7] = 0xA1; /* Unit/Format, 1 data byte */
        out_buf[8] = 0x30; /* Unit ID: km/h */
        *out_len = 9;
        return true;
    } else if (did == 0x0967 && max_out_len >= 3) { /* Example #3: Bit-mapped record (0x0967) */
        out_buf[0] = 0x22; /* BitMappedReportedWithoutMask, 2 data bytes */
        out_buf[1] = 0x03; /* DataRecord#1 validity mask */
        out_buf[2] = 0x43; /* DataRecord#2 validity mask */
        *out_len = 3;
        return true;
    }
    return false;
}

/* 8. Service 0x2A ReadDataByPeriodicIdentifier Callback (#99) */
static bool on_periodic_data(uint8_t mode, const uint8_t *in_data, uint16_t in_len,
                             uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                             void *ctx)
{
    (void)ctx;
    if (mode == 0x04) { /* stopSending */
        *out_len = 0;
        return true;
    }
    /* Periodic transmission modes: 0x01 = Slow, 0x02 = Medium, 0x03 = Fast */
    if (mode >= 0x01 && mode <= 0x03 && in_len >= 1) {
        uint8_t pdid = in_data[0];
        if (pdid == 0xE3 && max_out_len >= 5) { /* Example #1: Periodic DID 0xE3 (Engine parameters) */
            out_buf[0] = 0xA6; /* Engine Coolant Temp (ECT) */
            out_buf[1] = 0x66; /* Throttle Position (TP) */
            out_buf[2] = 0x07; /* Engine Speed RPM high */
            out_buf[3] = 0x50; /* Engine Speed RPM low */
            out_buf[4] = 0x00; /* Vehicle Speed Sensor (VSS) */
            *out_len = 5;
            return true;
        } else if (pdid == 0x24 && max_out_len >= 5) { /* Example #2: Periodic DID 0x24 (Electrical/Pressure) */
            out_buf[0] = 0x78; /* Battery Positive Voltage */
            out_buf[1] = 0x64; /* Manifold Absolute Pressure (MAP) */
            out_buf[2] = 0x12; /* Mass Air Flow (MAF) */
            out_buf[3] = 0x60; /* Barometric Pressure */
            out_buf[4] = 0x32; /* Calculated Load */
            *out_len = 5;
            return true;
        }
    }
    *out_len = 0;
    return true;
}

/* 9. Service 0x2C DynamicallyDefineDataIdentifier Callback (#98)
 * uds_sid_dynamic_did already encodes resp_buf[1..3] = {subfunction, dyn_did_hi, dyn_did_lo}. */
static bool on_dynamic_did(uint8_t subfunction, uint16_t dyn_did, const uint8_t *in_data,
                           uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                           uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)out_buf; (void)max_out_len; (void)ctx;
    *out_len = 0U;

    if (subfunction == 0x01) { /* defineByIdentifier */
        return (dyn_did == 0xF301 || dyn_did == 0xF302);
    } else if (subfunction == 0x02) { /* defineByMemoryAddress */
        return (dyn_did == 0xF302);
    } else if (subfunction == 0x03) { /* clearDynamicallyDefinedDataIdentifier */
        return (dyn_did == 0xF303 || dyn_did == 0xF301 || dyn_did == 0xF302);
    }
    return false;
}

/* Simulated Memory Region (RAM sandbox buffer backed safely by s_ram_buffer) */
#define RAM_BASE_ADDRESS  0x20000000U
#define RAM_BUFFER_SIZE   1024U
static uint8_t s_ram_buffer[RAM_BUFFER_SIZE];

static bool addr_range_valid(uint32_t addr, uint32_t size, uint32_t base, uint32_t end)
{
    return (size > 0U) && (addr >= base) && (addr < end) && (size <= (end - addr));
}

/**
 * @brief UDS Service 0x23 (Read), 0x3D (Write) & 0x36 Memory Handler with safe bounds and Sector 7 slot
 */
static bool on_uds_memory_access(bool is_write, uint32_t address, uint32_t size,
                                 uint8_t *buffer, void *ctx)
{
    (void)ctx;
    if ((buffer == NULL) || (size == 0U)) {
        return false;
    }

    /* RAM Range (0x20000000..0x20000400): backed safely by s_ram_buffer (never overwrites live RAM) */
    if (addr_range_valid(address, size, RAM_BASE_ADDRESS, RAM_BASE_ADDRESS + RAM_BUFFER_SIZE)) {
        uint32_t offset = address - RAM_BASE_ADDRESS;
        if (is_write) {
            memcpy(&s_ram_buffer[offset], buffer, size);
        } else {
            memcpy(buffer, &s_ram_buffer[offset], size);
        }
        return true;
    }

    /* STM32F767 Flash: reads permitted across 0x08000000..0x08100000; writes restricted to Sector 7 */
    if (!is_write) {
        if (addr_range_valid(address, size, 0x08000000U, APP_FLASH_DL_END)) {
            memcpy(buffer, (const void *)address, size);
            return true;
        }
        return false;
    }

#if APP_USE_BOOTLOADER
    /* Under FBL A/B partitioning, Flash writes are exclusively handled by Bootloader Phase #2. */
    return false;
#else
    if (addr_range_valid(address, size, APP_FLASH_DL_BASE, APP_FLASH_DL_END)) {
        if (address == APP_FLASH_DL_BASE) {
            uint32_t sector = get_stm32f767_sector(address);
            FLASH_EraseInitTypeDef erase_init = {
                .TypeErase = FLASH_TYPEERASE_SECTORS,
                .Sector = sector,
                .NbSectors = 1U,
                .VoltageRange = FLASH_VOLTAGE_RANGE_3
            };
            uint32_t sector_error = 0U;

            HAL_FLASH_Unlock();
            if (HAL_FLASHEx_Erase(&erase_init, &sector_error) != HAL_OK) {
                HAL_FLASH_Lock();
                return false;
            }
            HAL_FLASH_Lock();
        }
        return (syn_port_flash_write_word(address, buffer, (size_t)size) == SYN_OK);
    }

    return false;
#endif
}

static void on_ecu_reset(uint8_t reset_type, void *ctx)
{
    (void)ctx;
    switch (reset_type) {
    case SYN_UDS_RESET_HARD:
        APP_LOG("on hardReset\r\n");
        NVIC_SystemReset();
        break;
    case SYN_UDS_RESET_KEY_OFF_ON:
        APP_LOG("on keyOffOnReset\r\n");
        NVIC_SystemReset();
        break;
    case SYN_UDS_RESET_SOFT:
        APP_LOG("on softReset\r\n");
        NVIC_SystemReset();
        break;
    case SYN_UDS_RESET_ENABLE_RAPID_POWER_SHUTDOWN:
    case SYN_UDS_RESET_DISABLE_RAPID_POWER_SHUTDOWN:
    default:
        break;
    }
}

/* Custom session transition guard callback */
static bool oem_session_transition_policy(SYN_UDS_Session from, SYN_UDS_Session to, void *ctx)
{
    (void)ctx;
    
    /* 1. Self-transitions (DEFAULT -> DEFAULT, PROGRAMMING -> PROGRAMMING, etc.) are allowed */
    if (from == to) {
        return true;
    }
    
    /* 2. Default Session cannot jump directly to Programming (must enter Extended first) */
    if (from == SYN_UDS_SESSION_DEFAULT && to == SYN_UDS_SESSION_PROGRAMMING) {
        return false;
    }
    
    /* 3. Programming Session cannot jump directly to Extended (must revert to Default first) */
    if (from == SYN_UDS_SESSION_PROGRAMMING && to == SYN_UDS_SESSION_EXTENDED) {
        return false;
    }

#if APP_ENABLE_AUTOSAR_NM
    if (to == SYN_UDS_SESSION_DEFAULT) {
        NM_SetNormalCommEnabled(1U, 1U);
        NM_SetNmCommEnabled(1U, 1U);
    }
#endif

#if APP_USE_BOOTLOADER
    /* 4. Phase #1 -> Phase #2: Extended -> Programming triggers deferred FBL handover reset */
    if ((from == SYN_UDS_SESSION_EXTENDED) && (to == SYN_UDS_SESSION_PROGRAMMING)) {
        s_pending_fbl_jump = true;
        s_fbl_jump_wait_us = 0U;
        s_fbl_tx_idle_us = 0U;
    }
    if (to == SYN_UDS_SESSION_DEFAULT) {
        s_app_comm_disabled = false;
    }
#endif

    return true; /* Allow all other session transitions */
}


static bool my_auth_handler(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                           uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                           void *ctx)
{
    (void)in_data;
    (void)in_len;
    (void)ctx;
    switch (subfunction) {
    case 0x00: /* deAuthenticate */
        *out_len = 0U;
        return true;
    case 0x05: /* getChallenge */
        if (max_out_len < 2U) {
            return false;
        }
        out_buf[0] = 0xAAU;
        out_buf[1] = 0xBBU;
        *out_len = 2U;
        return true;
    default:
        return false;
    }
}



static void on_clear_dtc(uint32_t group_of_dtc, void *ctx)
{
    app_dtc_on_clear((SYN_UDS_Server *)ctx, group_of_dtc);
}

/* Option 2: Full Custom DTC Callback Engine with stm32_dtc_manager_demo 0x01/0x02/0x03/0x04/0x06/0x0A + 0x14 */
static bool my_custom_dtc_handler(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                                  uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                                  void *ctx)
{
    SYN_UDS_Server *server = (SYN_UDS_Server *)ctx;
    if ((server == NULL) || (out_buf == NULL) || (out_len == NULL)) {
        return false;
    }

    uint8_t dtc_count = 0U;
    const ApplicationDTCRecord *dtc_db = app_dtc_get_table(&dtc_count);
    uint16_t count = dtc_count;

    switch (subfunction) {
    /* 0x01: reportNumberOfDTCByStatusMask (from stm32_dtc_manager_demo) */
    /* 0x11: reportNumberOfMirrorMemoryDTCByStatusMask */
    /* 0x12: reportNumberOfEmissionsOBDDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_NUMBER_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_NUMBER_MIRROR_MEMORY_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_NUMBER_EMISSIONS_OBD_BY_STATUS_MASK: {
        if ((in_len < 1U) || (max_out_len < 4U)) {
            return false;
        }
        uint8_t mask = in_data[0];
        uint16_t match_cnt = 0U;

        for (uint8_t i = 0U; i < dtc_count; i++) {
            uint8_t status = 0U;
            if (syn_uds_dtc_get_status(server, dtc_db[i].dtc_code, &status)) {
                if ((status & mask) != 0U) {
                    match_cnt++;
                }
            }
        }

        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = SYN_UDS_DTC_FORMAT_ISO14229_1;
        out_buf[2] = (uint8_t)(match_cnt >> 8);
        out_buf[3] = (uint8_t)(match_cnt & 0xFFU);
        *out_len = 4U;
        return true;
    }

    /* 0x02: reportDTCByStatusMask (from stm32_dtc_manager_demo) */
    /* 0x0F: reportMirrorMemoryDTCByStatusMask */
    /* 0x13: reportEmissionsOBDDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_MIRROR_MEMORY_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_EMISSIONS_OBD_BY_STATUS_MASK: {
        if ((in_len < 1U) || (max_out_len < 1U)) {
            return false;
        }
        uint8_t mask = in_data[0];
        uint16_t offset = 0U;

        out_buf[offset++] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;

        for (uint8_t i = 0U; i < dtc_count; i++) {
            uint8_t status = 0U;
            if (syn_uds_dtc_get_status(server, dtc_db[i].dtc_code, &status)) {
                if ((status & mask) != 0U) {
                    if ((offset + 4U) > max_out_len) {
                        break;
                    }
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 16);
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 8);
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code & 0xFFU);
                    out_buf[offset++] = status;
                }
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x03: reportDTCSnapshotIdentification (from stm32_dtc_manager_demo) */
    case SYN_UDS_DTC_REPORT_SNAPSHOT_IDENTIFICATION: {
        if (max_out_len < 1U) {
            return false;
        }
        uint16_t offset = 0U;

        for (uint8_t i = 0U; i < dtc_count; i++) {
            for (uint8_t s = 0U; s < DTC_MAX_SNAPSHOT_RECORDS; s++) {
                if (dtc_db[i].snapshots[s].captured) {
                    if ((offset + 4U) > max_out_len) {
                        break;
                    }
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 16);
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 8);
                    out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code & 0xFFU);
                    out_buf[offset++] = dtc_db[i].snapshots[s].record_num;
                }
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x04: reportDTCSnapshotRecordByDTCNumber (ISO 14229-1 Table 258, from stm32_dtc_manager_demo) */
    case SYN_UDS_DTC_REPORT_SNAPSHOT_RECORD_BY_DTC: {
        if ((in_len < 4U) || (max_out_len < 4U)) {
            return false;
        }
        uint32_t req_dtc = ((uint32_t)in_data[0] << 16) | ((uint32_t)in_data[1] << 8) | in_data[2];
        uint8_t req_rec_num = in_data[3];

        ApplicationDTCRecord *rec = app_dtc_find_record(req_dtc);
        if (rec == NULL) {
            return false;
        }

        uint8_t status = 0U;
        if (!syn_uds_dtc_get_status(server, req_dtc, &status)) {
            return false;
        }

        uint16_t offset = 0U;
        out_buf[offset++] = (uint8_t)(req_dtc >> 16);
        out_buf[offset++] = (uint8_t)(req_dtc >> 8);
        out_buf[offset++] = (uint8_t)(req_dtc & 0xFFU);
        out_buf[offset++] = status;

        for (uint8_t s = 0U; s < DTC_MAX_SNAPSHOT_RECORDS; s++) {
            if (rec->snapshots[s].captured &&
                ((req_rec_num == 0xFFU) || (rec->snapshots[s].record_num == req_rec_num))) {
                /* Snapshot Record: record_num (1), num_dids (1), DID 0x0100 (2), voltage_mv (2) */
                if ((offset + 6U) > max_out_len) {
                    break;
                }
                out_buf[offset++] = rec->snapshots[s].record_num;
                out_buf[offset++] = 0x01U; /* 1 DID record included */
                out_buf[offset++] = 0x01U; /* DID 0x0100 high */
                out_buf[offset++] = 0x00U; /* DID 0x0100 low */
                out_buf[offset++] = (uint8_t)(rec->snapshots[s].voltage_mv >> 8);
                out_buf[offset++] = (uint8_t)(rec->snapshots[s].voltage_mv & 0xFFU);
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x05: reportDTCStoredDataByRecordNumber */
    case SYN_UDS_DTC_REPORT_STORED_DATA_BY_RECORD_NUM: {
        if (max_out_len < 1) return false;
        out_buf[0] = (in_len >= 1) ? in_data[0] : 0x01U;
        *out_len = 1;
        return true;
    }

    /* 0x06: reportDTCExtDataRecordByDTCNumber (ISO 14229-1 Table 260, from stm32_dtc_manager_demo) */
    /* 0x10: reportMirrorMemoryDTCExtDataRecordByDTCNumber */
    case SYN_UDS_DTC_REPORT_EXT_DATA_RECORD_BY_DTC:
    case SYN_UDS_DTC_REPORT_MIRROR_MEMORY_EXT_DATA: {
        if ((in_len < 4U) || (max_out_len < 4U)) {
            return false;
        }
        uint32_t req_dtc = ((uint32_t)in_data[0] << 16) | ((uint32_t)in_data[1] << 8) | in_data[2];
        uint8_t req_rec_num = in_data[3];

        ApplicationDTCRecord *rec = app_dtc_find_record(req_dtc);
        if (rec == NULL) {
            return false;
        }

        uint8_t status = 0U;
        if (!syn_uds_dtc_get_status(server, req_dtc, &status)) {
            return false;
        }

        uint16_t offset = 0U;
        out_buf[offset++] = (uint8_t)(req_dtc >> 16);
        out_buf[offset++] = (uint8_t)(req_dtc >> 8);
        out_buf[offset++] = (uint8_t)(req_dtc & 0xFFU);
        out_buf[offset++] = status;

        uint8_t aging_cnt = rec->aging_cnt;
        int8_t fdc = rec->fault_cnt;
        int8_t max_fdc = rec->max_fault_cnt;
        (void)syn_uds_dtc_get_aging_counter(server, req_dtc, &aging_cnt);
        (void)syn_uds_dtc_get_fault_counter(server, req_dtc, &fdc);
        (void)syn_uds_dtc_get_max_fault_counter(server, req_dtc, &max_fdc);

        AppRtcDateTime occ_dt;
        app_rtc_unpack_timestamp(rec->occurrence_time, &occ_dt);
        uint8_t occ_yy = (occ_dt.year >= 2000U) ? (uint8_t)(occ_dt.year - 2000U) : 0U;

        /* Extended Data Record 0x01: 2-byte occurrence counter */
        if ((req_rec_num == 0xFFU) || (req_rec_num == 0x01U)) {
            if ((offset + 3U) <= max_out_len) {
                out_buf[offset++] = 0x01U; /* Record Number 0x01 */
                out_buf[offset++] = (uint8_t)(rec->occurrence_cnt >> 8);
                out_buf[offset++] = (uint8_t)(rec->occurrence_cnt & 0xFFU);
            }
        }
        /* Extended Data Record 0x02: 1-byte aging counter */
        if ((req_rec_num == 0xFFU) || (req_rec_num == 0x02U)) {
            if ((offset + 2U) <= max_out_len) {
                out_buf[offset++] = 0x02U; /* Record Number 0x02 */
                out_buf[offset++] = aging_cnt;
            }
        }
        /* Extended Data Record 0x03: 1-byte current Fault Detection Counter (-128..+127) */
        if ((req_rec_num == 0xFFU) || (req_rec_num == 0x03U)) {
            if ((offset + 2U) <= max_out_len) {
                out_buf[offset++] = 0x03U; /* Record Number 0x03 */
                out_buf[offset++] = (uint8_t)fdc;
            }
        }
        /* Extended Data Record 0x04: 1-byte highest Fault Detection Counter (-128..+127) */
        if ((req_rec_num == 0xFFU) || (req_rec_num == 0x04U)) {
            if ((offset + 2U) <= max_out_len) {
                out_buf[offset++] = 0x04U; /* Record Number 0x04 */
                out_buf[offset++] = (uint8_t)max_fdc;
            }
        }
        /* Extended Data Record 0x05: 6-byte RTC occurrence timestamp (YY MM DD hh mm ss) */
        if ((req_rec_num == 0xFFU) || (req_rec_num == 0x05U)) {
            if ((offset + 7U) <= max_out_len) {
                out_buf[offset++] = 0x05U; /* Record Number 0x05 */
                out_buf[offset++] = occ_yy;
                out_buf[offset++] = occ_dt.month;
                out_buf[offset++] = occ_dt.day;
                out_buf[offset++] = occ_dt.hour;
                out_buf[offset++] = occ_dt.minute;
                out_buf[offset++] = occ_dt.second;
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x07: reportNumberOfDTCBySeverityMaskRecord */
    case SYN_UDS_DTC_REPORT_NUMBER_BY_SEVERITY_MASK: {
        if (max_out_len < 4) return false;
        uint8_t sev_mask = (in_len >= 1) ? in_data[0] : 0xFFU;
        uint8_t stat_mask = (in_len >= 2) ? in_data[1] : 0xFFU;
        uint16_t match_cnt = 0;
        if (server != NULL) {
            for (uint8_t i = 0; i < server->dtc_count; i++) {
                if (((server->dtc_table[i].severity & sev_mask) != 0U) &&
                    ((server->dtc_table[i].status & stat_mask) != 0U)) match_cnt++;
            }
        } else {
            match_cnt = count;
        }

        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = SYN_UDS_DTC_FORMAT_ISO14229_1;
        out_buf[2] = (uint8_t)(match_cnt >> 8);
        out_buf[3] = (uint8_t)(match_cnt & 0xFF);
        *out_len = 4;
        return true;
    }

    /* 0x08: reportDTCBySeverityMaskRecord */
    case SYN_UDS_DTC_REPORT_BY_SEVERITY_MASK: {
        if (max_out_len < 7) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x20U; out_buf[2] = 0x00U;
        out_buf[3] = 0x12U; out_buf[4] = 0x34U; out_buf[5] = 0x56U; out_buf[6] = 0x24U;
        *out_len = 7;
        return true;
    }

    /* 0x09: reportSeverityInformationOfDTC */
    case SYN_UDS_DTC_REPORT_SEVERITY_INFO: {
        if (max_out_len < 6) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;

        out_buf[0] = 0x20U; out_buf[1] = 0x00U;
        out_buf[2] = dtc_h; out_buf[3] = dtc_m; out_buf[4] = dtc_l;
        out_buf[5] = 0x24U;
        *out_len = 6;
        return true;
    }

    /* 0x0A: reportSupportedDTC (from stm32_dtc_manager_demo) */
    /* 0x15: reportDTCWithPermanentStatus */
    case SYN_UDS_DTC_REPORT_SUPPORTED:
    case SYN_UDS_DTC_REPORT_WITH_PERMANENT_STATUS: {
        if (max_out_len < 1U) {
            return false;
        }
        uint16_t offset = 0U;
        out_buf[offset++] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;

        for (uint8_t i = 0U; i < dtc_count; i++) {
            uint8_t status = 0U;
            if (syn_uds_dtc_get_status(server, dtc_db[i].dtc_code, &status)) {
                if ((subfunction == SYN_UDS_DTC_REPORT_WITH_PERMANENT_STATUS) &&
                    ((status & (uint8_t)SYN_UDS_DTC_STATUS_CONFIRMED_DTC) == 0U)) {
                    continue;
                }
                if ((offset + 4U) > max_out_len) {
                    break;
                }
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 16);
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 8);
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code & 0xFFU);
                out_buf[offset++] = status;
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x0B: reportFirstTestFailedDTC */
    /* 0x0C: reportFirstConfirmedDTC */
    /* 0x0D: reportMostRecentTestFailedDTC */
    /* 0x0E: reportMostRecentConfirmedDTC */
    case SYN_UDS_DTC_REPORT_FIRST_TEST_FAILED:
    case SYN_UDS_DTC_REPORT_FIRST_CONFIRMED:
    case SYN_UDS_DTC_REPORT_MOST_RECENT_TEST_FAILED:
    case SYN_UDS_DTC_REPORT_MOST_RECENT_CONFIRMED: {
        if (max_out_len < 5) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x12U; out_buf[2] = 0x34U; out_buf[3] = 0x56U; out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    /* 0x14: reportDTCFaultDetectionCounter (ISO 14229-1 Table 273) */
    case SYN_UDS_DTC_REPORT_FAULT_DETECTION_COUNTER: {
        if (in_len != 0U) {
            return false;
        }
        uint16_t offset = 0U;
        for (uint8_t i = 0U; i < dtc_count; i++) {
            int8_t fdc = 0;
            if (syn_uds_dtc_get_fault_counter(server, dtc_db[i].dtc_code, &fdc)) {
                if ((offset + 4U) > max_out_len) {
                    break;
                }
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 16);
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code >> 8);
                out_buf[offset++] = (uint8_t)(dtc_db[i].dtc_code & 0xFFU);
                out_buf[offset++] = (uint8_t)fdc;
            }
        }
        *out_len = offset;
        return true;
    }

    /* 0x16: reportDTCExtDataRecordByRecordNumber */
    case SYN_UDS_DTC_REPORT_EXT_DATA_RECORD_BY_RECORD_NUM: {
        if (max_out_len < 1) return false;
        out_buf[0] = (in_len >= 1) ? in_data[0] : 0x01U;
        *out_len = 1;
        return true;
    }

    /* 0x17: reportUserDefMemoryDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_BY_STATUS_MASK: {
        if (max_out_len < 2) return false;
        uint8_t mem_sel = (in_len >= 2) ? in_data[1] : 0x01U;
        out_buf[0] = mem_sel;
        out_buf[1] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        *out_len = 2;
        return true;
    }

    /* 0x18: reportUserDefMemoryDTCSnapshotRecordByDTCNumber */
    /* 0x19: reportUserDefMemoryDTCExtDataRecordByDTCNumber */
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_SNAPSHOT_BY_DTC:
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_EXT_DATA_BY_DTC: {
        if (max_out_len < 5) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;
        uint8_t mem_sel = (in_len >= 5) ? in_data[4] : 0x01U;

        out_buf[0] = mem_sel;
        out_buf[1] = dtc_h; out_buf[2] = dtc_m; out_buf[3] = dtc_l;
        out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    /* 0x42: reportWWHOBDDTCByMaskRecord */
    case SYN_UDS_DTC_REPORT_WWH_OBD_BY_MASK_RECORD: {
        if (max_out_len < 2) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = (in_len >= 5) ? in_data[4] : 0x01U;
        *out_len = 2;
        return true;
    }

    /* 0x55: reportWWHOBDDTCWithPermanentStatus */
    case SYN_UDS_DTC_REPORT_WWH_OBD_WITH_PERMANENT_STATUS: {
        if (max_out_len < 5) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x12U; out_buf[2] = 0x34U; out_buf[3] = 0x56U; out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    default:
        return false;
    }
}



/* Define the CommunicationControl (0x28) Callback Handler */
static bool my_comm_control_callback(SYN_UDS_CommControlType control_type,
                                      uint8_t comm_type,
                                      void *ctx)
{
    (void)ctx;

    APP_LOG("CommunicationControl: sub=0x%02X commType=0x%02X\n", control_type, comm_type);

#if APP_ENABLE_AUTOSAR_NM
    uint8_t rx_en = 1U;
    uint8_t tx_en = 1U;
    switch (control_type) {
    case SYN_UDS_COMM_ENABLE_RX_AND_TX:
    case SYN_UDS_COMM_ENABLE_RX_TX_ENHANCED:
        rx_en = 1U;
        tx_en = 1U;
        break;
    case SYN_UDS_COMM_ENABLE_RX_DISABLE_TX:
    case SYN_UDS_COMM_ENABLE_RX_ENHANCED:
        rx_en = 1U;
        tx_en = 0U;
        break;
    case SYN_UDS_COMM_DISABLE_RX_ENABLE_TX:
        rx_en = 0U;
        tx_en = 1U;
        break;
    case SYN_UDS_COMM_DISABLE_RX_AND_TX:
        rx_en = 0U;
        tx_en = 0U;
        break;
    default:
        return false;
    }
    if ((comm_type == 0x01U) || (comm_type == 0x03U)) {
        NM_SetNormalCommEnabled(rx_en, tx_en);
#if APP_USE_BOOTLOADER
        s_app_comm_disabled = ((rx_en == 0U) && (tx_en == 0U));
#endif
    }
    if ((comm_type == 0x02U) || (comm_type == 0x03U)) {
        NM_SetNmCommEnabled(rx_en, tx_en);
    }
#if APP_USE_BOOTLOADER
    (void)s_app_comm_disabled;
#endif
    return true;
#else
    (void)comm_type;
    switch (control_type) {
    case SYN_UDS_COMM_ENABLE_RX_AND_TX:
    case SYN_UDS_COMM_ENABLE_RX_TX_ENHANCED:
    case SYN_UDS_COMM_ENABLE_RX_ENHANCED:
#if APP_USE_BOOTLOADER
        s_app_comm_disabled = false;
#endif
        return true;
    case SYN_UDS_COMM_ENABLE_RX_DISABLE_TX:
    case SYN_UDS_COMM_DISABLE_RX_ENABLE_TX:
    case SYN_UDS_COMM_DISABLE_RX_AND_TX:
#if APP_USE_BOOTLOADER
        s_app_comm_disabled = (control_type == SYN_UDS_COMM_DISABLE_RX_AND_TX);
        (void)s_app_comm_disabled;
#endif
        return true;
    default:
        return false;
    }
#endif
}



#if 0
		uint32_t dtc_val;
		if (syn_uds_dtc_from_str("B111717", &dtc_val)) //parses "B111717" to 0x911717U
		{
			//syn_uds_register_dtc(&g_uds, dtc_val, 0x09U, 0x00U);
			printf("dtc_val :0x%04x\r\n",dtc_val);
		}
		
		char buf[8];
		syn_uds_dtc_to_str(0x911717U, buf, sizeof(buf));//formats 0x911717U to "B111717"
		/* formatted is now "B111717" */
#endif


/**< set uds did */
void syn_uds_set_did(void)
{
    /* Register Data Identifiers (DIDs) */
    syn_uds_register_did(&g_uds, 0xF190U, g_vin_did, sizeof(g_vin_did), true); /* VIN */
    syn_uds_register_did(&g_uds, 0x0100U, g_battery_volts, sizeof(g_battery_volts),true); /* Batt Volts (RW) */
    syn_uds_register_did(&g_uds, 0xF180U, g_Software_version, sizeof(g_Software_version),true);/* Software version */
#if APP_ENABLE_AUTOSAR_NM
    syn_uds_register_did(&g_uds, 0xF194U, g_nm_status_did, sizeof(g_nm_status_did), false);
    syn_uds_register_did(&g_uds, 0xF195U, g_nm_kl15_did, sizeof(g_nm_kl15_did), true);
#endif
#if APP_USE_BOOTLOADER
    syn_uds_register_did(&g_uds, 0xF184U, s_fingerprint, sizeof(s_fingerprint), true);
    syn_uds_register_did(&g_uds, 0xF18AU, s_slot_info, sizeof(s_slot_info), false);
    syn_uds_register_did(&g_uds, 0xF18BU, s_stage_geom, sizeof(s_stage_geom), false);
#endif
}


void isotp_app_init(void)
{
#if APP_USE_BOOTLOADER
    /* Keep .app_header linked and confirm trial boot in Sector 3 BootMeta */
    (void)g_app_header_block.hdr.magic;
    (void)fbl_app_confirm_running_slot((uint8_t)APP_SLOT_ID, &s_boot_meta);
    memcpy(g_vin_did, s_boot_meta.vin, sizeof(g_vin_did));
    memcpy(s_fingerprint, s_boot_meta.fingerprint, sizeof(s_fingerprint));

    g_Software_version[0] = (uint8_t)'V';
    g_Software_version[1] = (uint8_t)('0' + (APP_VERSION_MAJOR % 10U));
    g_Software_version[2] = (uint8_t)'.';
    g_Software_version[3] = (uint8_t)('0' + (APP_VERSION_MINOR % 10U));
    g_Software_version[4] = (uint8_t)'.';
    g_Software_version[5] = (uint8_t)('0' + (APP_VERSION_PATCH % 10U));

    uint8_t staging_slot = fbl_get_staging_slot(&s_boot_meta, (uint8_t)APP_SLOT_ID);
    s_slot_info[0] = (uint8_t)APP_SLOT_ID;
    s_slot_info[1] = staging_slot;
    s_slot_info[2] = s_boot_meta.pending_slot;
    s_slot_info[3] = s_boot_meta.confirmed;
    app_write_be32(&s_stage_geom[0], fbl_slot_base(staging_slot));
    app_write_be32(&s_stage_geom[4], FBL_BANK_SIZE);
    s_pending_fbl_jump = false;
    s_fbl_jump_wait_us = 0U;
    s_fbl_tx_idle_us = 0U;
    s_app_comm_disabled = false;
#endif

    CAN_Filter_Config();

    /* Configure CubeMX 1 MHz TIM2 as a free-running 32-bit 1 us counter for sub-ms STmin. */
    __HAL_TIM_SET_AUTORELOAD(&htim2, 0xFFFFFFFFU);
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    (void)HAL_TIM_Base_Start(&htim2);

    /* Rx CAN ID: 0x7E0 (tester request), Tx CAN ID: 0x7E8 (ECU response) */
    syn_isotp_init(&isotp_link, 0x7E0U, 0x7E8U,
                   rx_buffer, sizeof(rx_buffer),
                   tx_buffer, sizeof(tx_buffer));

    syn_isotp_set_timeouts(&isotp_link, 1000U, 1000U);
    syn_isotp_set_fc_params(&isotp_link, 8U, 0U);
    syn_isotp_set_wft_max(&isotp_link, SYN_ISOTP_DEFAULT_WFT_MAX);

    (void)syn_uds_init(&g_uds);
    /* Register 0x10 session handler during initialization */
    syn_uds_set_session_transition_handler(&g_uds, oem_session_transition_policy, NULL);
    /* Register 0x11 ECU reset handler (50ms post-TX wait window) */
    syn_uds_set_reset_handler(&g_uds, on_ecu_reset, NULL);
    syn_uds_set_reset_wait_ms(&g_uds, 50U);

    /* 0x27 Register AES-CMAC-128 security key and dynamic initial seed */
    (void)syn_uds_enable_aes128_security(&g_uds, g_aes128_secret_key);
    refresh_security_seed();

    /* Register service callbacks */
    (void)syn_uds_register_comm_control(&g_uds, my_comm_control_callback, NULL);
    (void)syn_uds_register_auth_handler(&g_uds, my_auth_handler, NULL);
    (void)syn_uds_register_access_timing(&g_uds, on_access_timing, NULL);
    (void)syn_uds_register_secured_data(&g_uds, on_secured_data, NULL);
    (void)syn_uds_register_routine_control(&g_uds, on_routine_control, NULL);
    (void)syn_uds_register_io_control(&g_uds, on_io_control, NULL);
    (void)syn_uds_register_link_control(&g_uds, on_link_control, NULL);
    (void)syn_uds_register_roe_handler(&g_uds, on_response_on_event, NULL);
    (void)syn_uds_register_scaling_data_handler(&g_uds, on_scaling_data, NULL);
    (void)syn_uds_register_periodic_data_handler(&g_uds, on_periodic_data, NULL);
    (void)syn_uds_register_dynamic_did_handler(&g_uds, on_dynamic_did, NULL);
    (void)syn_uds_register_memory_handler(&g_uds, on_uds_memory_access, NULL);

    /* 0x22 Register Data Identifiers (DIDs) */
    syn_uds_set_did();
    /* 1 ms timer-driven software clock for DTC occurrence timestamps + 0x14/0x19 DTC manager */
    app_rtc_init();
    app_rtc_usart3_init();
    syn_uds_set_dtc(&g_uds);
    (void)syn_uds_register_clear_dtc_handler(&g_uds, on_clear_dtc, &g_uds);
    (void)syn_uds_register_dtc_handler(&g_uds, my_custom_dtc_handler, &g_uds);

    /* Configure UDS session & security masks */
    syn_uds_service_session_security();

#if APP_ENABLE_AUTOSAR_NM
    NM_STM32_Init();
    g_nm_kl15_did[0] = NM_GetKL15();
    NM_GetDiagStatusBytes(g_nm_status_did);
#endif

#if APP_USE_BOOTLOADER
    /* Phase #3 after OTA reset: resume in ExtendedSession for 0x28 0x00 -> 0x85 0x01 -> 0x10 0x01 */
    if (fbl_handover_consume() == FBL_HANDOVER_POST_PROG) {
        g_uds.session = SYN_UDS_SESSION_EXTENDED;
        g_uds.s3_timer_ms = SYN_UDS_S3_TIMEOUT_MS;
    }
#endif
}

void syn_uds_service_session_security(void)
{
#if APP_DEMO_OPEN_ACCESS
    static const uint8_t all_sids[] = {
        0x10U, 0x11U, 0x14U, 0x19U, 0x22U, 0x23U, 0x24U, 0x27U, 0x28U,
        0x29U, 0x2AU, 0x2CU, 0x2EU, 0x2FU, 0x31U, 0x34U, 0x35U, 0x36U,
        0x37U, 0x38U, 0x3DU, 0x3EU, 0x83U, 0x84U, 0x85U, 0x86U, 0x87U
    };
    for (size_t i = 0U; i < (sizeof(all_sids) / sizeof(all_sids[0])); i++) {
        (void)syn_uds_set_service_session_mask(&g_uds, all_sids[i], SYN_UDS_SESSION_MASK_ALL);
        (void)syn_uds_set_service_security_mask(&g_uds, all_sids[i], SYN_UDS_SECURITY_MASK_ALL);
    }
#else
    const uint8_t non_default_mask =
        (uint8_t)(SYN_UDS_SESSION_MASK_PROGRAMMING | SYN_UDS_SESSION_MASK_EXTENDED);

    /* Default/All-session open diagnostic services */
    (void)syn_uds_set_service_session_mask(&g_uds, 0x10U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x11U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x14U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x19U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x22U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x24U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x29U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x3EU, SYN_UDS_SESSION_MASK_ALL);

    /* SecurityAccess allowed only in Programming / Extended sessions */
    (void)syn_uds_set_service_session_mask(&g_uds, 0x27U, non_default_mask);
    (void)syn_uds_set_service_security_mask(&g_uds, 0x27U, SYN_UDS_SECURITY_MASK_ALL);

    /* Privileged session-gated services (Extended / Programming) */
    (void)syn_uds_set_service_session_mask(&g_uds, 0x28U, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x2AU, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x2CU, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x83U, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x84U, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x85U, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x86U, non_default_mask);
    (void)syn_uds_set_service_session_mask(&g_uds, 0x87U, non_default_mask);

    /* Privileged session + Level 1 security-gated write / flash / I/O services */
    static const uint8_t secured_sids[] = {
        0x23U, 0x2EU, 0x2FU, 0x31U, 0x34U, 0x35U, 0x36U, 0x37U, 0x38U, 0x3DU
    };
    for (size_t i = 0U; i < (sizeof(secured_sids) / sizeof(secured_sids[0])); i++) {
        (void)syn_uds_set_service_session_mask(&g_uds, secured_sids[i], non_default_mask);
        (void)syn_uds_set_service_security_mask(&g_uds, secured_sids[i],
                                                SYN_UDS_SECURITY_MASK_LEVEL_1);
    }
#endif
}

static bool rx_ring_pop(SYN_CAN_Frame *out)
{
    uint32_t tail = s_rx_tail;
    uint32_t head = s_rx_head;
    if (tail == head) {
        return false;
    }
    __DMB();
    *out = s_rx_ring[tail & (APP_RX_RING_SIZE - 1U)];
    s_rx_tail = tail + 1U;
    return true;
}

static void enqueue_or_send_response(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U) || (len > APP_ISOTP_BUF_SIZE)) {
        return;
    }
    if (!s_pending_resp_active && syn_isotp_is_tx_idle(&isotp_link)) {
        if (syn_isotp_send(&isotp_link, buf, len) == SYN_OK) {
            return;
        }
    }
    if (!s_pending_resp_active) {
        memcpy(s_pending_resp, buf, len);
        s_pending_resp_len = len;
        s_pending_resp_active = true;
    }
}

static void handle_uds_pdu(const uint8_t *req, uint16_t req_len, SYN_UDS_AddrMode addr_mode)
{
    uint16_t resp_len = 0U;
#if APP_ENABLE_AUTOSAR_NM
    NM_NotifyUdsActivity();
#endif
    if (syn_uds_process_request(&g_uds, req, req_len, s_resp_buf, sizeof(s_resp_buf),
                                &resp_len, addr_mode)) {
#if APP_ENABLE_AUTOSAR_NM
        if ((req_len >= 4U) && (req[0] == SYN_UDS_SID_WRITE_DATA_BY_IDENTIFIER) &&
            (resp_len >= 3U) && (s_resp_buf[0] == 0x6EU) &&
            (req[1] == 0xF1U) && (req[2] == 0x95U)) {
            NM_SetKL15(g_nm_kl15_did[0]);
            g_nm_kl15_did[0] = NM_GetKL15();
            NM_GetDiagStatusBytes(g_nm_status_did);
        }
#endif
        if (resp_len > 0U) {
            enqueue_or_send_response(s_resp_buf, resp_len);
        }
        if ((req_len >= 2U) && (req[0] == SYN_UDS_SID_SECURITY_ACCESS) && ((req[1] & 1U) != 0U)) {
            refresh_security_seed();
        }
    }
}

void isotp_app_loop_us(uint32_t dt_us)
{
    syn_isotp_step_us(&isotp_link, dt_us);
    app_rtc_usart3_poll();

    s_uds_us_accum += dt_us;
    if (s_uds_us_accum >= 1000U) {
        uint32_t dt_ms = s_uds_us_accum / 1000U;
        s_uds_us_accum %= 1000U;
        syn_uds_tick(&g_uds, dt_ms);
#if APP_ENABLE_AUTOSAR_NM
#if APP_USE_BOOTLOADER
        if (!s_pending_fbl_jump) {
            for (uint32_t ms = 0U; ms < dt_ms; ms++) {
                NM_STM32_Tick1ms();
            }
            g_nm_kl15_did[0] = NM_GetKL15();
            NM_GetDiagStatusBytes(g_nm_status_did);
        }
#else
        for (uint32_t ms = 0U; ms < dt_ms; ms++) {
            NM_STM32_Tick1ms();
        }
        g_nm_kl15_did[0] = NM_GetKL15();
        NM_GetDiagStatusBytes(g_nm_status_did);
#endif
#endif
    }

    /* 1. Drain ISR RX ring buffer in main context (avoids ISR/main data races on isotp_link) */
    SYN_CAN_Frame rx_frame;
    while (rx_ring_pop(&rx_frame)) {
#if APP_ENABLE_AUTOSAR_NM
        if (rx_frame.extended && !rx_frame.rtr && NM_IsNmRxCanId(rx_frame.id)) {
            NM_HandleRxCanFrame(rx_frame.id, rx_frame.data, rx_frame.dlc);
        } else
#endif
        if (!rx_frame.extended && !rx_frame.rtr && (rx_frame.id == APP_TIME_SYNC_CAN_ID)) {
            (void)app_rtc_set_from_can_frame(rx_frame.data, rx_frame.dlc);
        } else if (!rx_frame.extended && !rx_frame.rtr && (rx_frame.id == APP_FUNC_REQ_ID)) {
            /* ISO 15765-2: Functional addressing supports Single Frames only */
            if ((rx_frame.dlc >= 2U) && ((rx_frame.data[0] & 0xF0U) == SYN_ISOTP_PCI_SF)) {
                uint8_t sf_len = rx_frame.data[0] & 0x0FU;
                if ((sf_len >= 1U) && (sf_len <= 7U) && (sf_len <= (rx_frame.dlc - 1U))) {
                    handle_uds_pdu(&rx_frame.data[1], (uint16_t)sf_len, SYN_UDS_ADDR_FUNCTIONAL);
                }
            }
        } else {
            syn_isotp_process_rx_frame(&isotp_link, &rx_frame);
        }
    }

    /* 2. Collect reassembled physical ISO-TP diagnostic requests */
    ssize_t len = syn_isotp_receive(&isotp_link, s_req_payload, sizeof(s_req_payload));
    if (len > 0) {
        handle_uds_pdu(s_req_payload, (uint16_t)len, SYN_UDS_ADDR_PHYSICAL);
    }

    /* 3. Flush queued pending response once ISO-TP TX channel becomes idle */
    if (s_pending_resp_active && syn_isotp_is_tx_idle(&isotp_link)) {
        if (syn_isotp_send(&isotp_link, s_pending_resp, s_pending_resp_len) == SYN_OK) {
            s_pending_resp_active = false;
            s_pending_resp_len = 0U;
        }
    }

    /* 4. Drain outgoing ISO-TP CAN frames non-blocking while hardware TX mailboxes are free */
    SYN_CAN_Frame tx_frame;
    while ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) &&
           syn_isotp_get_tx_frame(&isotp_link, &tx_frame)) {
        CAN_TxHeaderTypeDef tx_hdr = {0};
        tx_hdr.StdId = tx_frame.id;
        tx_hdr.IDE   = CAN_ID_STD;
        tx_hdr.RTR   = CAN_RTR_DATA;
        tx_hdr.DLC   = tx_frame.dlc;

        uint32_t tx_mailbox = 0U;
        (void)HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, tx_frame.data, &tx_mailbox);
    }

#if APP_USE_BOOTLOADER
    /* Wait for positive 0x50 0x02 response TX to drain, then enter Bootloader ProgrammingSession */
    if (s_pending_fbl_jump) {
        s_fbl_jump_wait_us += dt_us;
        if (!s_pending_resp_active &&
            syn_isotp_is_tx_idle(&isotp_link) &&
            (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 3U)) {
            s_fbl_tx_idle_us += dt_us;
        } else {
            s_fbl_tx_idle_us = 0U;
        }
        if ((s_fbl_tx_idle_us >= 20000U) || (s_fbl_jump_wait_us >= 150000U)) {
            s_pending_fbl_jump = false;
            fbl_handover_set(FBL_HANDOVER_ENTER_PROG);
            NVIC_SystemReset();
        }
    }
#endif
}

void isotp_app_loop(uint32_t dt_ms)
{
    isotp_app_loop_us(dt_ms * 1000U);
}

void CAN_Filter_Config(void)
{
    /* Hardware acceptance filter: accept physical (0x7E0) and functional (0x7DF) std data IDs */
    CAN_FilterTypeDef can1_filter = {0};
    can1_filter.FilterBank           = 0U;
    can1_filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    can1_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    can1_filter.FilterIdHigh         = (uint32_t)(0x7E0U << 5);
    can1_filter.FilterIdLow          = 0x0000U;
    can1_filter.FilterMaskIdHigh     = (uint32_t)(APP_FUNC_REQ_ID << 5);
    can1_filter.FilterMaskIdLow      = 0x0000U;
    can1_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can1_filter.FilterActivation     = ENABLE;
    can1_filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan1, &can1_filter) != HAL_OK) {
        Error_Handler();
    }
#if APP_ENABLE_AUTOSAR_NM
    /* Filter Bank 1: Extended 29-bit AUTOSAR NM RX range (0x1801FFxx, low 8 bits masked) */
    CAN_FilterTypeDef nm_rx_filter = {0};
    uint32_t nm_rx_id_reg   = ((CAN_ID_VEH_RX_NM & 0x1FFFFFFFU) << 3U) | CAN_ID_EXT;
    uint32_t nm_rx_mask_reg = ((CAN_ID_VEH_RX_NM_MASK & 0x1FFFFFFFU) << 3U) | CAN_ID_EXT | CAN_RTR_REMOTE;
    nm_rx_filter.FilterBank           = 1U;
    nm_rx_filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    nm_rx_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    nm_rx_filter.FilterIdHigh         = (uint16_t)(nm_rx_id_reg >> 16U);
    nm_rx_filter.FilterIdLow          = (uint16_t)(nm_rx_id_reg & 0xFFFFU);
    nm_rx_filter.FilterMaskIdHigh     = (uint16_t)(nm_rx_mask_reg >> 16U);
    nm_rx_filter.FilterMaskIdLow      = (uint16_t)(nm_rx_mask_reg & 0xFFFFU);
    nm_rx_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    nm_rx_filter.FilterActivation     = ENABLE;
    nm_rx_filter.SlaveStartFilterBank = 14U;
    if (HAL_CAN_ConfigFilter(&hcan1, &nm_rx_filter) != HAL_OK) {
        Error_Handler();
    }

    /* Filter Bank 2: Extended 29-bit peer AUTOSAR NM range (0x18EEFFxx, low 8 bits masked) */
    CAN_FilterTypeDef nm_peer_filter = nm_rx_filter;
    uint32_t nm_peer_id_reg   = ((CAN_ID_VEH_TX_NM & 0x1FFFFFFFU) << 3U) | CAN_ID_EXT;
    uint32_t nm_peer_mask_reg = ((CAN_ID_VEH_TX_NM_MASK & 0x1FFFFFFFU) << 3U) | CAN_ID_EXT | CAN_RTR_REMOTE;
    nm_peer_filter.FilterBank       = 2U;
    nm_peer_filter.FilterIdHigh     = (uint16_t)(nm_peer_id_reg >> 16U);
    nm_peer_filter.FilterIdLow      = (uint16_t)(nm_peer_id_reg & 0xFFFFU);
    nm_peer_filter.FilterMaskIdHigh = (uint16_t)(nm_peer_mask_reg >> 16U);
    nm_peer_filter.FilterMaskIdLow  = (uint16_t)(nm_peer_mask_reg & 0xFFFFU);
    if (HAL_CAN_ConfigFilter(&hcan1, &nm_peer_filter) != HAL_OK) {
        Error_Handler();
    }
#endif
    /* Filter Bank 3: Standard CAN ID 0x7E1 single-frame time sync */
    CAN_FilterTypeDef time_sync_filter = {0};
    time_sync_filter.FilterBank           = 3U;
    time_sync_filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    time_sync_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    time_sync_filter.FilterIdHigh         = (uint32_t)(APP_TIME_SYNC_CAN_ID << 5);
    time_sync_filter.FilterIdLow          = 0x0000U;
    time_sync_filter.FilterMaskIdHigh     = (uint32_t)(APP_TIME_SYNC_CAN_ID << 5);
    time_sync_filter.FilterMaskIdLow      = 0x0000U;
    time_sync_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    time_sync_filter.FilterActivation     = ENABLE;
    time_sync_filter.SlaveStartFilterBank = 14U;
    if (HAL_CAN_ConfigFilter(&hcan1, &time_sync_filter) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief STM32 HAL CAN Rx FIFO 0 Interrupt Callback (pushes into SPSC ring buffer for main loop).
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        CAN_RxHeaderTypeDef rx_hdr;
        SYN_CAN_Frame frame = {0};

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_hdr, frame.data) == HAL_OK) {
            frame.id       = (rx_hdr.IDE == CAN_ID_STD) ? rx_hdr.StdId : rx_hdr.ExtId;
            frame.dlc      = (uint8_t)rx_hdr.DLC;
            frame.extended = (rx_hdr.IDE == CAN_ID_EXT);
            frame.rtr      = (rx_hdr.RTR == CAN_RTR_REMOTE);
#if defined(SYN_USE_CAN_FD) && SYN_USE_CAN_FD
            frame.is_fd = false;
#endif
            uint32_t head = s_rx_head;
            uint32_t tail = s_rx_tail;
            if ((head - tail) < APP_RX_RING_SIZE) {
                s_rx_ring[head & (APP_RX_RING_SIZE - 1U)] = frame;
                __DMB();
                s_rx_head = head + 1U;
            } else {
                s_rx_overflow++;
            }
        }
    }
}
