#include "fbl_uds.h"
#include "fbl_flash.h"
#include "can.h"
#include "main.h"
#include "tim.h"

#include "port_stm32_hal.h"
#include "syn_aes_cmac.h"
#include "syn_can.h"
#include "syn_isotp.h"
#include "syn_uds.h"

#include <stdio.h>
#include <string.h>

#define FBL_ISOTP_BUF_SIZE   1024U
#define FBL_RX_RING_SIZE     32U
#define FBL_FUNC_REQ_ID      0x7DFU
#define FBL_PHYS_REQ_ID      0x7E0U
#define FBL_PHYS_RESP_ID     0x7E8U

extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim2;

typedef struct {
    SYN_ParamStore *meta_store;
    SYN_FBL_BootMeta *meta;
    uint8_t active_slot;
    uint8_t staging_slot;
    uint32_t staging_base;

    bool memory_erased;
    bool download_armed;
    bool transfer_complete;
    bool app_validated;

    uint32_t dl_start_addr;
    uint32_t dl_expected_size;
    uint32_t write_cursor;
    uint32_t bytes_received;

    uint32_t word_base_addr;
    uint8_t  word_buf[4];
    uint8_t  word_fill;
} FBL_RuntimeState;

static SYN_ISOTP_Link s_isotp_link;
static SYN_UDS_Server s_fbl_uds;
static FBL_RuntimeState s_fbl;

static uint8_t  s_rx_buffer[FBL_ISOTP_BUF_SIZE];
static uint8_t  s_tx_buffer[FBL_ISOTP_BUF_SIZE];
static uint8_t  s_req_payload[FBL_ISOTP_BUF_SIZE];
static uint8_t  s_resp_buf[FBL_ISOTP_BUF_SIZE];
static uint8_t  s_pending_resp[FBL_ISOTP_BUF_SIZE];
static uint16_t s_pending_resp_len = 0U;
static bool     s_pending_resp_active = false;
static uint32_t s_uds_us_accum = 0U;
static uint32_t s_seed_counter = 0U;

static SYN_CAN_Frame s_rx_ring[FBL_RX_RING_SIZE];
static volatile uint32_t s_rx_head = 0U;
static volatile uint32_t s_rx_tail = 0U;
static volatile uint32_t s_rx_overflow = 0U;

static uint8_t s_fbl_sw_ver[6] = "FBL1.0";
static uint8_t s_fbl_vin[17];
static uint8_t s_fbl_fingerprint[9];
static uint8_t s_fbl_slot_info[4];   /* [active_slot, staging_slot, pending_slot, confirmed] */
static uint8_t s_fbl_stage_geom[8];  /* BE32 staging_base, BE32 bank_size                   */

static const uint8_t g_fbl_aes128_key[16] = {
    0x2BU, 0x7EU, 0x15U, 0x16U, 0x28U, 0xAEU, 0xD2U, 0xA6U,
    0xABU, 0xF7U, 0x15U, 0x88U, 0x09U, 0xCFU, 0x4FU, 0x3CU
};

static uint32_t fbl_read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24U) | ((uint32_t)p[1] << 16U) |
           ((uint32_t)p[2] << 8U) | (uint32_t)p[3];
}

static void fbl_write_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24U);
    p[1] = (uint8_t)(v >> 16U);
    p[2] = (uint8_t)(v >> 8U);
    p[3] = (uint8_t)v;
}

static void fbl_sync_dids_from_meta(void)
{
    if (s_fbl.meta != NULL) {
        memcpy(s_fbl_vin, s_fbl.meta->vin, sizeof(s_fbl_vin));
        memcpy(s_fbl_fingerprint, s_fbl.meta->fingerprint, sizeof(s_fbl_fingerprint));
        s_fbl_slot_info[0] = s_fbl.active_slot;
        s_fbl_slot_info[1] = s_fbl.staging_slot;
        s_fbl_slot_info[2] = s_fbl.meta->pending_slot;
        s_fbl_slot_info[3] = s_fbl.meta->confirmed;
    }
    fbl_write_be32(&s_fbl_stage_geom[0], s_fbl.staging_base);
    fbl_write_be32(&s_fbl_stage_geom[4], FBL_BANK_SIZE);
}

static void fbl_refresh_security_seed(void)
{
    uint32_t us = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t ms = HAL_GetTick();
    uint32_t seq = ++s_seed_counter;
    uint8_t entropy[16];
    uint8_t seed[16];

    memcpy(&entropy[0], &us, sizeof(us));
    memcpy(&entropy[4], &ms, sizeof(ms));
    memcpy(&entropy[8], &seq, sizeof(seq));
    entropy[12] = (uint8_t)(s_fbl_uds.active_seed_bytes[0] ^ (uint8_t)us);
    entropy[13] = (uint8_t)(s_fbl_uds.active_seed_bytes[5] ^ (uint8_t)(ms >> 8U));
    entropy[14] = (uint8_t)(seq >> 8U);
    entropy[15] = 0x5AU;

    (void)syn_aes_cmac(g_fbl_aes128_key, entropy, sizeof(entropy), seed);
    (void)syn_uds_set_security_seed_bytes(&s_fbl_uds, seed);
}

/* Transmit ISO 14229-1 NRC 0x78 (ResponsePending / RCRRP) before blocking Flash erase */
static void fbl_send_rcrrp(uint8_t sid)
{
    CAN_TxHeaderTypeDef tx_hdr = {0};
    uint8_t frame[8] = {0x03U, 0x7FU, sid, 0x78U, 0x00U, 0x00U, 0x00U, 0x00U};
    uint32_t tx_mailbox = 0U;

    tx_hdr.StdId = FBL_PHYS_RESP_ID;
    tx_hdr.IDE   = CAN_ID_STD;
    tx_hdr.RTR   = CAN_RTR_DATA;
    tx_hdr.DLC   = 8U;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) {
        if (HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, frame, &tx_mailbox) == HAL_OK) {
            uint32_t start = HAL_GetTick();
            while ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3U) &&
                   ((HAL_GetTick() - start) < 10U)) {
            }
        }
    }
}

static bool fbl_write_buffered_bytes(uint32_t address, const uint8_t *data, uint32_t size)
{
    uint32_t end_limit = s_fbl.dl_start_addr + s_fbl.dl_expected_size;

    if ((address != s_fbl.write_cursor) ||
        (size > (end_limit - address))) {
        return false;
    }

    for (uint32_t i = 0U; i < size; i++) {
        if (s_fbl.word_fill == 0U) {
            s_fbl.word_base_addr = address + i;
        }
        s_fbl.word_buf[s_fbl.word_fill++] = data[i];
        if (s_fbl.word_fill == 4U) {
            if (syn_port_flash_write_word(s_fbl.word_base_addr, s_fbl.word_buf, 4U) != SYN_OK) {
                return false;
            }
            s_fbl.word_fill = 0U;
        }
    }

    s_fbl.write_cursor += size;
    s_fbl.bytes_received += size;
    return true;
}

static bool fbl_flush_trailing_word(void)
{
    if (s_fbl.word_fill > 0U) {
        while (s_fbl.word_fill < 4U) {
            s_fbl.word_buf[s_fbl.word_fill++] = 0xFFU;
        }
        if (syn_port_flash_write_word(s_fbl.word_base_addr, s_fbl.word_buf, 4U) != SYN_OK) {
            return false;
        }
        s_fbl.word_fill = 0U;
    }
    return true;
}

static bool on_fbl_session_transition(SYN_UDS_Session from_session,
                                       SYN_UDS_Session to_session,
                                       void *ctx)
{
    (void)from_session;
    (void)to_session;
    (void)ctx;
    return true;
}

static void on_fbl_reset_cb(uint8_t reset_type, void *ctx)
{
    (void)reset_type;
    (void)ctx;

    uint32_t wait_start = HAL_GetTick();
    while ((!syn_isotp_is_tx_idle(&s_isotp_link) ||
            (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3U)) &&
           ((HAL_GetTick() - wait_start) < 50U)) {
    }

    if (s_fbl.app_validated) {
        fbl_handover_set(FBL_HANDOVER_POST_PROG);
    } else {
        fbl_handover_clear();
    }

    NVIC_SystemReset();
}

static bool on_fbl_comm_control(SYN_UDS_CommControlType control_type,
                                uint8_t comm_type,
                                void *ctx)
{
    (void)comm_type;
    (void)ctx;
    return (control_type <= SYN_UDS_COMM_ENABLE_RX_ENHANCED);
}

static bool on_fbl_routine_control(uint8_t subfunction,
                                   uint16_t routine_id,
                                   const uint8_t *in_data,
                                   uint16_t in_len,
                                   uint8_t *out_buf,
                                   uint16_t max_out_len,
                                   uint16_t *out_len,
                                   void *ctx)
{
    (void)ctx;
    if (subfunction != 0x01U) { /* startRoutine only */
        return false;
    }

    if (routine_id == 0xFF00U) { /* eraseMemory */
        uint32_t erase_addr = s_fbl.staging_base;
        uint32_t erase_size = FBL_BANK_SIZE;

        if (in_len == 8U) {
            erase_addr = fbl_read_be32(&in_data[0]);
            erase_size = fbl_read_be32(&in_data[4]);
        } else if (in_len != 0U) {
            return false;
        }

        if ((erase_size == 0U) ||
            (erase_addr < s_fbl.staging_base) ||
            (erase_addr >= (s_fbl.staging_base + FBL_BANK_SIZE)) ||
            (erase_size > ((s_fbl.staging_base + FBL_BANK_SIZE) - erase_addr))) {
            return false;
        }

        fbl_send_rcrrp(SYN_UDS_SID_ROUTINE_CONTROL);
        SYN_Status st = syn_port_flash_erase(s_fbl.staging_base);
        s_fbl_uds.s3_timer_ms = SYN_UDS_S3_TIMEOUT_MS;

        if (st != SYN_OK) {
            return false;
        }

        s_fbl.memory_erased = true;
        s_fbl.download_armed = false;
        s_fbl.transfer_complete = false;
        s_fbl.app_validated = false;
        s_fbl.bytes_received = 0U;
        s_fbl.word_fill = 0U;

        if ((out_buf != NULL) && (max_out_len >= 1U)) {
            out_buf[0] = 0x00U;
            if (out_len != NULL) {
                *out_len = 1U;
            }
        }
        printf("[FBL] Erased staging slot %u @ 0x%08lX (sector %lu)\r\n",
               (unsigned int)s_fbl.staging_slot,
               (unsigned long)s_fbl.staging_base,
               (unsigned long)get_stm32f767_sector(s_fbl.staging_base));
        return true;
    }

    if (routine_id == 0xFF01U) { /* validateApplication / checkMemory */
        if (!s_fbl.transfer_complete || (max_out_len < 1U) || (out_buf == NULL)) {
            return false;
        }

        bool has_opt_crc = false;
        uint32_t opt_crc = 0U;
        if (in_len == 4U) {
            has_opt_crc = true;
            opt_crc = fbl_read_be32(in_data);
        } else if (in_len != 0U) {
            return false;
        }

        SYN_FBL_AppHeader hdr;
        SYN_FBL_ValidateResult val_res = FBL_VAL_ERR_HEADER;
        bool valid = fbl_validate_slot_image(s_fbl.staging_slot,
                                             s_fbl.meta,
                                             true,
                                             opt_crc,
                                             has_opt_crc,
                                             &hdr,
                                             &val_res);

        out_buf[0] = (uint8_t)val_res;
        if (out_len != NULL) {
            *out_len = 1U;
        }

        if (!valid) {
            s_fbl.app_validated = false;
            printf("[FBL] Validate slot %u failed (code=%u)\r\n",
                   (unsigned int)s_fbl.staging_slot,
                   (unsigned int)val_res);
            return true;
        }

        if (s_fbl.meta != NULL) {
            s_fbl.meta->pending_slot = s_fbl.staging_slot;
            s_fbl.meta->trial_boots_left = FBL_TRIAL_BOOT_LIMIT;
            s_fbl.meta->confirmed = 0U;
            s_fbl.meta->last_crc32 = hdr.crc32;
            if (fbl_meta_save(s_fbl.meta_store, s_fbl.meta) != SYN_OK) {
                out_buf[0] = (uint8_t)FBL_VAL_ERR_FLASH;
                return true;
            }
            fbl_sync_dids_from_meta();
        }

        s_fbl.app_validated = true;
        printf("[FBL] Validated slot %u V%u.%u.%u CRC=0x%08lX (armed swap)\r\n",
               (unsigned int)s_fbl.staging_slot,
               (unsigned int)hdr.version_major,
               (unsigned int)hdr.version_minor,
               (unsigned int)hdr.version_patch,
               (unsigned long)hdr.crc32);
        return true;
    }

    return false;
}

static bool on_fbl_memory_access(bool is_write,
                                 uint32_t address,
                                 uint32_t size,
                                 uint8_t *data_buf,
                                 void *ctx)
{
    (void)ctx;
    if ((data_buf == NULL) || (size == 0U)) {
        return false;
    }

    if (!is_write) {
        if ((address >= FBL_BANK_A_BASE) && (address < FBL_FLASH_END) &&
            (size <= (FBL_FLASH_END - address))) {
            return (syn_port_flash_read(address, data_buf, (size_t)size) == SYN_OK);
        }
        return false;
    }

    if (!s_fbl.memory_erased || !s_fbl.download_armed) {
        return false;
    }

    return fbl_write_buffered_bytes(address, data_buf, size);
}

static void fbl_setup_permissions(void)
{
    const uint8_t prog_ext_mask =
        (uint8_t)(SYN_UDS_SESSION_MASK_PROGRAMMING | SYN_UDS_SESSION_MASK_EXTENDED);

    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x10U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x11U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x22U, SYN_UDS_SESSION_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x3EU, SYN_UDS_SESSION_MASK_ALL);

    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x27U, prog_ext_mask);
    (void)syn_uds_set_service_security_mask(&s_fbl_uds, 0x27U, SYN_UDS_SECURITY_MASK_ALL);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x28U, prog_ext_mask);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, 0x85U, prog_ext_mask);

    static const uint8_t prog_secured_sids[] = {0x23U, 0x2EU, 0x31U, 0x34U, 0x36U, 0x37U};
    for (size_t i = 0U; i < (sizeof(prog_secured_sids) / sizeof(prog_secured_sids[0])); i++) {
        (void)syn_uds_set_service_session_mask(&s_fbl_uds, prog_secured_sids[i],
                                               SYN_UDS_SESSION_MASK_PROGRAMMING);
        (void)syn_uds_set_service_security_mask(&s_fbl_uds, prog_secured_sids[i],
                                                SYN_UDS_SECURITY_MASK_LEVEL_1);
    }

    /* Disable unused memory/file transfer services inside Bootloader */
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, SYN_UDS_SID_REQUEST_UPLOAD, 0U);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, SYN_UDS_SID_REQUEST_FILE_TRANSFER, 0U);
    (void)syn_uds_set_service_session_mask(&s_fbl_uds, SYN_UDS_SID_WRITE_MEMORY_BY_ADDRESS, 0U);
}

void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef can1_filter = {0};
    can1_filter.FilterBank           = 0U;
    can1_filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    can1_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    can1_filter.FilterIdHigh         = (uint32_t)(FBL_PHYS_REQ_ID << 5U);
    can1_filter.FilterIdLow          = 0x0000U;
    can1_filter.FilterMaskIdHigh     = (uint32_t)(FBL_FUNC_REQ_ID << 5U);
    can1_filter.FilterMaskIdLow      = 0x0000U;
    can1_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can1_filter.FilterActivation     = ENABLE;
    can1_filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan1, &can1_filter) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}

void fbl_uds_init(bool start_in_programming_session,
                  SYN_ParamStore *meta_store,
                  SYN_FBL_BootMeta *meta,
                  uint8_t active_slot)
{
    memset(&s_fbl, 0, sizeof(s_fbl));
    s_fbl.meta_store = meta_store;
    s_fbl.meta = meta;
    s_fbl.active_slot = active_slot;
    s_fbl.staging_slot = fbl_get_staging_slot(meta, active_slot);
    s_fbl.staging_base = fbl_slot_base(s_fbl.staging_slot);

    s_pending_resp_len = 0U;
    s_pending_resp_active = false;
    s_uds_us_accum = 0U;
    s_rx_head = 0U;
    s_rx_tail = 0U;

    CAN_Filter_Config();

    __HAL_TIM_SET_AUTORELOAD(&htim2, 0xFFFFFFFFU);
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    (void)HAL_TIM_Base_Start(&htim2);

    syn_isotp_init(&s_isotp_link, FBL_PHYS_REQ_ID, FBL_PHYS_RESP_ID,
                   s_rx_buffer, sizeof(s_rx_buffer),
                   s_tx_buffer, sizeof(s_tx_buffer));
    syn_isotp_set_timeouts(&s_isotp_link, 1000U, 1000U);
    syn_isotp_set_fc_params(&s_isotp_link, 8U, 0U);
    syn_isotp_set_wft_max(&s_isotp_link, SYN_ISOTP_DEFAULT_WFT_MAX);

    (void)syn_uds_init(&s_fbl_uds);
    syn_uds_set_session_transition_handler(&s_fbl_uds, on_fbl_session_transition, NULL);
    syn_uds_set_reset_handler(&s_fbl_uds, on_fbl_reset_cb, NULL);
    syn_uds_set_reset_wait_ms(&s_fbl_uds, 50U);
    (void)syn_uds_register_comm_control(&s_fbl_uds, on_fbl_comm_control, NULL);
    (void)syn_uds_register_memory_handler(&s_fbl_uds, on_fbl_memory_access, NULL);
    (void)syn_uds_register_routine_control(&s_fbl_uds, on_fbl_routine_control, NULL);

    (void)syn_uds_enable_aes128_security(&s_fbl_uds, g_fbl_aes128_key);
    fbl_refresh_security_seed();

    fbl_sync_dids_from_meta();
    (void)syn_uds_register_did(&s_fbl_uds, 0xF180U, s_fbl_sw_ver, sizeof(s_fbl_sw_ver), false);
    (void)syn_uds_register_did(&s_fbl_uds, 0xF18AU, s_fbl_slot_info, sizeof(s_fbl_slot_info), false);
    (void)syn_uds_register_did(&s_fbl_uds, 0xF18BU, s_fbl_stage_geom, sizeof(s_fbl_stage_geom), false);
    (void)syn_uds_register_did_ext(&s_fbl_uds, 0xF190U, s_fbl_vin, sizeof(s_fbl_vin), true,
                                   SYN_UDS_SESSION_MASK_ALL, SYN_UDS_SECURITY_MASK_LEVEL_1);
    (void)syn_uds_register_did_ext(&s_fbl_uds, 0xF184U, s_fbl_fingerprint,
                                   sizeof(s_fbl_fingerprint), true,
                                   SYN_UDS_SESSION_MASK_ALL, SYN_UDS_SECURITY_MASK_LEVEL_1);

    fbl_setup_permissions();

    if (start_in_programming_session) {
        s_fbl_uds.session = SYN_UDS_SESSION_PROGRAMMING;
        s_fbl_uds.s3_timer_ms = SYN_UDS_S3_TIMEOUT_MS;
    }
}

static bool rx_ring_pop(SYN_CAN_Frame *out)
{
    uint32_t tail = s_rx_tail;
    uint32_t head = s_rx_head;
    if (tail == head) {
        return false;
    }
    __DMB();
    *out = s_rx_ring[tail & (FBL_RX_RING_SIZE - 1U)];
    s_rx_tail = tail + 1U;
    return true;
}

static void enqueue_or_send_response(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U) || (len > FBL_ISOTP_BUF_SIZE)) {
        return;
    }
    if (!s_pending_resp_active && syn_isotp_is_tx_idle(&s_isotp_link)) {
        if (syn_isotp_send(&s_isotp_link, buf, len) == SYN_OK) {
            return;
        }
    }
    if (!s_pending_resp_active) {
        memcpy(s_pending_resp, buf, len);
        s_pending_resp_len = len;
        s_pending_resp_active = true;
    }
}

static bool fbl_prevalidate_request_download(const uint8_t *req, uint16_t req_len, uint8_t *out_nrc)
{
    if ((s_fbl_uds.session != SYN_UDS_SESSION_PROGRAMMING) ||
        (syn_uds_get_security_level(&s_fbl_uds) < 1U)) {
        return true; /* Let syn_uds emit standard session/security NRC */
    }
    if (req_len < 5U) {
        *out_nrc = SYN_UDS_NRC_INCORRECT_MESSAGE_LENGTH;
        return false;
    }
    uint8_t dfi = req[1];
    uint8_t alfid = req[2];
    uint8_t addr_len = alfid & 0x0FU;
    uint8_t size_len = (alfid >> 4U) & 0x0FU;

    if ((addr_len == 0U) || (addr_len > 4U) || (size_len == 0U) || (size_len > 4U) ||
        (req_len != (uint16_t)(3U + addr_len + size_len))) {
        *out_nrc = SYN_UDS_NRC_INCORRECT_MESSAGE_LENGTH;
        return false;
    }
    if (dfi != 0x00U) {
        *out_nrc = SYN_UDS_NRC_REQUEST_OUT_OF_RANGE;
        return false;
    }
    if (!s_fbl.memory_erased) {
        *out_nrc = SYN_UDS_NRC_CONDITIONS_NOT_CORRECT;
        return false;
    }

    uint32_t dl_addr = 0U;
    uint32_t dl_size = 0U;
    for (uint8_t i = 0U; i < addr_len; i++) {
        dl_addr = (dl_addr << 8U) | req[3U + i];
    }
    for (uint8_t i = 0U; i < size_len; i++) {
        dl_size = (dl_size << 8U) | req[3U + addr_len + i];
    }

    if (((dl_addr & 3U) != 0U) ||
        (dl_addr < s_fbl.staging_base) ||
        (dl_addr >= (s_fbl.staging_base + FBL_BANK_SIZE)) ||
        (dl_size < (FBL_APP_VECTOR_OFFSET + 64U)) ||
        (dl_size > ((s_fbl.staging_base + FBL_BANK_SIZE) - dl_addr))) {
        *out_nrc = SYN_UDS_NRC_REQUEST_OUT_OF_RANGE;
        return false;
    }

    s_fbl.download_armed = true;
    s_fbl.transfer_complete = false;
    s_fbl.app_validated = false;
    s_fbl.dl_start_addr = dl_addr;
    s_fbl.dl_expected_size = dl_size;
    s_fbl.write_cursor = dl_addr;
    s_fbl.bytes_received = 0U;
    s_fbl.word_base_addr = dl_addr;
    s_fbl.word_fill = 0U;
    return true;
}

static void handle_fbl_pdu(const uint8_t *req, uint16_t req_len, SYN_UDS_AddrMode addr_mode)
{
    uint16_t resp_len = 0U;

    if ((addr_mode == SYN_UDS_ADDR_PHYSICAL) && (req_len >= 1U) &&
        (req[0] == SYN_UDS_SID_REQUEST_DOWNLOAD)) {
        uint8_t nrc = SYN_UDS_NRC_GENERAL_PROGRAMMING_FAILURE;
        if (!fbl_prevalidate_request_download(req, req_len, &nrc)) {
            s_resp_buf[0] = SYN_UDS_RESPONSE_NEGATIVE;
            s_resp_buf[1] = SYN_UDS_SID_REQUEST_DOWNLOAD;
            s_resp_buf[2] = nrc;
            s_fbl_uds.s3_timer_ms = SYN_UDS_S3_TIMEOUT_MS;
            enqueue_or_send_response(s_resp_buf, 3U);
            return;
        }
    }

    if (syn_uds_process_request(&s_fbl_uds, req, req_len, s_resp_buf, sizeof(s_resp_buf),
                                &resp_len, addr_mode)) {
        if ((req_len >= 1U) && (req[0] == SYN_UDS_SID_REQUEST_TRANSFER_EXIT) &&
            (resp_len >= 1U) && (s_resp_buf[0] == 0x77U)) {
            if (!fbl_flush_trailing_word() || (s_fbl.bytes_received != s_fbl.dl_expected_size)) {
                s_resp_buf[0] = SYN_UDS_RESPONSE_NEGATIVE;
                s_resp_buf[1] = SYN_UDS_SID_REQUEST_TRANSFER_EXIT;
                s_resp_buf[2] = SYN_UDS_NRC_GENERAL_PROGRAMMING_FAILURE;
                resp_len = 3U;
                s_fbl.transfer_complete = false;
            } else {
                s_fbl.download_armed = false;
                s_fbl.transfer_complete = true;
            }
        }

        if ((req_len >= 3U) && (req[0] == SYN_UDS_SID_WRITE_DATA_BY_IDENTIFIER) &&
            (resp_len >= 3U) && (s_resp_buf[0] == 0x6EU) && (s_fbl.meta != NULL)) {
            uint16_t did = ((uint16_t)req[1] << 8U) | req[2];
            if (did == 0xF190U) {
                memcpy(s_fbl.meta->vin, s_fbl_vin, sizeof(s_fbl.meta->vin));
                (void)fbl_meta_save(s_fbl.meta_store, s_fbl.meta);
            } else if (did == 0xF184U) {
                memcpy(s_fbl.meta->fingerprint, s_fbl_fingerprint, sizeof(s_fbl.meta->fingerprint));
                (void)fbl_meta_save(s_fbl.meta_store, s_fbl.meta);
            }
        }

        if (resp_len > 0U) {
            enqueue_or_send_response(s_resp_buf, resp_len);
        }
        if ((req_len >= 2U) && (req[0] == SYN_UDS_SID_SECURITY_ACCESS) && ((req[1] & 1U) != 0U)) {
            fbl_refresh_security_seed();
        }
    }
}

void fbl_uds_loop_us(uint32_t dt_us)
{
    syn_isotp_step_us(&s_isotp_link, dt_us);

    s_uds_us_accum += dt_us;
    if (s_uds_us_accum >= 1000U) {
        uint32_t dt_ms = s_uds_us_accum / 1000U;
        s_uds_us_accum %= 1000U;
        syn_uds_tick(&s_fbl_uds, dt_ms);
    }

    SYN_CAN_Frame rx_frame;
    while (rx_ring_pop(&rx_frame)) {
        if (!rx_frame.extended && !rx_frame.rtr && (rx_frame.id == FBL_FUNC_REQ_ID)) {
            if ((rx_frame.dlc >= 2U) && ((rx_frame.data[0] & 0xF0U) == SYN_ISOTP_PCI_SF)) {
                uint8_t sf_len = rx_frame.data[0] & 0x0FU;
                if ((sf_len >= 1U) && (sf_len <= 7U) && (sf_len <= (rx_frame.dlc - 1U))) {
                    handle_fbl_pdu(&rx_frame.data[1], (uint16_t)sf_len, SYN_UDS_ADDR_FUNCTIONAL);
                }
            }
        } else {
            syn_isotp_process_rx_frame(&s_isotp_link, &rx_frame);
        }
    }

    ssize_t len = syn_isotp_receive(&s_isotp_link, s_req_payload, sizeof(s_req_payload));
    if (len > 0) {
        handle_fbl_pdu(s_req_payload, (uint16_t)len, SYN_UDS_ADDR_PHYSICAL);
    }

    if (s_pending_resp_active && syn_isotp_is_tx_idle(&s_isotp_link)) {
        if (syn_isotp_send(&s_isotp_link, s_pending_resp, s_pending_resp_len) == SYN_OK) {
            s_pending_resp_active = false;
            s_pending_resp_len = 0U;
        }
    }

    SYN_CAN_Frame tx_frame;
    while ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) &&
           syn_isotp_get_tx_frame(&s_isotp_link, &tx_frame)) {
        CAN_TxHeaderTypeDef tx_hdr = {0};
        tx_hdr.StdId = tx_frame.id;
        tx_hdr.IDE   = CAN_ID_STD;
        tx_hdr.RTR   = CAN_RTR_DATA;
        tx_hdr.DLC   = tx_frame.dlc;

        uint32_t tx_mailbox = 0U;
        (void)HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, tx_frame.data, &tx_mailbox);
    }
}

bool fbl_uds_is_downloading(void)
{
    return s_fbl.download_armed;
}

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
            if ((head - tail) < FBL_RX_RING_SIZE) {
                s_rx_ring[head & (FBL_RX_RING_SIZE - 1U)] = frame;
                __DMB();
                s_rx_head = head + 1U;
            } else {
                s_rx_overflow++;
            }
        }
    }
}
