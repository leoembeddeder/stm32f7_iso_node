#include "fbl_shared.h"
#include "syn_crc.h"
#include "syn_port_flash.h"
#include "stm32f7xx_hal.h"

#include <string.h>

#define FBL_CRC_CHUNK_SIZE 256U

uint32_t fbl_slot_base(uint8_t slot)
{
    if (slot == FBL_SLOT_A) {
        return FBL_BANK_A_BASE;
    }
    if (slot == FBL_SLOT_B) {
        return FBL_BANK_B_BASE;
    }
    return 0U;
}

uint8_t fbl_other_slot(uint8_t slot)
{
    return (slot == FBL_SLOT_A) ? FBL_SLOT_B : FBL_SLOT_A;
}

int fbl_version_compare(uint16_t maj_a, uint16_t min_a, uint16_t pat_a,
                        uint16_t maj_b, uint16_t min_b, uint16_t pat_b)
{
    if (maj_a != maj_b) {
        return (maj_a > maj_b) ? 1 : -1;
    }
    if (min_a != min_b) {
        return (min_a > min_b) ? 1 : -1;
    }
    if (pat_a != pat_b) {
        return (pat_a > pat_b) ? 1 : -1;
    }
    return 0;
}

static void fbl_enable_backup_access(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR1 |= PWR_CR1_DBP;
    (void)PWR->CR1;
}

void fbl_handover_set(uint32_t magic)
{
    fbl_enable_backup_access();
    RTC->BKP1R = magic;
    RTC->BKP2R = ~magic;
    __DSB();
}

uint32_t fbl_handover_peek(void)
{
    uint32_t magic = RTC->BKP1R;
    uint32_t inv   = RTC->BKP2R;
    if ((magic != FBL_HANDOVER_ENTER_PROG) && (magic != FBL_HANDOVER_POST_PROG)) {
        return FBL_HANDOVER_NONE;
    }
    if ((magic ^ inv) != 0xFFFFFFFFU) {
        return FBL_HANDOVER_NONE;
    }
    return magic;
}

void fbl_handover_clear(void)
{
    fbl_enable_backup_access();
    RTC->BKP1R = 0U;
    RTC->BKP2R = 0U;
    __DSB();
}

uint32_t fbl_handover_consume(void)
{
    uint32_t val = fbl_handover_peek();
    if (val != FBL_HANDOVER_NONE) {
        fbl_handover_clear();
    }
    return val;
}

bool fbl_validate_slot_image(uint8_t slot,
                             const SYN_FBL_BootMeta *meta,
                             bool check_anti_rollback,
                             uint32_t expected_crc_opt,
                             bool has_expected_crc,
                             SYN_FBL_AppHeader *out_hdr,
                             SYN_FBL_ValidateResult *out_res)
{
    uint32_t base = fbl_slot_base(slot);
    if (out_res != NULL) {
        *out_res = FBL_VAL_ERR_HEADER;
    }
    if (base == 0U) {
        return false;
    }

    SYN_FBL_AppHeader hdr;
    if (syn_port_flash_read(base, &hdr, sizeof(hdr)) != SYN_OK) {
        if (out_res != NULL) {
            *out_res = FBL_VAL_ERR_FLASH;
        }
        return false;
    }
    if (out_hdr != NULL) {
        *out_hdr = hdr;
    }

    if ((hdr.magic != FBL_HEADER_MAGIC) ||
        (hdr.image_state == SYN_FBL_IMAGE_STATE_INVALID) ||
        ((hdr.image_state != SYN_FBL_IMAGE_STATE_VALID) &&
         (hdr.image_state != SYN_FBL_IMAGE_STATE_PENDING)) ||
        (hdr.image_size < 512U) ||
        (hdr.image_size > (FBL_BANK_SIZE - FBL_APP_VECTOR_OFFSET))) {
        if (out_res != NULL) {
            *out_res = FBL_VAL_ERR_HEADER;
        }
        return false;
    }

    if (check_anti_rollback && (meta != NULL) && (meta->magic == FBL_META_MAGIC)) {
        if (fbl_version_compare(hdr.version_major, hdr.version_minor, hdr.version_patch,
                                meta->min_ver_major, meta->min_ver_minor, meta->min_ver_patch) < 0) {
            if (out_res != NULL) {
                *out_res = FBL_VAL_ERR_ROLLBACK;
            }
            return false;
        }
    }

    uint32_t vec[2] = {0U, 0U};
    if (syn_port_flash_read(base + FBL_APP_VECTOR_OFFSET, vec, sizeof(vec)) != SYN_OK) {
        if (out_res != NULL) {
            *out_res = FBL_VAL_ERR_FLASH;
        }
        return false;
    }

    uint32_t msp = vec[0];
    uint32_t reset_handler = vec[1];
    uint32_t reset_addr = reset_handler & ~1U;
    if ((msp < (FBL_SRAM_START + 0x400U)) || (msp > FBL_SRAM_END) || ((msp & 0x7U) != 0U) ||
        ((reset_handler & 1U) == 0U) ||
        (reset_addr < (base + FBL_APP_VECTOR_OFFSET)) ||
        (reset_addr >= (base + FBL_BANK_SIZE))) {
        if (out_res != NULL) {
            *out_res = FBL_VAL_ERR_VECTORS;
        }
        return false;
    }

    uint8_t chunk[FBL_CRC_CHUNK_SIZE];
    uint32_t crc = SYN_CRC32_INIT;
    uint32_t addr = base + FBL_APP_VECTOR_OFFSET;
    uint32_t remaining = hdr.image_size;

    while (remaining > 0U) {
        uint32_t step = (remaining > FBL_CRC_CHUNK_SIZE) ? FBL_CRC_CHUNK_SIZE : remaining;
        if (syn_port_flash_read(addr, chunk, step) != SYN_OK) {
            if (out_res != NULL) {
                *out_res = FBL_VAL_ERR_FLASH;
            }
            return false;
        }
        crc = syn_crc32_update(crc, chunk, step);
        addr += step;
        remaining -= step;
    }
    crc = syn_crc32_final(crc);

    if ((crc != hdr.crc32) || (has_expected_crc && (crc != expected_crc_opt))) {
        if (out_res != NULL) {
            *out_res = FBL_VAL_ERR_CRC;
        }
        return false;
    }

    if (out_res != NULL) {
        *out_res = FBL_VAL_OK;
    }
    return true;
}

void fbl_meta_set_defaults(SYN_FBL_BootMeta *meta)
{
    static const uint8_t default_vin[17] = "SYN1234567890ABCD";
    static const uint8_t default_fp[9]   = {0x26U, 0x01U, 0x01U, 'S', 'Y', 'N', 'F', 'B', 'L'};

    if (meta == NULL) {
        return;
    }
    memset(meta, 0, sizeof(*meta));
    meta->magic = FBL_META_MAGIC;
    meta->active_slot = FBL_SLOT_NONE;
    meta->pending_slot = FBL_SLOT_NONE;
    meta->trial_boots_left = 0U;
    meta->confirmed = 0U;
    memcpy(meta->vin, default_vin, sizeof(default_vin));
    memcpy(meta->fingerprint, default_fp, sizeof(default_fp));
}

SYN_Status fbl_meta_init_or_load(SYN_ParamStore *store, SYN_FBL_BootMeta *meta)
{
    if ((store == NULL) || (meta == NULL)) {
        return SYN_INVALID_PARAM;
    }

    (void)syn_param_init(store, FBL_META_FLASH_ADDR, 1U, (uint16_t)sizeof(SYN_FBL_BootMeta));
    if ((syn_param_load(store, meta) == SYN_OK) && (meta->magic == FBL_META_MAGIC)) {
        return SYN_OK;
    }

    fbl_meta_set_defaults(meta);
    return SYN_ERROR;
}

SYN_Status fbl_meta_save(SYN_ParamStore *store, const SYN_FBL_BootMeta *meta)
{
    if ((store == NULL) || (meta == NULL)) {
        return SYN_INVALID_PARAM;
    }
    return syn_param_save(store, meta);
}

bool fbl_select_boot_slot(SYN_ParamStore *store,
                          SYN_FBL_BootMeta *meta,
                          uint8_t *out_slot,
                          bool *out_rolled_back)
{
    if ((store == NULL) || (meta == NULL) || (out_slot == NULL)) {
        return false;
    }
    *out_slot = FBL_SLOT_NONE;
    if (out_rolled_back != NULL) {
        *out_rolled_back = false;
    }

    /* 1. Pending trial boot (consumes 1 trial budget per reset; auto-rolls back at 0) */
    if ((meta->pending_slot == FBL_SLOT_A) || (meta->pending_slot == FBL_SLOT_B)) {
        uint8_t candidate = meta->pending_slot;
        if ((meta->trial_boots_left > 0U) &&
            fbl_validate_slot_image(candidate, meta, true, 0U, false, NULL, NULL)) {
            meta->trial_boots_left--;
            meta->confirmed = 0U;
            (void)fbl_meta_save(store, meta);
            *out_slot = candidate;
            return true;
        }
        /* Trial budget exhausted or candidate image invalid -> automatic rollback */
        meta->pending_slot = FBL_SLOT_NONE;
        meta->trial_boots_left = 0U;
        meta->confirmed = 1U;
        (void)fbl_meta_save(store, meta);
        if (out_rolled_back != NULL) {
            *out_rolled_back = true;
        }
    }

    /* 2. Confirmed active slot */
    if (((meta->active_slot == FBL_SLOT_A) || (meta->active_slot == FBL_SLOT_B)) &&
        fbl_validate_slot_image(meta->active_slot, meta, false, 0U, false, NULL, NULL)) {
        *out_slot = meta->active_slot;
        return true;
    }

    /* 3. Initial provisioning / recovery scan across Bank A and Bank B */
    SYN_FBL_AppHeader hdr_a, hdr_b;
    bool ok_a = fbl_validate_slot_image(FBL_SLOT_A, NULL, false, 0U, false, &hdr_a, NULL);
    bool ok_b = fbl_validate_slot_image(FBL_SLOT_B, NULL, false, 0U, false, &hdr_b, NULL);

    uint8_t chosen = FBL_SLOT_NONE;
    SYN_FBL_AppHeader *chosen_hdr = NULL;
    if (ok_a && ok_b) {
        if (fbl_version_compare(hdr_b.version_major, hdr_b.version_minor, hdr_b.version_patch,
                                hdr_a.version_major, hdr_a.version_minor, hdr_a.version_patch) > 0) {
            chosen = FBL_SLOT_B;
            chosen_hdr = &hdr_b;
        } else {
            chosen = FBL_SLOT_A;
            chosen_hdr = &hdr_a;
        }
    } else if (ok_a) {
        chosen = FBL_SLOT_A;
        chosen_hdr = &hdr_a;
    } else if (ok_b) {
        chosen = FBL_SLOT_B;
        chosen_hdr = &hdr_b;
    }

    if (chosen != FBL_SLOT_NONE) {
        meta->active_slot = chosen;
        meta->pending_slot = FBL_SLOT_NONE;
        meta->trial_boots_left = 0U;
        meta->confirmed = 1U;
        meta->min_ver_major = chosen_hdr->version_major;
        meta->min_ver_minor = chosen_hdr->version_minor;
        meta->min_ver_patch = chosen_hdr->version_patch;
        meta->last_crc32 = chosen_hdr->crc32;
        (void)fbl_meta_save(store, meta);
        *out_slot = chosen;
        return true;
    }

    return false;
}

uint8_t fbl_get_staging_slot(const SYN_FBL_BootMeta *meta, uint8_t active_slot)
{
    uint8_t cur = active_slot;
    if ((cur != FBL_SLOT_A) && (cur != FBL_SLOT_B) && (meta != NULL)) {
        cur = meta->active_slot;
    }
    if ((cur != FBL_SLOT_A) && (cur != FBL_SLOT_B)) {
        return FBL_SLOT_A;
    }
    return fbl_other_slot(cur);
}

SYN_Status fbl_app_confirm_running_slot(uint8_t running_slot, SYN_FBL_BootMeta *out_meta)
{
    if ((running_slot != FBL_SLOT_A) && (running_slot != FBL_SLOT_B)) {
        return SYN_INVALID_PARAM;
    }

    SYN_ParamStore store;
    SYN_FBL_BootMeta meta;
    (void)fbl_meta_init_or_load(&store, &meta);

    SYN_FBL_AppHeader hdr;
    bool hdr_ok = (syn_port_flash_read(fbl_slot_base(running_slot), &hdr, sizeof(hdr)) == SYN_OK) &&
                  (hdr.magic == FBL_HEADER_MAGIC);

    bool dirty = false;
    if (meta.active_slot != running_slot) {
        meta.active_slot = running_slot;
        dirty = true;
    }
    if ((meta.pending_slot == running_slot) || (meta.pending_slot != FBL_SLOT_NONE)) {
        meta.pending_slot = FBL_SLOT_NONE;
        meta.trial_boots_left = 0U;
        dirty = true;
    }
    if (meta.confirmed != 1U) {
        meta.confirmed = 1U;
        dirty = true;
    }

    if (hdr_ok) {
        if (fbl_version_compare(hdr.version_major, hdr.version_minor, hdr.version_patch,
                                meta.min_ver_major, meta.min_ver_minor, meta.min_ver_patch) > 0) {
            meta.min_ver_major = hdr.version_major;
            meta.min_ver_minor = hdr.version_minor;
            meta.min_ver_patch = hdr.version_patch;
            dirty = true;
        }
        if (meta.last_crc32 != hdr.crc32) {
            meta.last_crc32 = hdr.crc32;
            dirty = true;
        }
    }

    SYN_Status st = SYN_OK;
    if (dirty || !store.has_active_slot) {
        st = fbl_meta_save(&store, &meta);
    }
    if (out_meta != NULL) {
        *out_meta = meta;
    }
    return st;
}
