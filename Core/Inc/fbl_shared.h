#ifndef FBL_SHARED_H
#define FBL_SHARED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "syn_defs.h"
#include "syn_param.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FBL_STATIC_ASSERT(cond, name) typedef char fbl_static_assert_##name[(cond) ? 1 : -1]

/* ── STM32F767IGT6 (1 MB Single-Bank nDBANK=1) Flash Partition Map ───────── */
#define FBL_FLASH_BASE          0x08000000U /* Sectors 0..2: Bootloader (96 KB)        */
#define FBL_FLASH_SIZE          0x00018000U

#define FBL_META_FLASH_ADDR     0x08018000U /* Sector 3: SYN_ParamStore BootMeta (32 KB) */
#define FBL_META_FLASH_SIZE     0x00008000U

#define FBL_APP_SETTINGS_ADDR   0x08020000U /* Sector 4: App Settings (128 KB)           */
#define FBL_APP_SETTINGS_SIZE   0x00020000U

#define FBL_BANK_A_BASE         0x08040000U /* Sector 5: Slot 0 / Bank A (256 KB)        */
#define FBL_BANK_B_BASE         0x08080000U /* Sector 6: Slot 1 / Bank B (256 KB)        */
#define FBL_BANK_SIZE           0x00040000U /* 256 KB per A/B application slot           */

#define FBL_APP_DTC_FLASH_ADDR  0x080C0000U /* Sector 7: App DTC Store (256 KB, shared)  */
#define FBL_APP_DTC_FLASH_SIZE  0x00040000U

#define FBL_FLASH_END           0x08100000U /* End of 1 MB internal Flash                */

/* Cortex-M7 SCB->VTOR requires 512-byte alignment for 126 STM32F767 vectors. */
#define FBL_APP_VECTOR_OFFSET   0x00000200U

#define FBL_SRAM_START          0x20000000U
#define FBL_SRAM_END            0x20080000U /* 512 KB total SRAM                         */

#define FBL_SLOT_A              0U
#define FBL_SLOT_B              1U
#define FBL_SLOT_NONE           0xFFU
#define FBL_TRIAL_BOOT_LIMIT    3U

#define FBL_HEADER_MAGIC        0x53594E31U /* "SYN1" */
#define FBL_META_MAGIC          0x46424C31U /* "FBL1" */

#define SYN_FBL_IMAGE_STATE_VALID   0x01U
#define SYN_FBL_IMAGE_STATE_PENDING 0x02U
#define SYN_FBL_IMAGE_STATE_INVALID 0xFFU

/* Boot handover flags stored in RTC->BKP1R / BKP2R (keeps BKP0R free for App RTC) */
#define FBL_HANDOVER_NONE       0x00000000U
#define FBL_HANDOVER_ENTER_PROG 0x53594E50U /* "SYNP": App -> FBL ProgrammingSession     */
#define FBL_HANDOVER_POST_PROG  0x53594E4FU /* "SYNO": FBL -> App ExtendedSession Step15 */

/* ── Application Header & Boot Metadata ABI ─────────────────────────────── */
typedef struct __attribute__((packed)) {
    uint32_t magic;         /* 0x53594E31 ("SYN1")                                */
    uint16_t version_major; /* Major version (e.g. 1)                             */
    uint16_t version_minor; /* Minor version (e.g. 1)                             */
    uint16_t version_patch; /* Patch version (e.g. 0)                             */
    uint16_t reserved;      /* Optional slot tag (1=Bank A, 2=Bank B) or 0        */
    uint32_t image_size;    /* Payload size in bytes after 512-byte header block  */
    uint32_t crc32;         /* IEEE 802.3 CRC-32 of [slot + 0x200 .. +image_size) */
    uint8_t  image_state;   /* 0x01=Valid, 0x02=Pending, 0xFF=Invalid             */
    uint8_t  padding[3];
} SYN_FBL_AppHeader;

typedef struct {
    SYN_FBL_AppHeader hdr;
    uint8_t reserved_pad[FBL_APP_VECTOR_OFFSET - sizeof(SYN_FBL_AppHeader)];
} SYN_FBL_AppHeaderBlock;

typedef struct {
    uint32_t magic;            /* FBL_META_MAGIC ("FBL1")                          */
    uint8_t  active_slot;      /* Confirmed slot: FBL_SLOT_A / B / FBL_SLOT_NONE   */
    uint8_t  pending_slot;     /* Trial slot awaiting App confirm, or FBL_SLOT_NONE*/
    uint8_t  trial_boots_left; /* Remaining trial attempts before auto-rollback    */
    uint8_t  confirmed;        /* Non-zero once active slot confirmed itself        */
    uint16_t min_ver_major;    /* Anti-rollback minimum accepted version major     */
    uint16_t min_ver_minor;    /* Anti-rollback minimum accepted version minor     */
    uint16_t min_ver_patch;    /* Anti-rollback minimum accepted version patch     */
    uint16_t reserved;
    uint32_t last_crc32;       /* Last validated staging CRC-32                    */
    uint8_t  vin[17];          /* Persistent DID 0xF190 VIN                        */
    uint8_t  fingerprint[9];   /* Persistent DID 0xF184 programming fingerprint    */
    uint8_t  _pad[2];
} SYN_FBL_BootMeta;

FBL_STATIC_ASSERT(sizeof(SYN_FBL_AppHeader) == 24U, fbl_app_header_size_24);
FBL_STATIC_ASSERT(sizeof(SYN_FBL_AppHeaderBlock) == 512U, fbl_app_header_block_size_512);
FBL_STATIC_ASSERT(sizeof(SYN_FBL_BootMeta) == 48U, fbl_boot_meta_size_48);

typedef enum {
    FBL_VAL_OK           = 0x00U,
    FBL_VAL_ERR_HEADER   = 0x01U,
    FBL_VAL_ERR_VECTORS  = 0x02U,
    FBL_VAL_ERR_CRC      = 0x03U,
    FBL_VAL_ERR_ROLLBACK = 0x04U,
    FBL_VAL_ERR_FLASH    = 0x05U
} SYN_FBL_ValidateResult;

/* ── Shared Helper API ──────────────────────────────────────────────────── */
uint32_t fbl_slot_base(uint8_t slot);
uint8_t  fbl_other_slot(uint8_t slot);
int      fbl_version_compare(uint16_t maj_a, uint16_t min_a, uint16_t pat_a,
                             uint16_t maj_b, uint16_t min_b, uint16_t pat_b);

void     fbl_handover_set(uint32_t magic);
uint32_t fbl_handover_peek(void);
uint32_t fbl_handover_consume(void);
void     fbl_handover_clear(void);

bool     fbl_validate_slot_image(uint8_t slot,
                                 const SYN_FBL_BootMeta *meta,
                                 bool check_anti_rollback,
                                 uint32_t expected_crc_opt,
                                 bool has_expected_crc,
                                 SYN_FBL_AppHeader *out_hdr,
                                 SYN_FBL_ValidateResult *out_res);

void       fbl_meta_set_defaults(SYN_FBL_BootMeta *meta);
SYN_Status fbl_meta_init_or_load(SYN_ParamStore *store, SYN_FBL_BootMeta *meta);
SYN_Status fbl_meta_save(SYN_ParamStore *store, const SYN_FBL_BootMeta *meta);

bool       fbl_select_boot_slot(SYN_ParamStore *store,
                                SYN_FBL_BootMeta *meta,
                                uint8_t *out_slot,
                                bool *out_rolled_back);
uint8_t    fbl_get_staging_slot(const SYN_FBL_BootMeta *meta, uint8_t active_slot);
SYN_Status fbl_app_confirm_running_slot(uint8_t running_slot, SYN_FBL_BootMeta *out_meta);

#ifdef __cplusplus
}
#endif

#endif /* FBL_SHARED_H */
