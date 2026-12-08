#ifndef __FLASH_H__
#define __FLASH_H__


#include "main.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "syntropic.h"
#include "syn_port_flash.h"
#include "rtc_time.h"

/**
 * @brief Write Flash using 8-bit Byte Mode (FLASH_TYPEPROGRAM_BYTE).
 */
SYN_Status syn_port_flash_write_byte(uint32_t addr, const void *buf, size_t len);

/**
 * @brief Write Flash using 16-bit Halfword Mode (FLASH_TYPEPROGRAM_HALFWORD).
 */
SYN_Status syn_port_flash_write_halfword(uint32_t addr, const void *buf, size_t len);

/**
 * @brief Write Flash using 32-bit Word Mode (FLASH_TYPEPROGRAM_WORD).
 */
SYN_Status syn_port_flash_write_word(uint32_t addr, const void *buf, size_t len);

/**
 * @brief Write Flash using 64-bit Doubleword Mode (FLASH_TYPEPROGRAM_DOUBLEWORD).
 */
SYN_Status syn_port_flash_write_doubleword(uint32_t addr, const void *buf, size_t len);

uint32_t get_stm32f767_sector(uint32_t addr);

#define DTC_MAX_SNAPSHOT_RECORDS 3U
#define MAX_APP_DTCS             SYN_UDS_MAX_DTCS

/** @brief Application DTC Freeze Frame / Snapshot Record */
typedef struct {
    uint8_t record_num;  /* Snapshot Record Number (0x01, 0x02, 0x03) */
    uint16_t voltage_mv; /* Freeze-frame system voltage (mV) */
    uint32_t uptime_sec; /* Freeze-frame system uptime (seconds) */
    bool captured;       /* Snapshot valid flag */
} ApplicationSnapshotRecord;

/** @brief Application DTC Control Block */
typedef struct {
    uint32_t dtc_code;        /* 24-bit ISO DTC code */
    uint32_t occurrence_cnt;  /* Total fault occurrence count (ExtData 0x01) */
    uint32_t occurrence_time; /* Packed RTC timestamp YY/MM/DD HH:MM:SS (ExtData 0x05) */
    uint8_t saved_status;     /* Cached status for Flash persistence */
    uint8_t severity;         /* Cached severity for Flash persistence */
    uint8_t aging_cnt;        /* Cached aging counter for Flash persistence (ExtData 0x02) */
    int8_t fault_cnt;         /* Cached fault detection counter -128..+127 (ExtData 0x03) */
    int8_t max_fault_cnt;     /* Cached highest FDC -128..+127 (ExtData 0x04) */
    uint8_t _reserved[3];     /* 4-byte alignment padding */
    ApplicationSnapshotRecord snapshots[DTC_MAX_SNAPSHOT_RECORDS]; /* Freeze frame records */
} ApplicationDTCRecord;

ApplicationDTCRecord *app_dtc_find_record(uint32_t code);

ApplicationDTCRecord *app_dtc_add_record(uint32_t code);

const ApplicationDTCRecord *app_dtc_get_table(uint8_t *out_count);

void app_dtc_capture_freeze_frame(ApplicationDTCRecord *rec, uint16_t voltage_mv,
                                  uint32_t uptime_sec);

void app_dtc_evaluate_status(SYN_UDS_Server *server, uint32_t code, bool is_fault_active,
                             uint16_t voltage_mv, uint32_t uptime_sec);

void app_dtc_on_clear(SYN_UDS_Server *server, uint32_t group_of_dtc);

void syn_uds_set_dtc(SYN_UDS_Server *server);

SYN_Status app_dtc_save_to_flash(SYN_UDS_Server *server);

SYN_Status app_dtc_load_from_flash(SYN_UDS_Server *server);

void app_update_dtc_status(SYN_UDS_Server *server, uint32_t dtc, uint8_t new_status);


void app_init_wear_leveling(void);


#endif
