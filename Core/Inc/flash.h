#ifndef __FLASH_H__
#define __FLASH_H__


#include "main.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "syntropic.h"
#include "syn_port_flash.h"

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

void syn_uds_set_dtc(SYN_UDS_Server *server);

SYN_Status app_dtc_save_to_flash(SYN_UDS_Server *server);

SYN_Status app_dtc_load_from_flash(SYN_UDS_Server *server);

void app_update_dtc_status(SYN_UDS_Server *server, uint32_t dtc, uint8_t new_status);


void app_init_wear_leveling(void);


#endif
