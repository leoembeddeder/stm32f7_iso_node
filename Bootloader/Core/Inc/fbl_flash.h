#ifndef FBL_FLASH_H
#define FBL_FLASH_H

#include <stddef.h>
#include <stdint.h>

#include "syn_defs.h"
#include "syn_port_flash.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t   get_stm32f767_sector(uint32_t addr);
SYN_Status syn_port_flash_write_word(uint32_t addr, const void *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* FBL_FLASH_H */
