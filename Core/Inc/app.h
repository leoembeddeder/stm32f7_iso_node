#ifndef __APP_H
#define __APP_H

#include <stdint.h>
#include <stdbool.h>
#include <ctype.h>

#include "syntropic.h"
#include "syn_can.h"
#include "syn_isotp.h"
#include "syn_uds.h"
#include "syn_uds_util.h"

#include "port_stm32_hal.h"
#include "stm32f7xx_hal.h"  /* depending on target MCU */
#include "main.h"
#include "flash.h"

#ifndef APP_ENABLE_DEBUG_PRINTF
#define APP_ENABLE_DEBUG_PRINTF 0U
#endif

#ifndef APP_DEMO_OPEN_ACCESS
#define APP_DEMO_OPEN_ACCESS 0U
#endif

#ifndef APP_TIME_SYNC_CAN_ID
#define APP_TIME_SYNC_CAN_ID 0x7E1U
#endif

#ifndef APP_ENABLE_AUTOSAR_NM
#define APP_ENABLE_AUTOSAR_NM 1U
#endif

#ifndef APP_USE_BOOTLOADER
#define APP_USE_BOOTLOADER 0U
#endif

#ifndef APP_SLOT_BASE
#define APP_SLOT_BASE 0x08040000U
#endif

#ifndef APP_SLOT_ID
#define APP_SLOT_ID 0U
#endif

#ifndef APP_VERSION_MAJOR
#define APP_VERSION_MAJOR 1U
#endif

#ifndef APP_VERSION_MINOR
#define APP_VERSION_MINOR 1U
#endif

#ifndef APP_VERSION_PATCH
#define APP_VERSION_PATCH 0U
#endif

#if APP_USE_BOOTLOADER
#include "fbl_shared.h"
#endif

void CAN_Filter_Config(void);

void isotp_app_init(void);

void isotp_app_loop(uint32_t dt_ms);

void isotp_app_loop_us(uint32_t dt_us);

/**< set uds did */
void syn_uds_set_did(void);

/**< set uds services session and security mask */
void syn_uds_service_session_security(void);

#endif
