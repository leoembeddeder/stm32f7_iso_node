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

#ifndef APP_ENABLE_AUTOSAR_NM
#define APP_ENABLE_AUTOSAR_NM 1U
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
