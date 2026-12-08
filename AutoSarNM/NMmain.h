#ifndef NMMAIN_H_
#define NMMAIN_H_

#include <stdbool.h>
#include <stdint.h>

#include "can_fd_message.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AUROSAR_NM_CANWAKEUP_ENABLE
#define AUROSAR_NM_CANWAKEUP_ENABLE         0U
#endif

/* Set to 1U to enter true STM32F767 STOP mode with EXTI wakeup in Bus-Sleep;
 * 0U keeps logical Bus-Sleep with CAN RX & debugger/UDS responsiveness active. */
#ifndef NM_SLEEP_LOW_POWER_MODE
#define NM_SLEEP_LOW_POWER_MODE             0U
#endif

/* 1U: Virtual KL15 starts ON at reset (KEY_UP or DID 0xF195 toggles it);
 * 0U: KL15 starts OFF unless NM_KL15_USE_PIN_LEVEL=1U reads PA0 pin level. */
#ifndef NM_KL15_START_ACTIVE
#define NM_KL15_START_ACTIVE                1U
#endif

#ifndef NM_KL15_USE_PIN_LEVEL
#define NM_KL15_USE_PIN_LEVEL               0U
#endif

#ifndef NM_USE_STATUS_LEDS
#define NM_USE_STATUS_LEDS                  1U
#endif

/* AUTOSAR CanNm CAN IDs & Timings (ported directly from S32K344_DEMO) */
#define CAN_ID_VEH_RX_NM                    (0x1801FF0AU) /* 402784010: NM RX base ID   */
#define CAN_ID_VEH_RX_NM_MASK               (0x1FFFFF00U) /* Mask low 8-bit node ID     */
#define CAN_ID_VEH_TX_NM                    (0x18EEFF02U) /* Own ECU NM TX extended ID  */
#define CAN_ID_VEH_TX_NM_MASK               (0x1FFFFF00U) /* Peer 0x18EEFFxx RX mask    */

#define CANNM_REPEAT_MEG_TIME               3300U         /* Repeat Message time (ms)   */
#define CANNM_IMMEDIATE_TRANSMISSION_COUNT  10U           /* Fast TX frame burst count  */
#define CANNM_IMMEDIATE_CYCLE_TIME          20U           /* Fast TX period (ms)        */
#define CANNM_NM_TIMEOUT_TIME               2500U         /* NM timeout to PBSM (ms)    */
#define CANNM_MSG_CYCLE_TIME                1000U         /* Normal NM period (ms)      */
#define CANNM_MSG_TIMEOUT_TIME              2000U         /* TX timeout monitor (ms)    */
#define CANNM_CBV_POSITION                  1U            /* Control Bit Vector byte    */
#define CANNM_NODE_ID_POSITION              0U            /* Source Node ID byte        */
#define CANNM_WAIT_BUS_SLEEP_TIME           1500U         /* Prepare Bus-Sleep (ms)     */
#define CANNM_BSM_WAITSLP_TIME              500U          /* BSM pre-sleep wait (ms)    */
#define AUROSAR_NM_UDS_OVERTIME             5000U         /* UDS activity keep-awake ms */

typedef struct {
    CAN_FD_MESSAGE Message;
} CAN_TX_BufType;

/* ── Simulink AutoSarNm Model Callbacks ──────────────────────────────────── */
void NM_SetNmMsgCycle(unsigned int Cycle);
void NM_SetNmMsgEnable(unsigned char Enable);
void NM_SetAppMsgEnable(unsigned char Enable);
void NM_ResetCanNmSendCnt(void);
void NM_PbsmGetWkupMode(unsigned char reset);
void NM_EnterSleepMode(void);
void NM_BsmGetWkupMode(void);
void NM_CanNmRecvCallBack(CAN_FD_MESSAGE *Data);
void NM_CanNmSendCallBack(CAN_TX_BufType *buf);
void NM_NotifyUdsActivity(void);
void NM_ResetWKUPMode(void);

/* ── STM32F767 HAL Runtime & UDS Integration API ─────────────────────────── */
void    NM_STM32_Init(void);
void    NM_STM32_Tick1ms(void);
bool    NM_IsNmRxCanId(uint32_t ext_id);
void    NM_HandleRxCanFrame(uint32_t ext_id, const uint8_t *data, uint8_t dlc);
void    NM_SetNormalCommEnabled(uint8_t rx_enabled, uint8_t tx_enabled);
void    NM_SetNmCommEnabled(uint8_t rx_enabled, uint8_t tx_enabled);
void    NM_SetKL15(uint8_t active);
uint8_t NM_GetKL15(void);
bool    NM_IsAppTxEnabled(void);
bool    NM_IsNmTxEnabled(void);
void    NM_GetDiagStatusBytes(uint8_t out_buf[6]);

#ifdef __cplusplus
}
#endif

#endif /* NMMAIN_H_ */
