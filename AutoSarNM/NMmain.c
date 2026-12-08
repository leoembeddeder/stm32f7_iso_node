#include "NMmain.h"
#include "AutoSarNm.h"

#include "can.h"
#include "gpio.h"
#include "main.h"

#include <string.h>

#define NM_BKP_WKUP_MAGIC_CAN   0x4E4D4341U /* "NMCA": CAN wakeup from STOP   */
#define NM_BKP_WKUP_MAGIC_KL15  0x4E4D4B4CU /* "NMKL": KL15 wakeup from STOP  */
#define NM_KEY_DEBOUNCE_MS      30U

/* Global variables referenced directly by Simulink generated AutoSarNm.c */
uint32_T CANNM_cntAuroSarNMFrameRecvCnt = 0U;
uint32_T CANNM_cntAuroSarNMFrameSendCnt = 0U;
uint8_T  CANNM_stRMSReq                = 0U;
uint8_T  AutoSarNM_stWKUPMode          = 0xFFU;
uint8_T  AutoSarNM_cntUDSMsgRxCnt      = 0U;
uint8_T  BSW_stKL15                    = 0U;

/* Adapter scheduler & UDS 0x28 CommunicationControl gating state */
static uint32_t s_nm_ms_tick            = 0U;
static uint32_t s_nm_last_step_ms       = 0U;
static uint32_t s_nm_last_tx_ms         = 0U;
static uint32_t s_nm_tx_period_ms       = CANNM_MSG_CYCLE_TIME;
static uint8_t  s_nm_tx_enable          = 0U;
static uint8_t  s_nm_tx_due_now         = 0U;
static uint8_t  s_app_tx_enable         = 0U;
static uint8_t  s_nm_rx_comm_disabled   = 0U;
static uint8_t  s_nm_tx_comm_disabled   = 0U;
static uint8_t  s_app_rx_comm_disabled  = 0U;
static uint8_t  s_app_tx_comm_disabled  = 0U;
static uint8_t  s_nm_sleeping           = 0U;
static uint32_t s_nm_led_blink_ms       = 0U;

static uint8_t  s_key_stable            = 0U;
static uint8_t  s_key_raw_prev          = 0U;
static uint32_t s_key_debounce_ms       = 0U;

static uint32_t nm_consume_stop_wakeup_reason(void)
{
    uint32_t val = RTC->BKP4R;
    if ((val == NM_BKP_WKUP_MAGIC_CAN) || (val == NM_BKP_WKUP_MAGIC_KL15)) {
        __HAL_RCC_PWR_CLK_ENABLE();
        PWR->CR1 |= PWR_CR1_DBP;
        (void)PWR->CR1;
        RTC->BKP4R = 0U;
        __DSB();
        return val;
    }
    return 0U;
}

static uint8_t nm_read_key_up_pin(void)
{
    return (HAL_GPIO_ReadPin(KEY_UP_GPIO_Port, KEY_UP_Pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static void nm_poll_kl15_input(void)
{
    uint8_t raw = nm_read_key_up_pin();
    if (raw != s_key_raw_prev) {
        s_key_raw_prev = raw;
        s_key_debounce_ms = s_nm_ms_tick;
    } else if ((s_nm_ms_tick - s_key_debounce_ms) >= NM_KEY_DEBOUNCE_MS) {
        if (raw != s_key_stable) {
#if NM_KL15_USE_PIN_LEVEL
            s_key_stable = raw;
            BSW_stKL15 = raw;
            if (raw != 0U) {
                s_nm_sleeping = 0U;
            }
#else
            uint8_t prev_stable = s_key_stable;
            s_key_stable = raw;
            if ((prev_stable == 0U) && (raw != 0U)) {
                BSW_stKL15 = (BSW_stKL15 == 0U) ? 1U : 0U;
                if (BSW_stKL15 != 0U) {
                    s_nm_sleeping = 0U;
                }
            }
#endif
        }
    }
}

static void nm_try_tx_poll(void)
{
    if ((s_nm_tx_enable == 0U) || (s_nm_tx_comm_disabled != 0U) || (s_nm_tx_period_ms == 0U)) {
        return;
    }

    if ((s_nm_tx_due_now == 0U) && ((s_nm_ms_tick - s_nm_last_tx_ms) < s_nm_tx_period_ms)) {
        return;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) {
        return;
    }

    CAN_TX_BufType tx_buf;
    tx_buf.Message = CAN_msgAutoSarNmFrame;

    uint8_t dlc = tx_buf.Message.Length;
    if (dlc > 8U) {
        dlc = 8U;
    }

    CAN_TxHeaderTypeDef tx_hdr = {0};
    tx_hdr.ExtId              = tx_buf.Message.ID & 0x1FFFFFFFU;
    tx_hdr.IDE                = (tx_buf.Message.Extended != 0U) ? CAN_ID_EXT : CAN_ID_STD;
    if (tx_hdr.IDE == CAN_ID_STD) {
        tx_hdr.StdId = tx_buf.Message.ID & 0x7FFU;
    }
    tx_hdr.RTR                = CAN_RTR_DATA;
    tx_hdr.DLC                = dlc;
    tx_hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox = 0U;
    if (HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, tx_buf.Message.Data, &mailbox) == HAL_OK) {
        s_nm_last_tx_ms = s_nm_ms_tick;
        s_nm_tx_due_now = 0U;
        NM_CanNmSendCallBack(&tx_buf);
    }
}

static void nm_update_status_led(void)
{
#if NM_USE_STATUS_LEDS
    if ((AutoSarNM_sts == AutoSarNM_RMS) || (AutoSarNM_sts == AutoSarNM_NOS)) {
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET); /* Active-LOW ON */
    } else if (AutoSarNM_sts == AutoSarNM_RSS) {
        if ((s_nm_ms_tick - s_nm_led_blink_ms) >= 150U) {
            s_nm_led_blink_ms = s_nm_ms_tick;
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        }
    } else if (AutoSarNM_sts == AutoSarNM_PBSM) {
        if ((s_nm_ms_tick - s_nm_led_blink_ms) >= 400U) {
            s_nm_led_blink_ms = s_nm_ms_tick;
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        }
    } else {
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET); /* OFF in BSM */
    }
#endif
}

/* ── Simulink Model Callbacks ────────────────────────────────────────────── */
void NM_SetNmMsgCycle(unsigned int Cycle)
{
    s_nm_tx_period_ms = (uint32_t)Cycle;
}

void NM_SetNmMsgEnable(unsigned char Enable)
{
    uint8_t en = (Enable == 0U) ? 0U : 1U;
    if ((en != 0U) && (s_nm_tx_enable == 0U)) {
        s_nm_tx_due_now = 1U; /* Emit NM frame immediately upon entering active NM */
    }
    s_nm_tx_enable = en;
}

void NM_SetAppMsgEnable(unsigned char Enable)
{
    s_app_tx_enable = (Enable == 0U) ? 0U : 1U;
}

void NM_ResetCanNmSendCnt(void)
{
    CANNM_cntAuroSarNMFrameSendCnt = 0U;
}

void NM_ResetWKUPMode(void)
{
    AutoSarNM_stWKUPMode = 0xFFU;
}

void NM_PbsmGetWkupMode(unsigned char reset)
{
    static uint32_t s_rx_cnt_delay = 0U;
    if (reset != 0U) {
        s_rx_cnt_delay = CANNM_cntAuroSarNMFrameRecvCnt;
        return;
    }

    if (AutoSarNM_stWKUPMode != 0xFFU) {
        return;
    }

    if (BSW_stKL15 != 0U) {
        AutoSarNM_stWKUPMode = 0x00U; /* Active wakeup (KL15 / UDS) */
    } else if (s_rx_cnt_delay != CANNM_cntAuroSarNMFrameRecvCnt) {
        s_rx_cnt_delay = CANNM_cntAuroSarNMFrameRecvCnt;
        AutoSarNM_stWKUPMode = 0x01U; /* Passive CAN NM wakeup */
    }
}

void NM_BsmGetWkupMode(void)
{
    uint32_t stop_wkup = nm_consume_stop_wakeup_reason();
    if (stop_wkup == NM_BKP_WKUP_MAGIC_KL15) {
        BSW_stKL15 = 1U;
        AutoSarNM_stWKUPMode = 0x00U;
    } else if (stop_wkup == NM_BKP_WKUP_MAGIC_CAN) {
        AutoSarNM_stWKUPMode = 0x01U;
    } else if (BSW_stKL15 != 0U) {
        AutoSarNM_stWKUPMode = 0x00U;
    } else {
        AutoSarNM_stWKUPMode = 0xFFU;
    }
}

void NM_CanNmSendCallBack(CAN_TX_BufType *buf)
{
    (void)buf;
    CANNM_cntAuroSarNMFrameSendCnt++;
}

void NM_CanNmRecvCallBack(CAN_FD_MESSAGE *Data)
{
    if (Data == NULL) {
        return;
    }
    if (Data->Length > CANNM_CBV_POSITION) {
        if ((Data->Data[CANNM_CBV_POSITION] & 0x01U) != 0U) {
            CANNM_stRMSReq++;
        }
    }
    CANNM_cntAuroSarNMFrameRecvCnt++;
}

void NM_NotifyUdsActivity(void)
{
    AutoSarNM_cntUDSMsgRxCnt++;
    if ((AutoSarNM_stWKUPMode == 0xFFU) &&
        ((AutoSarNM_sts == AutoSarNM_BSM) || (AutoSarNM_sts == AutoSarNM_PBSM))) {
        AutoSarNM_stWKUPMode = 0x00U;
        s_nm_sleeping = 0U;
    }
}

void NM_EnterSleepMode(void)
{
    NM_SetAppMsgEnable(0U);
    NM_SetNmMsgEnable(0U);
    s_nm_sleeping = 1U;

#if NM_USE_STATUS_LEDS
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
#endif

#if NM_SLEEP_LOW_POWER_MODE
    GPIO_InitTypeDef gpio = {0};

    (void)HAL_CAN_Stop(&hcan1);

    /* Configure KEY_UP (PA0, rising) and CAN1_RX (PA11, falling) as EXTI wakeup lines */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin   = KEY_UP_Pin;
    gpio.Mode  = GPIO_MODE_IT_RISING;
    gpio.Pull  = GPIO_PULLDOWN;
    HAL_GPIO_Init(KEY_UP_GPIO_Port, &gpio);

    gpio.Pin   = GPIO_PIN_11;
    gpio.Mode  = GPIO_MODE_IT_FALLING;
    gpio.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    __HAL_GPIO_EXTI_CLEAR_IT(KEY_UP_Pin | GPIO_PIN_11);
    HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
    HAL_NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 1U, 0U);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    HAL_SuspendTick();
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    HAL_ResumeTick();

    uint32_t magic = (__HAL_GPIO_EXTI_GET_IT(KEY_UP_Pin) != 0U) ? NM_BKP_WKUP_MAGIC_KL15
                                                                : NM_BKP_WKUP_MAGIC_CAN;
    __HAL_GPIO_EXTI_CLEAR_IT(KEY_UP_Pin | GPIO_PIN_11);
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR1 |= PWR_CR1_DBP;
    (void)PWR->CR1;
    RTC->BKP4R = magic;
    __DSB();

    NVIC_SystemReset();
#endif
}

/* ── STM32F767 HAL Runtime & UDS Integration API ─────────────────────────── */
void NM_STM32_Init(void)
{
    s_nm_ms_tick = 0U;
    s_nm_last_step_ms = 0U;
    s_nm_last_tx_ms = 0U;
    s_nm_tx_period_ms = CANNM_MSG_CYCLE_TIME;
    s_nm_tx_enable = 0U;
    s_nm_tx_due_now = 0U;
    s_app_tx_enable = 0U;
    s_nm_rx_comm_disabled = 0U;
    s_nm_tx_comm_disabled = 0U;
    s_app_rx_comm_disabled = 0U;
    s_app_tx_comm_disabled = 0U;
    s_nm_sleeping = 0U;
    s_nm_led_blink_ms = 0U;

    CANNM_cntAuroSarNMFrameRecvCnt = 0U;
    CANNM_cntAuroSarNMFrameSendCnt = 0U;
    CANNM_stRMSReq = 0U;
    AutoSarNM_stWKUPMode = 0xFFU;
    AutoSarNM_cntUDSMsgRxCnt = 0U;

    s_key_stable = nm_read_key_up_pin();
    s_key_raw_prev = s_key_stable;
    s_key_debounce_ms = 0U;

#if NM_KL15_USE_PIN_LEVEL
    BSW_stKL15 = s_key_stable;
#else
    BSW_stKL15 = (uint8_T)NM_KL15_START_ACTIVE;
#endif

    AutoSarNm_initialize();
    /* Evaluate initial BSM->RMS transition and transmit first NM frame immediately */
    AutoSarNm_step();
    nm_try_tx_poll();
    nm_update_status_led();
}

void NM_STM32_Tick1ms(void)
{
    s_nm_ms_tick++;
    nm_poll_kl15_input();

    if ((s_nm_ms_tick - s_nm_last_step_ms) >= AUROSAR_NM_MODEL_RUN_STEP) {
        s_nm_last_step_ms += AUROSAR_NM_MODEL_RUN_STEP;
        AutoSarNm_step();
    }

    nm_try_tx_poll();
    nm_update_status_led();
}

bool NM_IsNmRxCanId(uint32_t ext_id)
{
    uint32_t masked_rx = ext_id & CAN_ID_VEH_RX_NM_MASK;
    uint32_t masked_tx = ext_id & CAN_ID_VEH_TX_NM_MASK;

    if (ext_id == CAN_ID_VEH_TX_NM) {
        return false;
    }
    return (masked_rx == (CAN_ID_VEH_RX_NM & CAN_ID_VEH_RX_NM_MASK)) ||
           (masked_tx == (CAN_ID_VEH_TX_NM & CAN_ID_VEH_TX_NM_MASK));
}

void NM_HandleRxCanFrame(uint32_t ext_id, const uint8_t *data, uint8_t dlc)
{
    if ((data == NULL) || (s_nm_rx_comm_disabled != 0U) || !NM_IsNmRxCanId(ext_id)) {
        return;
    }

    CAN_FD_MESSAGE msg;
    memset(&msg, 0, sizeof(msg));
    msg.ProtocolMode = 0U;
    msg.Extended = 1U;
    msg.Length = (dlc > 8U) ? 8U : dlc;
    msg.DLC = msg.Length;
    msg.ID = ext_id & 0x1FFFFFFFU;
    memcpy(msg.Data, data, msg.Length);

    s_nm_sleeping = 0U;
    NM_CanNmRecvCallBack(&msg);
}

void NM_SetNormalCommEnabled(uint8_t rx_enabled, uint8_t tx_enabled)
{
    s_app_rx_comm_disabled = (rx_enabled == 0U) ? 1U : 0U;
    s_app_tx_comm_disabled = (tx_enabled == 0U) ? 1U : 0U;
}

void NM_SetNmCommEnabled(uint8_t rx_enabled, uint8_t tx_enabled)
{
    s_nm_rx_comm_disabled = (rx_enabled == 0U) ? 1U : 0U;
    s_nm_tx_comm_disabled = (tx_enabled == 0U) ? 1U : 0U;
}

void NM_SetKL15(uint8_t active)
{
    BSW_stKL15 = (active == 0U) ? 0U : 1U;
    if (BSW_stKL15 != 0U) {
        s_nm_sleeping = 0U;
    }
}

uint8_t NM_GetKL15(void)
{
    return (uint8_t)BSW_stKL15;
}

bool NM_IsAppTxEnabled(void)
{
    return (s_app_tx_enable != 0U) && (s_app_tx_comm_disabled == 0U);
}

bool NM_IsNmTxEnabled(void)
{
    return (s_nm_tx_enable != 0U) && (s_nm_tx_comm_disabled == 0U);
}

void NM_GetDiagStatusBytes(uint8_t out_buf[6])
{
    if (out_buf == NULL) {
        return;
    }
    out_buf[0] = (uint8_t)AutoSarNM_sts;
    out_buf[1] = (uint8_t)BSW_stKL15;
    out_buf[2] = (uint8_t)AutoSarNM_stWKUPMode;
    out_buf[3] = NM_IsNmTxEnabled() ? 1U : 0U;
    out_buf[4] = NM_IsAppTxEnabled() ? 1U : 0U;
    out_buf[5] = (uint8_t)((s_app_rx_comm_disabled << 0U) |
                           (s_app_tx_comm_disabled << 1U) |
                           (s_nm_rx_comm_disabled << 2U) |
                           (s_nm_tx_comm_disabled << 3U) |
                           (s_nm_sleeping << 4U));
}
