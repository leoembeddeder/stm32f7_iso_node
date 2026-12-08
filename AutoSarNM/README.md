# AUTOSAR CAN Network Management (`AutoSarNM`) for `stm32f7_iso_node`

Direct port of `@leoembeddeder`'s tested Simulink AUTOSAR `CanNm` (`AutoSarNm`) state machine from `leoembeddeder/S32K344_DEMO` onto **STM32F767IGT6** (`HAL_CAN` + `TIM2` 1 ms scheduler).

---

## 1. Ported Core vs. STM32F767 Adapter

- **Unmodified State Machine Core:** `AutoSarNm.c`, `AutoSarNm.h`, `AutoSarNm_data.c`, `AutoSarNm_private.h`, `AutoSarNm_types.h`, `can_fd_message.h`, and `rtwtypes.h` preserve the tested S32K344 Simulink Coder `BSM <-> PBSM <-> ALL (RMS / NOS / RSS)` logic identically.
- **STM32F767 Adapter (`NMmain.h` / `NMmain.c`):** Replaces NXP S32K344 MCAL (`FlexCAN`, `Wkpu`, `Dio`, `Mcu`, `Gpt`, `Wdg`) with STM32F767 HAL (`CAN1`, `KEY_UP` `PA0`, `LED0` `PB1`, `TIM2` 1 ms tick, and optional `PWR_EnterSTOPMode`).

---

## 2. CAN Identifiers & Timing Parameters

| Parameter | Value | Description |
|---|---|---|
| **TX NM CAN ID** | `0x18EEFF02` (29-bit Ext, 8 B) | Periodic `AutoSarNM` frame emitted by this ECU |
| **RX NM CAN IDs** | `0x1801FFxx` & peer `0x18EEFFxx` | Filter Banks 1 & 2 (`0x1FFFFF00` mask); bit 0 of `Data[1]` (`CBV_RMR`) triggers RMS |
| **Main Step (`AutoSarNm_step`)** | `10 ms` | State machine execution step (`AUROSAR_NM_MODEL_RUN_STEP`) |
| **Immediate Burst (`RMS`)** | `10` frames @ `20 ms` | First frame on bus after wakeup is guaranteed NM (`CANNM_IMMEDIATE_*`) |
| **Repeat Message Timer** | `3300 ms` | `CANNM_REPEAT_MEG_TIME` |
| **Normal Cycle** | `1000 ms` | `CANNM_MSG_CYCLE_TIME` |
| **NM Timeout (`RSS -> PBSM`)** | `2500 ms` | `CANNM_NM_TIMEOUT_TIME` |
| **Wait Bus-Sleep (`PBSM -> BSM`)** | `1500 ms` | `CANNM_WAIT_BUS_SLEEP_TIME` |
| **UDS Keep-Awake Overtime** | `5000 ms` | `AUROSAR_NM_UDS_OVERTIME` refreshed on every UDS request |

---

## 3. Bench Testing & Diagnostics

- **Virtual / Physical KL15 Ignition:**
  - Defaults to `NM_KL15_START_ACTIVE = 1U` so existing UDS bench sessions stay awake out-of-the-box.
  - Press **`KEY_UP` (`PA0`)** (debounced 30 ms) to toggle virtual KL15 ON/OFF (or define `NM_KL15_USE_PIN_LEVEL=1U` to mirror a real latched ignition signal on `PA0`).
- **Diagnostic DIDs:**
  - **`0xF194` (6 bytes, RO):** `[AutoSarNM_sts, BSW_stKL15, AutoSarNM_stWKUPMode, nm_tx_en, app_tx_en, comm_ctrl_mask]`
    - `AutoSarNM_sts`: `0=BSM`, `1=PBSM`, `2=RMS`, `3=NOS`, `4=RSS`
  - **`0xF195` (1 byte, RW):** Remote KL15 control (`0x00` = KL15 OFF -> observes `NOS -> RSS (2500ms) -> PBSM (1500ms) -> BSM`, `0x01` = KL15 ON).
- **`0x28 CommunicationControl`:** Gates `commType = 0x01` (Normal), `0x02` (NM), `0x03` (Normal+NM) cleanly while keeping `0x7E0`/`0x7E8` diagnostic transport active, and automatically restores comm on return to `DefaultSession` (`0x10 0x01`).
- **True Low-Power Mode (`NM_SLEEP_LOW_POWER_MODE`):** Set `NM_SLEEP_LOW_POWER_MODE=1U` to enter STM32F767 `STOP` mode on `BSM` with `PA0` (`EXTI0`) and `PA11` (`EXTI15_10` CAN1 RX) wakeup + reset-on-wake via `RTC->BKP4R`.

Build **Keil target `modbus`** directly (`MDK-ARM/modbus.uvprojx`), or compile with `-DAPP_ENABLE_AUTOSAR_NM=0` to disable NM cleanly.
