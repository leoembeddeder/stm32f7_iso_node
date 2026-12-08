# STM32F767IGT6 UDS Bootloader (FBL) & A/B Dual-Slot Swap

Production ISO 14229-1 **17-Step 3-Phase Flash Bootloader** for `stm32f7_iso_node` on **STM32F767IGT6** (1 MB Single-Bank Flash, `nDBANK = 1`).

---

## 1. STM32F767IGT6 1 MB Flash Partition Map

| Sector | Address Range | Size | Owner | Notes |
|---|---|---|---|---|
| **Sectors 0–2** | `0x08000000 – 0x08017FFF` | 96 KB | **Bootloader (`fbl_stm32f767`)** | Reset entry, ISO-TP + UDS Phase #2, A/B selection & rollback |
| **Sector 3** | `0x08018000 – 0x0801FFFF` | 32 KB | **BootMeta (`SYN_ParamStore`)** | Active/pending slot, 3-attempt trial counter, anti-rollback min version, VIN & fingerprint |
| **Sector 4** | `0x08020000 – 0x0803FFFF` | 128 KB | **App Settings (`APP_USE_BOOTLOADER=1`)** | Application wear-leveling settings |
| **Sector 5** | `0x08040000 – 0x0807FFFF` | 256 KB | **Slot 0 / Bank A (`app_bank_a`)** | `SYN_FBL_AppHeader` @ `0x08040000`, `SCB->VTOR` @ `0x08040200` |
| **Sector 6** | `0x08080000 – 0x080BFFFF` | 256 KB | **Slot 1 / Bank B (`app_bank_b`)** | `SYN_FBL_AppHeader` @ `0x08080000`, `SCB->VTOR` @ `0x08080200` |
| **Sector 7** | `0x080C0000 – 0x080FFFFF` | 256 KB | **App DTC Store (`APP_USE_BOOTLOADER=1`)** | Persists DTC state across A/B swaps |

> **Zero Regression on Standalone `modbus`:** The original `modbus` target builds with `APP_USE_BOOTLOADER=0` and keeps its standalone Flash layout (`0x08000000`) unchanged.

---

## 2. Architecture & Safety Mechanisms

- **Mandatory 512-byte Header + VTOR Alignment:** Each slot reserves `0x200` bytes at slot base (`0x00..0x17` `SYN_FBL_AppHeader`, `0x18..0x1FF` `0xFF`), placing the Cortex-M7 interrupt vector table at `+0x200` (`SCB->VTOR` aligned for 126 vectors).
- **Trial Boot & Automatic Rollback:** Routine `0x31 0x01 0xFF 0x01` sets `pending_slot` with `trial_boots_left = 3`. On boot, `fbl_select_boot_slot()` consumes one trial attempt; when the new Application starts cleanly, `fbl_app_confirm_running_slot()` promotes `pending_slot` -> `active_slot`. After 3 failed boots without confirmation, FBL automatically rolls back to the previous confirmed slot.
- **Monotonic Anti-Rollback:** `min_ver` in `SYN_FBL_BootMeta` advances when an application confirms; `0x31 0x01 0xFF 0x01` rejects older versions (`0x04 = FBL_VAL_ERR_ROLLBACK`).
- **Real CRC-32 & Vector Checks:** Both Flash validation and pre-download/boot checks verify IEEE 802.3 CRC-32 (`syn_crc32`), valid SRAM MSP, and Thumb `Reset_Handler` strictly inside the target slot.
- **NRC `0x78` (RCRRP) During 256 KB Erase:** Before `HAL_FLASHEx_Erase()`, FBL transmits `03 7F 31 78` on `0x7E8` so the tester waits cleanly instead of timing out at `P2 = 50 ms`.
- **Cortex-M7 D-Cache & Handover Coherency:** `SCB_CleanInvalidateDCache()` runs after Flash erase/write, caches + MPU + interrupts are cleanly torn down before jumping to Application, and RTC backup registers `RTC->BKP1R`/`BKP2R` pass handover magic across resets without disturbing `RTC->BKP0R`.

---

## 3. Keil uVision 5 Build & Flash Workflow

Open **`MDK-ARM/stm32f7_uds_fbl.uvmpw`**:

1. Build **`fbl_stm32f767`** (`Bootloader/MDK-ARM/fbl_stm32f767.uvprojx`) and flash at `0x08000000`.
2. Build **`app_bank_a`** and **`app_bank_b`** targets in `MDK-ARM/modbus.uvprojx`.
3. Patch application binaries with `SYN_FBL_AppHeader`:
   ```bash
   python tools/patch_header.py MDK-ARM/app_bank_a/app_bank_a.bin --version 1.1.0 --slot a
   python tools/patch_header.py MDK-ARM/app_bank_b/app_bank_b.bin --version 1.2.0 --slot b
   ```
4. Initial provisioning: flash patched `app_bank_a.bin` at `0x08040000`.
5. Run OTA A/B updates over CAN (`0x7E0`/`0x7DF` -> `0x7E8`, 500 kbps):
   ```bash
   python tools/uds_ota_flasher.py --interface pcan --channel PCAN_USBBUS1 \
       --bin-a MDK-ARM/app_bank_a/app_bank_a.bin \
       --bin-b MDK-ARM/app_bank_b/app_bank_b.bin
   ```

Hold **`KEY0` (`PH3`)** LOW at reset to force Bootloader recovery mode (`DefaultSession` `0x01`).
