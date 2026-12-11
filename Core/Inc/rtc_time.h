#ifndef __RTC_TIME_H__
#define __RTC_TIME_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Calendar date/time maintained by the 1 ms SysTick software clock. */
typedef struct {
    uint16_t year;  /**< Full calendar year (2000..2063) */
    uint8_t month;  /**< Month (1..12) */
    uint8_t day;    /**< Day of month (1..31) */
    uint8_t hour;   /**< Hour (0..23) */
    uint8_t minute; /**< Minute (0..59) */
    uint8_t second; /**< Second (0..59) */
} AppRtcDateTime;

/**
 * @brief Initialize the 1 ms timer-driven software calendar clock.
 *
 * Sets the default epoch 2026-01-01 00:00:00 if not yet initialized (zero boot
 * delay, no LSE/LSI oscillator or hardware RTC peripheral dependency).
 */
void app_rtc_init(void);

/**
 * @brief Advance the software calendar clock by 1 ms.
 *
 * Must be called once every 1 ms from the SysTick_Handler ISR.
 */
void app_rtc_tick_1ms(void);

/**
 * @brief Set the software calendar date and time (24-hour format).
 *
 * @param dt Pointer to calendar date/time (year 2000..2063).
 * @return true on success, false if dt is NULL or contains an invalid field.
 */
bool app_rtc_set_datetime(const AppRtcDateTime *dt);

/**
 * @brief Parse a single-frame CAN time-sync payload (BCD) and update the software clock.
 *
 * Supports:
 * - 6/7-byte BCD CC YY MM DD hh mm [ss] (e.g. 20 26 12 10 05 51 FF FF -> 2026-12-10 05:51:00;
 *   or 20 26 12 10 05 51 30 FF -> 2026-12-10 05:51:30) when data[0] == 0x20.
 * - 6-byte BCD YY MM DD hh mm ss (e.g. 26 12 10 05 51 30 FF FF -> 2026-12-10 05:51:30)
 *   when data[0] != 0x20.
 *
 * @param data Pointer to CAN payload bytes.
 * @param dlc  Payload length in bytes (must be >= 6).
 * @return true if valid and clock updated, false otherwise.
 */
bool app_rtc_set_from_can_frame(const uint8_t *data, uint8_t dlc);

/**
 * @brief Read the current software calendar date and time atomically.
 *
 * @param out_dt Output pointer to receive calendar fields.
 * @return true if out_dt is non-NULL and populated, false otherwise.
 */
bool app_rtc_get_datetime(AppRtcDateTime *out_dt);

/**
 * @brief Return monotonic elapsed seconds since app_rtc_init().
 */
uint32_t app_rtc_get_uptime_sec(void);

/**
 * @brief Pack a calendar timestamp losslessly into 32 bits.
 *
 * Layout: [31:26] year-2000, [25:22] month, [21:17] day, [16:12] hour,
 * [11:6] minute, [5:0] second.
 */
uint32_t app_rtc_pack_timestamp(const AppRtcDateTime *dt);

/**
 * @brief Unpack a 32-bit packed DTC occurrence timestamp into calendar fields.
 */
void app_rtc_unpack_timestamp(uint32_t packed, AppRtcDateTime *out_dt);

/**
 * @brief Capture current software clock timestamp as a packed 32-bit value.
 */
uint32_t app_rtc_get_packed_now(void);

#ifdef __cplusplus
}
#endif

#endif /* __RTC_TIME_H__ */
