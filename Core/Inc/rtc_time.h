#ifndef __RTC_TIME_H__
#define __RTC_TIME_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Calendar date/time representation derived from STM32F767 hardware RTC. */
typedef struct {
    uint16_t year;  /**< Full calendar year (2000..2063) */
    uint8_t month;  /**< Month (1..12) */
    uint8_t day;    /**< Day of month (1..31) */
    uint8_t hour;   /**< Hour (0..23) */
    uint8_t minute; /**< Minute (0..59) */
    uint8_t second; /**< Second (0..59) */
} AppRtcDateTime;

/**
 * @brief Initialize the STM32F767 hardware RTC via CMSIS (auto LSE -> LSI fallback).
 *
 * Preserves an already-initialized backup-domain RTC across warm resets.
 */
void app_rtc_init(void);

/**
 * @brief Set the STM32F767 hardware RTC date and time (24-hour format).
 *
 * @param dt Pointer to calendar date/time (year 2000..2063).
 * @return true on success, false if parameters or RTC write failed.
 */
bool app_rtc_set_datetime(const AppRtcDateTime *dt);

/**
 * @brief Read the current STM32F767 hardware RTC date and time (with tick fallback).
 *
 * @param out_dt Output pointer to receive calendar fields.
 * @return true if out_dt is non-NULL and populated, false otherwise.
 */
bool app_rtc_get_datetime(AppRtcDateTime *out_dt);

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
 * @brief Capture current RTC timestamp as a packed 32-bit value.
 */
uint32_t app_rtc_get_packed_now(void);

#ifdef __cplusplus
}
#endif

#endif /* __RTC_TIME_H__ */
