#include "rtc_time.h"
#include "main.h"

#include <stddef.h>

#define APP_RTC_MIN_YEAR 2000U
#define APP_RTC_MAX_YEAR 2063U

static AppRtcDateTime s_now = { 2026U, 1U, 1U, 0U, 0U, 0U };
static uint16_t s_ms_subsec = 0U;
static uint32_t s_uptime_sec = 0U;
static volatile bool s_initialized = false;

static uint32_t rtc_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void rtc_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static bool rtc_is_valid_bcd(uint8_t b)
{
    return ((b >> 4U) <= 9U) && ((b & 0x0FU) <= 9U);
}

static uint8_t rtc_bcd_to_bin(uint8_t b)
{
    return (uint8_t)(((b >> 4U) * 10U) + (b & 0x0FU));
}

static bool rtc_is_leap_year(uint16_t year)
{
    return ((year % 4U) == 0U) && (((year % 100U) != 0U) || ((year % 400U) == 0U));
}

static uint8_t rtc_days_in_month(uint16_t year, uint8_t month)
{
    static const uint8_t days_tbl[12] = {
        31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
    };

    if ((month < 1U) || (month > 12U)) {
        return 0U;
    }
    if ((month == 2U) && rtc_is_leap_year(year)) {
        return 29U;
    }
    return days_tbl[month - 1U];
}

static void rtc_advance_one_second(void)
{
    s_uptime_sec++;

    s_now.second++;
    if (s_now.second < 60U) {
        return;
    }
    s_now.second = 0U;

    s_now.minute++;
    if (s_now.minute < 60U) {
        return;
    }
    s_now.minute = 0U;

    s_now.hour++;
    if (s_now.hour < 24U) {
        return;
    }
    s_now.hour = 0U;

    uint8_t dim = rtc_days_in_month(s_now.year, s_now.month);
    if (s_now.day < dim) {
        s_now.day++;
        return;
    }
    s_now.day = 1U;

    if (s_now.month < 12U) {
        s_now.month++;
        return;
    }
    s_now.month = 1U;

    if (s_now.year < APP_RTC_MAX_YEAR) {
        s_now.year++;
    } else {
        s_now.year = APP_RTC_MIN_YEAR;
    }
}

void app_rtc_init(void)
{
    uint32_t primask = rtc_irq_save();
    if (!s_initialized) {
        s_now.year    = 2026U;
        s_now.month   = 1U;
        s_now.day     = 1U;
        s_now.hour    = 0U;
        s_now.minute  = 0U;
        s_now.second  = 0U;
        s_ms_subsec   = 0U;
        s_uptime_sec  = 0U;
        s_initialized = true;
    }
    rtc_irq_restore(primask);
}

void app_rtc_tick_1ms(void)
{
    if (!s_initialized) {
        return;
    }

    s_ms_subsec++;
    if (s_ms_subsec >= 1000U) {
        s_ms_subsec = 0U;
        rtc_advance_one_second();
    }
}

bool app_rtc_set_datetime(const AppRtcDateTime *dt)
{
    if (dt == NULL) {
        return false;
    }

    uint8_t max_day = rtc_days_in_month(dt->year, dt->month);
    if ((dt->year < APP_RTC_MIN_YEAR) || (dt->year > APP_RTC_MAX_YEAR) ||
        (max_day == 0U) || (dt->day < 1U) || (dt->day > max_day) ||
        (dt->hour > 23U) || (dt->minute > 59U) || (dt->second > 59U)) {
        return false;
    }

    uint32_t primask = rtc_irq_save();
    s_now         = *dt;
    s_ms_subsec   = 0U;
    s_initialized = true;
    rtc_irq_restore(primask);
    return true;
}

bool app_rtc_set_from_can_frame(const uint8_t *data, uint8_t dlc)
{
    if ((data == NULL) || (dlc < 6U)) {
        return false;
    }
    for (uint8_t i = 0U; i < 6U; i++) {
        if (!rtc_is_valid_bcd(data[i])) {
            return false;
        }
    }

    AppRtcDateTime dt;
    if (data[0] == 0x20U) {
        dt.year = (uint16_t)((rtc_bcd_to_bin(data[0]) * 100U) + rtc_bcd_to_bin(data[1]));
        dt.month = rtc_bcd_to_bin(data[2]);
        dt.day = rtc_bcd_to_bin(data[3]);
        dt.hour = rtc_bcd_to_bin(data[4]);
        dt.minute = rtc_bcd_to_bin(data[5]);
        if ((dlc >= 7U) && (data[6] != 0xFFU)) {
            if (!rtc_is_valid_bcd(data[6])) {
                return false;
            }
            dt.second = rtc_bcd_to_bin(data[6]);
        } else {
            dt.second = 0U;
        }
    } else {
        dt.year = (uint16_t)(APP_RTC_MIN_YEAR + rtc_bcd_to_bin(data[0]));
        dt.month = rtc_bcd_to_bin(data[1]);
        dt.day = rtc_bcd_to_bin(data[2]);
        dt.hour = rtc_bcd_to_bin(data[3]);
        dt.minute = rtc_bcd_to_bin(data[4]);
        dt.second = rtc_bcd_to_bin(data[5]);
    }

    return app_rtc_set_datetime(&dt);
}

bool app_rtc_get_datetime(AppRtcDateTime *out_dt)
{
    if (out_dt == NULL) {
        return false;
    }

    uint32_t primask = rtc_irq_save();
    *out_dt = s_now;
    rtc_irq_restore(primask);
    return true;
}

uint32_t app_rtc_get_uptime_sec(void)
{
    uint32_t primask = rtc_irq_save();
    uint32_t sec = s_uptime_sec;
    rtc_irq_restore(primask);
    return sec;
}

uint32_t app_rtc_pack_timestamp(const AppRtcDateTime *dt)
{
    if (dt == NULL) {
        return 0U;
    }

    uint32_t yy = (dt->year >= APP_RTC_MIN_YEAR) ? (uint32_t)(dt->year - APP_RTC_MIN_YEAR) : 0U;
    if (yy > 63U) {
        yy = 63U;
    }

    return ((yy & 0x3FU) << 26U) |
           (((uint32_t)dt->month & 0x0FU) << 22U) |
           (((uint32_t)dt->day & 0x1FU) << 17U) |
           (((uint32_t)dt->hour & 0x1FU) << 12U) |
           (((uint32_t)dt->minute & 0x3FU) << 6U) |
           ((uint32_t)dt->second & 0x3FU);
}

void app_rtc_unpack_timestamp(uint32_t packed, AppRtcDateTime *out_dt)
{
    if (out_dt == NULL) {
        return;
    }

    if (packed == 0U) {
        out_dt->year   = APP_RTC_MIN_YEAR;
        out_dt->month  = 0U;
        out_dt->day    = 0U;
        out_dt->hour   = 0U;
        out_dt->minute = 0U;
        out_dt->second = 0U;
        return;
    }

    out_dt->year   = (uint16_t)(APP_RTC_MIN_YEAR + ((packed >> 26U) & 0x3FU));
    out_dt->month  = (uint8_t)((packed >> 22U) & 0x0FU);
    out_dt->day    = (uint8_t)((packed >> 17U) & 0x1FU);
    out_dt->hour   = (uint8_t)((packed >> 12U) & 0x1FU);
    out_dt->minute = (uint8_t)((packed >> 6U) & 0x3FU);
    out_dt->second = (uint8_t)(packed & 0x3FU);
}

uint32_t app_rtc_get_packed_now(void)
{
    AppRtcDateTime now;
    if (!app_rtc_get_datetime(&now)) {
        return 0U;
    }
    return app_rtc_pack_timestamp(&now);
}
