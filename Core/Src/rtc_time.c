#include "rtc_time.h"
#include "main.h"

#define APP_RTC_INIT_MAGIC      0x32F7U
#define APP_RTC_LSE_TIMEOUT_MS  200U
#define APP_RTC_LSI_TIMEOUT_MS  50U
#define APP_RTC_SPIN_LIMIT      200000UL

static uint8_t bcd_to_bin(uint8_t bcd)
{
    return (uint8_t)(((bcd >> 4U) * 10U) + (bcd & 0x0FU));
}

static uint8_t bin_to_bcd(uint8_t bin)
{
    return (uint8_t)(((bin / 10U) << 4U) | (bin % 10U));
}

static bool rtc_enter_init_mode(void)
{
    RTC->ISR |= RTC_ISR_INIT;
    for (uint32_t i = 0UL; i < APP_RTC_SPIN_LIMIT; i++) {
        if ((RTC->ISR & RTC_ISR_INITF) != 0U) {
            return true;
        }
    }
    return false;
}

static void rtc_wait_sync(void)
{
    RTC->ISR &= (uint32_t)~RTC_ISR_RSF;
    for (uint32_t i = 0UL; i < APP_RTC_SPIN_LIMIT; i++) {
        if ((RTC->ISR & RTC_ISR_RSF) != 0U) {
            break;
        }
    }
}

static bool rtc_enable_backup_access(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR1 |= PWR_CR1_DBP;
    for (uint32_t i = 0UL; i < APP_RTC_SPIN_LIMIT; i++) {
        if ((PWR->CR1 & PWR_CR1_DBP) != 0U) {
            return true;
        }
    }
    return false;
}

void app_rtc_init(void)
{
    if (!rtc_enable_backup_access()) {
        return;
    }

    if (((RCC->BDCR & RCC_BDCR_RTCEN) != 0U) && (RTC->BKP0R == APP_RTC_INIT_MAGIC)) {
        return;
    }

    bool use_lse = false;
    RCC->BDCR |= RCC_BDCR_LSEON;
    uint32_t start_ms = HAL_GetTick();
    while ((HAL_GetTick() - start_ms) < APP_RTC_LSE_TIMEOUT_MS) {
        if ((RCC->BDCR & RCC_BDCR_LSERDY) != 0U) {
            use_lse = true;
            break;
        }
    }

    uint32_t prediv_a = 127U;
    uint32_t prediv_s = 255U;

    if (use_lse) {
        RCC->BDCR = (RCC->BDCR & ~(uint32_t)RCC_BDCR_RTCSEL) | RCC_BDCR_RTCSEL_0;
        prediv_s = 255U; /* 32768 Hz / ((127 + 1) * (255 + 1)) = 1 Hz */
    } else {
        RCC->BDCR &= ~(uint32_t)RCC_BDCR_LSEON;
        RCC->CSR |= RCC_CSR_LSION;
        start_ms = HAL_GetTick();
        while ((HAL_GetTick() - start_ms) < APP_RTC_LSI_TIMEOUT_MS) {
            if ((RCC->CSR & RCC_CSR_LSIRDY) != 0U) {
                break;
            }
        }
        RCC->BDCR = (RCC->BDCR & ~(uint32_t)RCC_BDCR_RTCSEL) | RCC_BDCR_RTCSEL_1;
        prediv_s = 249U; /* ~32000 Hz / ((127 + 1) * (249 + 1)) = 1 Hz */
    }

    RCC->BDCR |= RCC_BDCR_RTCEN;

    RTC->WPR = 0xCAU;
    RTC->WPR = 0x53U;

    if (rtc_enter_init_mode()) {
        RTC->CR &= ~(uint32_t)RTC_CR_FMT; /* 24-hour format */
        RTC->PRER = prediv_s;
        RTC->PRER |= (prediv_a << 16U);

        /* Default calendar: 2026-01-01 00:00:00 (Thursday = WDU 4) */
        RTC->TR = 0x00000000U;
        RTC->DR = ((uint32_t)0x26U << 16U) | ((uint32_t)4U << 13U) |
                  ((uint32_t)0x01U << 8U) | (uint32_t)0x01U;

        RTC->ISR &= ~(uint32_t)RTC_ISR_INIT;
        rtc_wait_sync();
        RTC->BKP0R = APP_RTC_INIT_MAGIC;
    }

    RTC->WPR = 0xFFU;
}

bool app_rtc_set_datetime(const AppRtcDateTime *dt)
{
    if (dt == NULL) {
        return false;
    }
    if ((dt->year < 2000U) || (dt->year > 2063U) ||
        (dt->month < 1U) || (dt->month > 12U) ||
        (dt->day < 1U) || (dt->day > 31U) ||
        (dt->hour > 23U) || (dt->minute > 59U) || (dt->second > 59U)) {
        return false;
    }
    if (!rtc_enable_backup_access() || ((RCC->BDCR & RCC_BDCR_RTCEN) == 0U)) {
        return false;
    }

    RTC->WPR = 0xCAU;
    RTC->WPR = 0x53U;

    bool ok = rtc_enter_init_mode();
    if (ok) {
        uint8_t yy = (uint8_t)(dt->year - 2000U);
        uint32_t tr = ((uint32_t)bin_to_bcd(dt->hour) << 16U) |
                      ((uint32_t)bin_to_bcd(dt->minute) << 8U) |
                      (uint32_t)bin_to_bcd(dt->second);
        uint32_t dr = ((uint32_t)bin_to_bcd(yy) << 16U) |
                      ((uint32_t)1U << 13U) |
                      ((uint32_t)bin_to_bcd(dt->month) << 8U) |
                      (uint32_t)bin_to_bcd(dt->day);
        RTC->TR = tr;
        RTC->DR = dr;
        RTC->ISR &= ~(uint32_t)RTC_ISR_INIT;
        rtc_wait_sync();
        RTC->BKP0R = APP_RTC_INIT_MAGIC;
    }

    RTC->WPR = 0xFFU;
    return ok;
}

bool app_rtc_get_datetime(AppRtcDateTime *out_dt)
{
    if (out_dt == NULL) {
        return false;
    }

    if ((RCC->BDCR & RCC_BDCR_RTCEN) != 0U) {
        if ((RTC->ISR & RTC_ISR_RSF) == 0U) {
            rtc_wait_sync();
        }
        /* Read TR first, then DR (RM0410 shadow-register lock requirement). */
        uint32_t tr = RTC->TR;
        uint32_t dr = RTC->DR;

        out_dt->year   = (uint16_t)(2000U + (uint16_t)bcd_to_bin((uint8_t)((dr >> 16U) & 0xFFU)));
        out_dt->month  = bcd_to_bin((uint8_t)((dr >> 8U) & 0x1FU));
        out_dt->day    = bcd_to_bin((uint8_t)(dr & 0x3FU));
        out_dt->hour   = bcd_to_bin((uint8_t)((tr >> 16U) & 0x3FU));
        out_dt->minute = bcd_to_bin((uint8_t)((tr >> 8U) & 0x7FU));
        out_dt->second = bcd_to_bin((uint8_t)(tr & 0x7FU));
        return true;
    }

    /* Fallback if backup domain / RTC oscillator could not be enabled. */
    uint32_t total_sec = HAL_GetTick() / 1000U;
    uint32_t sec_of_day = total_sec % 86400UL;
    uint32_t days = total_sec / 86400UL;

    out_dt->year   = 2026U;
    out_dt->month  = 1U;
    out_dt->day    = (uint8_t)(1U + (days % 28U));
    out_dt->hour   = (uint8_t)(sec_of_day / 3600UL);
    out_dt->minute = (uint8_t)((sec_of_day % 3600UL) / 60UL);
    out_dt->second = (uint8_t)(sec_of_day % 60UL);
    return true;
}

uint32_t app_rtc_pack_timestamp(const AppRtcDateTime *dt)
{
    if (dt == NULL) {
        return 0U;
    }

    uint32_t yy = (dt->year >= 2000U) ? (uint32_t)(dt->year - 2000U) : 0U;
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
        out_dt->year   = 2000U;
        out_dt->month  = 0U;
        out_dt->day    = 0U;
        out_dt->hour   = 0U;
        out_dt->minute = 0U;
        out_dt->second = 0U;
        return;
    }

    out_dt->year   = (uint16_t)(2000U + ((packed >> 26U) & 0x3FU));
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
