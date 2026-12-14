#include "rtc_time.h"

#if !defined(APP_RTC_HOST_TEST)
#include "main.h"
#include "usart.h"
#endif

#include <stdio.h>
#include <string.h>

#define APP_RTC_MIN_YEAR       2000U
#define APP_RTC_MAX_YEAR       2063U
#define APP_RTC_UART_RING_SIZE 128U
#define APP_RTC_CMD_BUF_SIZE   64U
#define APP_RTC_RESP_BUF_SIZE  80U

/* 2026-01-01 is Thursday (ISO weekday 4) */
static AppRtcDateTime s_now = { 2026U, 1U, 1U, 4U, 0U, 0U, 0U };
static uint16_t s_ms_subsec = 0U;
static uint32_t s_uptime_sec = 0U;
static volatile bool s_initialized = false;

#if !defined(APP_RTC_HOST_TEST)
static uint8_t s_uart3_rx_ring[APP_RTC_UART_RING_SIZE];
static volatile uint32_t s_uart3_rx_head = 0U;
static volatile uint32_t s_uart3_rx_tail = 0U;
static uint8_t s_uart3_rx_byte = 0U;
static char s_uart3_cmd_buf[APP_RTC_CMD_BUF_SIZE];
static uint8_t s_uart3_cmd_len = 0U;
static bool s_uart3_cmd_overflow = false;
#endif

static uint32_t rtc_irq_save(void)
{
#if defined(APP_RTC_HOST_TEST)
    return 0U;
#else
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
#endif
}

static void rtc_irq_restore(uint32_t primask)
{
#if defined(APP_RTC_HOST_TEST)
    (void)primask;
#else
    __set_PRIMASK(primask);
#endif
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

uint8_t app_rtc_calc_weekday(uint16_t year, uint8_t month, uint8_t day)
{
    uint8_t max_day = rtc_days_in_month(year, month);
    if ((year < 1970U) || (max_day == 0U) || (day < 1U) || (day > max_day)) {
        return 0U;
    }

    uint32_t days = 0U;
    for (uint16_t y = 1970U; y < year; y++) {
        days += rtc_is_leap_year(y) ? 366U : 365U;
    }
    for (uint8_t m = 1U; m < month; m++) {
        days += (uint32_t)rtc_days_in_month(year, m);
    }
    days += (uint32_t)day - 1U;

    /* 1970-01-01 was Thursday (4); ISO weekday: 1 = Mon .. 7 = Sun */
    return (uint8_t)(((days + 3U) % 7U) + 1U);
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

    s_now.weekday = (s_now.weekday >= 7U) ? 1U : (uint8_t)(s_now.weekday + 1U);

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
    s_now.weekday = app_rtc_calc_weekday(s_now.year, s_now.month, s_now.day);
}

void app_rtc_init(void)
{
    uint32_t primask = rtc_irq_save();
    if (!s_initialized) {
        s_now.year    = 2026U;
        s_now.month   = 1U;
        s_now.day     = 1U;
        s_now.weekday = app_rtc_calc_weekday(2026U, 1U, 1U);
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
        (dt->weekday > 7U) ||
        (dt->hour > 23U) || (dt->minute > 59U) || (dt->second > 59U)) {
        return false;
    }

    AppRtcDateTime updated = *dt;
    updated.weekday        = app_rtc_calc_weekday(dt->year, dt->month, dt->day);

    uint32_t primask = rtc_irq_save();
    s_now            = updated;
    s_ms_subsec      = 0U;
    s_initialized    = true;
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
    dt.weekday = 0U;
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
        out_dt->year    = APP_RTC_MIN_YEAR;
        out_dt->month   = 0U;
        out_dt->day     = 0U;
        out_dt->weekday = 0U;
        out_dt->hour    = 0U;
        out_dt->minute  = 0U;
        out_dt->second  = 0U;
        return;
    }

    out_dt->year    = (uint16_t)(APP_RTC_MIN_YEAR + ((packed >> 26U) & 0x3FU));
    out_dt->month   = (uint8_t)((packed >> 22U) & 0x0FU);
    out_dt->day     = (uint8_t)((packed >> 17U) & 0x1FU);
    out_dt->weekday = app_rtc_calc_weekday(out_dt->year, out_dt->month, out_dt->day);
    out_dt->hour    = (uint8_t)((packed >> 12U) & 0x1FU);
    out_dt->minute  = (uint8_t)((packed >> 6U) & 0x3FU);
    out_dt->second  = (uint8_t)(packed & 0x3FU);
}

uint32_t app_rtc_get_packed_now(void)
{
    AppRtcDateTime now;
    if (!app_rtc_get_datetime(&now)) {
        return 0U;
    }
    return app_rtc_pack_timestamp(&now);
}

static bool rtc_parse_u32_field(const char **pp, uint8_t min_digits, uint8_t max_digits,
                                uint32_t *out_val)
{
    const char *p = *pp;
    uint32_t val  = 0U;
    uint8_t count = 0U;

    while ((*p >= '0') && (*p <= '9') && (count < max_digits)) {
        val = (val * 10U) + (uint32_t)(*p - '0');
        p++;
        count++;
    }
    if (count < min_digits) {
        return false;
    }
    *pp      = p;
    *out_val = val;
    return true;
}

static bool rtc_parse_set_time_args(const char *arg, AppRtcDateTime *out_dt)
{
    uint32_t y = 0U, m = 0U, d = 0U, hh = 0U, mm = 0U, ss = 0U;
    const char *p = arg;

    if (!rtc_parse_u32_field(&p, 4U, 4U, &y) || (*p != '-')) {
        return false;
    }
    p++;
    if (!rtc_parse_u32_field(&p, 1U, 2U, &m) || (*p != '-')) {
        return false;
    }
    p++;
    if (!rtc_parse_u32_field(&p, 1U, 2U, &d) || ((*p != ' ') && (*p != 'T'))) {
        return false;
    }
    p++;
    if (!rtc_parse_u32_field(&p, 1U, 2U, &hh) || (*p != ':')) {
        return false;
    }
    p++;
    if (!rtc_parse_u32_field(&p, 1U, 2U, &mm) || (*p != ':')) {
        return false;
    }
    p++;
    if (!rtc_parse_u32_field(&p, 1U, 2U, &ss)) {
        return false;
    }
    while ((*p == ' ') || (*p == '\t')) {
        p++;
    }
    if (*p != '\0') {
        return false;
    }
    if ((y > 65535U) || (m > 255U) || (d > 255U) || (hh > 255U) || (mm > 255U) || (ss > 255U)) {
        return false;
    }

    out_dt->year    = (uint16_t)y;
    out_dt->month   = (uint8_t)m;
    out_dt->day     = (uint8_t)d;
    out_dt->weekday = 0U;
    out_dt->hour    = (uint8_t)hh;
    out_dt->minute  = (uint8_t)mm;
    out_dt->second  = (uint8_t)ss;
    return true;
}

bool app_rtc_process_command(const char *cmd, char *resp_buf, size_t resp_size)
{
    if ((cmd == NULL) || (resp_buf == NULL) || (resp_size == 0U)) {
        return false;
    }

    while ((*cmd == ' ') || (*cmd == '\t')) {
        cmd++;
    }

    if (strncmp(cmd, "GET_TIME", 8U) == 0) {
        const char *tail = cmd + 8U;
        while ((*tail == ' ') || (*tail == '\t')) {
            tail++;
        }
        if (*tail != '\0') {
            (void)snprintf(resp_buf, resp_size, "ERROR UNKNOWN_COMMAND\r\n");
            return true;
        }
        AppRtcDateTime dt;
        if (!app_rtc_get_datetime(&dt)) {
            return false;
        }
        (void)snprintf(resp_buf, resp_size,
                       "TIME=%04u-%02u-%02u (WD:%u) %02u:%02u:%02u\r\n",
                       (unsigned int)dt.year, (unsigned int)dt.month, (unsigned int)dt.day,
                       (unsigned int)dt.weekday, (unsigned int)dt.hour, (unsigned int)dt.minute,
                       (unsigned int)dt.second);
        return true;
    }

    if (strncmp(cmd, "SET_TIME=", 9U) == 0) {
        AppRtcDateTime dt;
        if (!rtc_parse_set_time_args(cmd + 9U, &dt)) {
            (void)snprintf(resp_buf, resp_size, "ERROR INVALID_FORMAT\r\n");
            return true;
        }
        if (!app_rtc_set_datetime(&dt)) {
            (void)snprintf(resp_buf, resp_size, "ERROR INVALID_DATE_RANGE\r\n");
            return true;
        }
        (void)app_rtc_get_datetime(&dt);
        (void)snprintf(resp_buf, resp_size,
                       "OK TIME=%04u-%02u-%02u (WD:%u) %02u:%02u:%02u\r\n",
                       (unsigned int)dt.year, (unsigned int)dt.month, (unsigned int)dt.day,
                       (unsigned int)dt.weekday, (unsigned int)dt.hour, (unsigned int)dt.minute,
                       (unsigned int)dt.second);
        return true;
    }

    (void)snprintf(resp_buf, resp_size, "ERROR UNKNOWN_COMMAND\r\n");
    return true;
}

#if !defined(APP_RTC_HOST_TEST)
void app_rtc_usart3_init(void)
{
    s_uart3_rx_head      = 0U;
    s_uart3_rx_tail      = 0U;
    s_uart3_cmd_len      = 0U;
    s_uart3_cmd_overflow = false;
    (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
}

void app_rtc_usart3_poll(void)
{
    while (s_uart3_rx_tail != s_uart3_rx_head) {
        __DMB();
        uint8_t ch      = s_uart3_rx_ring[s_uart3_rx_tail & (APP_RTC_UART_RING_SIZE - 1U)];
        s_uart3_rx_tail = s_uart3_rx_tail + 1U;

        if ((ch == (uint8_t)'\r') || (ch == (uint8_t)'\n')) {
            if (s_uart3_cmd_overflow) {
                s_uart3_cmd_overflow = false;
                s_uart3_cmd_len      = 0U;
                static const char err_msg[] = "ERROR INVALID_FORMAT\r\n";
                (void)HAL_UART_Transmit(&huart3, (uint8_t *)err_msg,
                                        (uint16_t)(sizeof(err_msg) - 1U), 100U);
            } else if (s_uart3_cmd_len > 0U) {
                s_uart3_cmd_buf[s_uart3_cmd_len] = '\0';
                s_uart3_cmd_len                  = 0U;

                char resp[APP_RTC_RESP_BUF_SIZE];
                if (app_rtc_process_command(s_uart3_cmd_buf, resp, sizeof(resp))) {
                    (void)HAL_UART_Transmit(&huart3, (uint8_t *)resp,
                                            (uint16_t)strlen(resp), 100U);
                }
            }
        } else if (!s_uart3_cmd_overflow) {
            if (s_uart3_cmd_len < (APP_RTC_CMD_BUF_SIZE - 1U)) {
                s_uart3_cmd_buf[s_uart3_cmd_len++] = (char)ch;
            } else {
                s_uart3_cmd_overflow = true;
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        uint32_t head = s_uart3_rx_head;
        uint32_t tail = s_uart3_rx_tail;
        if ((head - tail) < APP_RTC_UART_RING_SIZE) {
            s_uart3_rx_ring[head & (APP_RTC_UART_RING_SIZE - 1U)] = s_uart3_rx_byte;
            __DMB();
            s_uart3_rx_head = head + 1U;
        }
        (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1U);
    }
}
#endif
