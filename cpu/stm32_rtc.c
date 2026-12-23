/* m33mu -- an ARMv8-M Emulator
 *
 * Copyright (C) 2025  Daniele Lacamera <root@danielinux.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32_rtc.h"

#define RTC_TR        0x00u
#define RTC_DR        0x04u
#define RTC_SSR       0x08u
#define RTC_ICSR      0x0Cu
#define RTC_PRER      0x10u
#define RTC_WUTR      0x14u
#define RTC_CR        0x18u
#define RTC_PRIVCFGR  0x1Cu
#define RTC_SECCFGR   0x20u
#define RTC_WPR       0x24u
#define RTC_CALR      0x28u
#define RTC_SHIFTR    0x2Cu
#define RTC_TSTR      0x30u
#define RTC_TSDR      0x34u
#define RTC_TSSSR     0x38u
#define RTC_ALRMAR    0x40u
#define RTC_ALRMASSR  0x44u
#define RTC_ALRMBR    0x48u
#define RTC_ALRMBSSR  0x4Cu
#define RTC_SR        0x50u
#define RTC_MISR      0x54u
#define RTC_SMISR     0x58u
#define RTC_SCR       0x5Cu
#define RTC_OR        0x60u
#define RTC_ALRABINR  0x70u
#define RTC_ALRBBINR  0x74u

#define TR_MASK       0x007F7F7Fu
#define TR_PM         (1u << 22)
#define DR_MASK       0x00FFFF3Fu
#define DR_RESET      0x2101u
#define DR_YEAR       0x00FF0000u
#define PRER_MASK     0x007F7FFFu
#define PRER_RESET    0x007F00FFu
#define WUTR_RESET    0xFFFFu
#define CFGR_MASK     0xE00Fu
#define CALR_MASK     0xF1FFu
#define SHIFTR_MASK   0x80007FFFu
#define ALRMSSR_MASK  0xBF000000u
#define SS_MASK       0x7FFFu
#define SR_MASK       0x7Fu
#define OR_MASK       0x1u

#define ICSR_RES      0x3u
#define ICSR_WUTWF    (1u << 2)
#define ICSR_SHPF     (1u << 3)
#define ICSR_INITS    (1u << 4)
#define ICSR_RSF      (1u << 5)
#define ICSR_INITF    (1u << 6)
#define ICSR_INIT     (1u << 7)
#define ICSR_BIN      (3u << 8)
#define ICSR_BCDU     (7u << 10)
#define ICSR_RECALPF  (1u << 16)
#define ICSR_STORED   (ICSR_RSF | ICSR_INITF | ICSR_INIT | ICSR_BIN | ICSR_BCDU)

#define CR_WUCKSEL    0x7u
#define CR_WUCK_SPRE  (1u << 2)
#define CR_WUCK_17BIT (1u << 1)
#define CR_REFCKON    (1u << 4)
#define CR_BYPSHAD    (1u << 5)
#define CR_FMT        (1u << 6)
#define CR_SSRUIE     (1u << 7)
#define CR_ALRAE      (1u << 8)
#define CR_WUTE       (1u << 10)
#define CR_ALRAIE     (1u << 12)
#define CR_ALRBIE     (1u << 13)
#define CR_WUTIE      (1u << 14)
#define CR_TSIE       (1u << 15)
#define CR_ADD1H      (1u << 16)
#define CR_SUB1H      (1u << 17)
#define CR_ALRAFCLR   (1u << 27)
#define CR_STORED     0xFFFCFFFFu
#define CR_FREE       0xFFFCFFA8u
#define CR_F_ALRA     0x08001180u
#define CR_F_ALRB     0x10002200u
#define CR_F_WUT      0x00004407u
#define CR_F_TS       0x03008808u

#define SEC_ALRA      (1u << 0)
#define SEC_ALRB      (1u << 1)
#define SEC_WUT       (1u << 2)
#define SEC_TS        (1u << 3)
#define SEC_CAL       (1u << 13)
#define SEC_INIT      (1u << 14)
#define SEC_ALL       (1u << 15)

#define SR_ALRAF      (1u << 0)
#define SR_ALRBF      (1u << 1)
#define SR_WUTF       (1u << 2)
#define SR_TS_FLAGS   (7u << 3)
#define SR_SSRUF      (1u << 6)

#define ALR_MSK1      (1u << 7)
#define ALR_MSK2      (1u << 15)
#define ALR_PM        (1u << 22)
#define ALR_MSK3      (1u << 23)
#define ALR_WDSEL     (1u << 30)
#define ALR_MSK4      (1u << 31)

#define CALR_CALM     0x1FFu
#define CALR_CALW16   (1u << 13)
#define CALR_CALW8    (1u << 14)
#define CALR_CALP     (1u << 15)
#define SHIFTR_ADD1S  (1u << 31)

#define LOCK_TR       (1u << 0)
#define LOCK_DR       (1u << 1)

#define WAIT_INIT     2u
#define WAIT_RESTART  4u
#define WAIT_RSF      1u
#define WAIT_SHIFT    2u
#define WAIT_WUTWF_MAX 129u
#define WAIT_RECAL_MAX 384u

#define CAL_ONE       (1u << 20)
#define DAY_SECONDS   86400u
#define LAST_DAY      36524u
#define RTC_HZ_MAX    8000000u
#define MAX_ADVANCE   ((mm_u64)1 << 43)
#define NO_EVENT      STM32_RTC_NO_EVENT
#define RTC_FIELDS    39u

#define WARN_CLOCK    (1u << 0)
#define WARN_WIDTH    (1u << 1)
#define WARN_BIN      (1u << 2)

struct rtc_now {
    mm_u32 day;                 /* from 1 January 2000 */
    mm_u32 tod;                 /* second of the day */
    mm_u32 wd;
};

struct rtc_alarm {
    mm_bool any_sec;
    mm_bool any_min;
    mm_bool any_hour;
    mm_bool any_day;
    mm_bool weekday;
    mm_u32 sec;
    mm_u32 min;
    mm_u32 hour;
    mm_u32 day;
};

static mm_u32 read_slice(mm_u32 reg, mm_u32 offset_in_reg, mm_u32 size_bytes)
{
    mm_u32 shift = offset_in_reg * 8u;
    mm_u32 mask = (size_bytes == 4u) ? 0xFFFFFFFFu : ((1u << (size_bytes * 8u)) - 1u);
    return (reg >> shift) & mask;
}

static mm_u32 merge(mm_u32 cur, mm_u32 value, mm_u32 mask)
{
    return (cur & ~mask) | (value & mask);
}

static mm_u64 min_u64(mm_u64 a, mm_u64 b)
{
    return a < b ? a : b;
}

static mm_bool rtc_trace_on(void)
{
    static int on = -1;
    if (on < 0) {
        const char *v = getenv("M33MU_RTC_TRACE");
        on = (v != 0 && v[0] != '\0' && v[0] != '0') ? 1 : 0;
    }
    return on != 0 ? MM_TRUE : MM_FALSE;
}

static const char *rtc_name(const struct stm32_rtc_state *s)
{
    return (s->soc != 0 && s->soc->name != 0) ? s->soc->name : "RTC";
}

static void rtc_trace(const struct stm32_rtc_state *s, const char *what, mm_u32 value)
{
    if (rtc_trace_on()) {
        fprintf(stderr, "[%s] %s 0x%08lx (TR 0x%06lx DR 0x%06lx SSR %lu)\n", rtc_name(s), what,
                (unsigned long)value, (unsigned long)s->tr, (unsigned long)s->dr,
                (unsigned long)s->ss);
    }
}

static void rtc_warn(struct stm32_rtc_state *s, mm_u32 bit, const char *msg)
{
    if ((s->warned & bit) != 0u) {
        return;
    }
    s->warned |= bit;
    fprintf(stderr, "[%s] warning: %s\n", rtc_name(s), msg);
}

/* ---- Calendar ---- */

static mm_u32 from_bcd(mm_u32 v)
{
    return (v >> 4) * 10u + (v & 0xFu);
}

static mm_u32 to_bcd(mm_u32 v)
{
    return ((v / 10u) << 4) | (v % 10u);
}

static mm_u32 clamp(mm_u32 v, mm_u32 lo, mm_u32 hi)
{
    if (v < lo) {
        return lo;
    }
    return v > hi ? hi : v;
}

static mm_bool bcd_in_range(mm_u32 v, mm_u32 lo, mm_u32 hi)
{
    mm_u32 d = from_bcd(v);
    return ((v & 0xFu) <= 9u && d >= lo && d <= hi) ? MM_TRUE : MM_FALSE;
}

static mm_u32 days_in_month(mm_u32 year, mm_u32 month)
{
    static const mm_u8 days[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    return (mm_u32)days[month - 1u] + ((month == 2u && year % 4u == 0u) ? 1u : 0u);
}

static mm_u32 day_from_date(mm_u32 year, mm_u32 month, mm_u32 mday)
{
    mm_u32 day = year * 365u + (year + 3u) / 4u + mday - 1u;
    mm_u32 m;
    for (m = 1u; m < month; ++m) {
        day += days_in_month(year, m);
    }
    return day;
}

static void date_from_day(mm_u32 day, mm_u32 *year, mm_u32 *month, mm_u32 *mday)
{
    mm_u32 y = (day / 1461u) * 4u;
    mm_u32 m = 1u;
    day %= 1461u;
    if (day >= 366u) {
        y += 1u + (day - 366u) / 365u;
        day = (day - 366u) % 365u;
    }
    while (day >= days_in_month(y, m)) {
        day -= days_in_month(y, m);
        m++;
    }
    *year = y;
    *month = m;
    *mday = day + 1u;
}

static struct rtc_now rtc_decode(const struct stm32_rtc_state *s)
{
    struct rtc_now now;
    mm_u32 year = clamp(from_bcd((s->dr >> 16) & 0xFFu), 0u, 99u);
    mm_u32 month = clamp(from_bcd((s->dr >> 8) & 0x1Fu), 1u, 12u);
    mm_u32 mday = clamp(from_bcd(s->dr & 0x3Fu), 1u, days_in_month(year, month));
    mm_u32 hour = from_bcd((s->tr >> 16) & 0x3Fu);

    if ((s->cr & CR_FMT) != 0u) {
        hour = clamp(hour, 1u, 12u) % 12u + ((s->tr & TR_PM) != 0u ? 12u : 0u);
    } else {
        hour = clamp(hour, 0u, 23u);
    }
    now.day = day_from_date(year, month, mday);
    now.tod = hour * 3600u + clamp(from_bcd((s->tr >> 8) & 0x7Fu), 0u, 59u) * 60u +
              clamp(from_bcd(s->tr & 0x7Fu), 0u, 59u);
    now.wd = clamp((s->dr >> 13) & 7u, 1u, 7u);
    return now;
}

static void rtc_encode_time(struct stm32_rtc_state *s, mm_u32 tod)
{
    mm_u32 hour = tod / 3600u;
    mm_u32 pm = 0u;

    if ((s->cr & CR_FMT) != 0u) {
        pm = hour >= 12u ? TR_PM : 0u;
        hour = hour % 12u;
        hour = hour == 0u ? 12u : hour;
    }
    s->tr = pm | (to_bcd(hour) << 16) | (to_bcd(tod / 60u % 60u) << 8) | to_bcd(tod % 60u);
}

static void rtc_encode_date(struct stm32_rtc_state *s, mm_u32 day, mm_u32 wd)
{
    mm_u32 year, month, mday;
    date_from_day(day, &year, &month, &mday);
    s->dr = (to_bcd(year) << 16) | (wd << 13) | (to_bcd(month) << 8) | to_bcd(mday);
}

static mm_bool rtc_calendar_frozen(const struct rtc_now *now)
{
    return (now->day == LAST_DAY && now->tod == DAY_SECONDS - 1u) ? MM_TRUE : MM_FALSE;
}

/* Returns the seconds really added: the calendar stops at the end of 2099. */
static mm_u64 rtc_add_seconds(struct stm32_rtc_state *s, mm_u64 seconds)
{
    struct rtc_now now = rtc_decode(s);
    mm_u64 limit = (mm_u64)(LAST_DAY - now.day) * DAY_SECONDS + (DAY_SECONDS - 1u - now.tod);
    mm_u64 total;
    mm_u32 days;

    seconds = min_u64(seconds, limit);
    if (seconds == 0u) {
        return 0u;
    }
    total = now.tod + seconds;
    days = (mm_u32)(total / DAY_SECONDS);
    rtc_encode_time(s, (mm_u32)(total % DAY_SECONDS));
    if (days != 0u) {
        rtc_encode_date(s, now.day + days, (now.wd - 1u + days) % 7u + 1u);
    }
    return seconds;
}

static void rtc_apply_hour_adj(struct stm32_rtc_state *s)
{
    if ((s->hour_adj & CR_ADD1H) != 0u) {
        (void)rtc_add_seconds(s, 3600u);
    } else if ((s->hour_adj & CR_SUB1H) != 0u) {
        mm_u32 tod = rtc_decode(s).tod;
        if (tod >= 3600u) {
            rtc_encode_time(s, tod - 3600u);
        }
    }
    s->hour_adj = 0u;
}

/* ---- Prescalers ---- */

static mm_u32 rtc_prediv_a(const struct stm32_rtc_state *s)
{
    return (s->prer >> 16) & 0x7Fu;
}

static mm_u32 rtc_prediv_s(const struct stm32_rtc_state *s)
{
    return s->prer & SS_MASK;
}

/* RTCCLK pulses per 2^20 calibrated pulses. */
static mm_u32 rtc_cal_div(mm_u32 calr, mm_u32 prer)
{
    mm_u32 calm = calr & CALR_CALM;
    if ((calr & CALR_CALW8) != 0u) {
        calm &= ~3u;
    } else if ((calr & CALR_CALW16) != 0u) {
        calm &= ~1u;
    }
    if ((calr & CALR_CALP) != 0u && ((prer >> 16) & 0x7Fu) >= 3u) {
        return CAL_ONE + calm - 512u;
    }
    return CAL_ONE + calm;
}

static mm_bool rtc_counting(const struct stm32_rtc_state *s)
{
    return ((s->icsr & ICSR_INITF) == 0u && s->wait_restart == 0u) ? MM_TRUE : MM_FALSE;
}

/* ---- Alarms ---- */

/* MM_FALSE if the alarm can never match. */
static mm_bool rtc_alarm_decode(const struct stm32_rtc_state *s, mm_u32 x, struct rtc_alarm *a)
{
    mm_u32 r = s->alrmr[x];
    mm_u32 hour = (r >> 16) & 0x3Fu;

    a->any_sec = (r & ALR_MSK1) != 0u;
    a->any_min = (r & ALR_MSK2) != 0u;
    a->any_hour = (r & ALR_MSK3) != 0u;
    a->any_day = (r & ALR_MSK4) != 0u;
    a->weekday = (r & ALR_WDSEL) != 0u;
    a->sec = from_bcd(r & 0x7Fu);
    a->min = from_bcd((r >> 8) & 0x7Fu);
    a->hour = from_bcd(hour);
    a->day = a->weekday ? (r >> 24) & 0xFu : from_bcd((r >> 24) & 0x3Fu);

    if (!a->any_sec && !bcd_in_range(r & 0x7Fu, 0u, 59u)) {
        return MM_FALSE;
    }
    if (!a->any_min && !bcd_in_range((r >> 8) & 0x7Fu, 0u, 59u)) {
        return MM_FALSE;
    }
    if (!a->any_hour) {
        if ((s->cr & CR_FMT) != 0u) {
            if (!bcd_in_range(hour, 1u, 12u)) {
                return MM_FALSE;
            }
            a->hour = a->hour % 12u + ((r & ALR_PM) != 0u ? 12u : 0u);
        } else if (!bcd_in_range(hour, 0u, 23u) || (r & ALR_PM) != 0u) {
            return MM_FALSE;
        }
    }
    if (!a->any_day) {
        if (a->weekday) {
            return (a->day >= 1u && a->day <= 7u) ? MM_TRUE : MM_FALSE;
        }
        return bcd_in_range((r >> 24) & 0x3Fu, 1u, 31u);
    }
    return MM_TRUE;
}

static mm_bool rtc_alarm_day_fits(const struct rtc_alarm *a, const struct rtc_now *now,
                                  mm_u32 days_ahead)
{
    mm_u32 year, month, mday;

    if (a->any_day) {
        return MM_TRUE;
    }
    if (a->weekday) {
        return (now->wd - 1u + days_ahead) % 7u + 1u == a->day ? MM_TRUE : MM_FALSE;
    }
    date_from_day(now->day + days_ahead, &year, &month, &mday);
    return mday == a->day ? MM_TRUE : MM_FALSE;
}

static mm_bool rtc_alarm_fits(const struct rtc_alarm *a, const struct rtc_now *now)
{
    return ((a->any_sec || now->tod % 60u == a->sec) &&
            (a->any_min || now->tod / 60u % 60u == a->min) &&
            (a->any_hour || now->tod / 3600u == a->hour) &&
            rtc_alarm_day_fits(a, now, 0u)) ? MM_TRUE : MM_FALSE;
}

/* First matching second of the day from start on, DAY_SECONDS if there is none. */
static mm_u32 rtc_alarm_next_tod(const struct rtc_alarm *a, mm_u32 start)
{
    mm_u32 h = start / 3600u;
    mm_u32 m = start / 60u % 60u;
    mm_u32 sec = start % 60u;

    for (; h < 24u; ++h, m = 0u, sec = 0u) {
        if (!a->any_hour && h != a->hour) {
            continue;
        }
        for (; m < 60u; ++m, sec = 0u) {
            if (!a->any_min && m != a->min) {
                continue;
            }
            if (a->any_sec) {
                return h * 3600u + m * 60u + sec;
            }
            if (sec <= a->sec) {
                return h * 3600u + m * 60u + a->sec;
            }
        }
    }
    return DAY_SECONDS;
}

/* Seconds from now to the next matching one, at least 1. */
static mm_u64 rtc_alarm_next_second(const struct rtc_alarm *a, const struct rtc_now *now)
{
    mm_u32 ahead = 0u;
    mm_u32 tod = rtc_alarm_next_tod(a, now->tod + 1u);
    mm_u32 i;

    if (tod == DAY_SECONDS) {
        ahead = 1u;
        tod = rtc_alarm_next_tod(a, 0u);
    }
    for (i = 0u; i <= 62u && now->day + ahead <= LAST_DAY; ++i, ++ahead) {
        if (rtc_alarm_day_fits(a, now, ahead)) {
            return (mm_u64)ahead * DAY_SECONDS + tod - now->tod;
        }
        tod = rtc_alarm_next_tod(a, 0u);
    }
    return NO_EVENT;
}

static mm_u32 rtc_alarm_ss_mask(const struct stm32_rtc_state *s, mm_u32 x)
{
    mm_u32 bits = (s->alrmssr[x] >> 24) & 0x3Fu;
    return bits >= 15u ? SS_MASK : (1u << bits) - 1u;
}

/* ck_apre pulses to the next match, NO_EVENT if there is none. */
static mm_u64 rtc_alarm_ticks(const struct stm32_rtc_state *s, mm_u32 x)
{
    mm_u32 mask = rtc_alarm_ss_mask(s, x);
    mm_u32 want = s->alrbinr[x] & mask;
    mm_u32 top = rtc_prediv_s(s);
    struct rtc_alarm a;
    struct rtc_now now = rtc_decode(s);
    mm_u64 sec;

    if (!rtc_alarm_decode(s, x, &a)) {
        return NO_EVENT;
    }
    if (mask != 0u && s->ss > want && rtc_alarm_fits(&a, &now)) {
        return 1u + ((s->ss - 1u - want) & mask);
    }
    if (want > top) {
        return NO_EVENT;
    }
    sec = rtc_alarm_next_second(&a, &now);
    if (sec == NO_EVENT && mask != 0u && rtc_calendar_frozen(&now) && rtc_alarm_fits(&a, &now)) {
        sec = 1u;
    }
    if (sec == NO_EVENT) {
        return NO_EVENT;
    }
    return (mm_u64)s->ss + 1u + (sec - 1u) * ((mm_u64)top + 1u) + ((top - want) & mask);
}

/* second: a calendar second began at the last ck_apre pulse. */
static mm_bool rtc_alarm_hit(const struct stm32_rtc_state *s, mm_u32 x, mm_bool second)
{
    mm_u32 mask = rtc_alarm_ss_mask(s, x);
    struct rtc_alarm a;
    struct rtc_now now;

    if (mask != 0u ? ((s->ss ^ s->alrbinr[x]) & mask) != 0u : !second) {
        return MM_FALSE;
    }
    if (!rtc_alarm_decode(s, x, &a)) {
        return MM_FALSE;
    }
    now = rtc_decode(s);
    return rtc_alarm_fits(&a, &now);
}

/* ---- Wake-up timer ---- */

static mm_u32 rtc_wut_reload(const struct stm32_rtc_state *s)
{
    mm_u32 r = s->wutr & 0xFFFFu;
    if ((s->cr & (CR_WUCK_SPRE | CR_WUCK_17BIT)) == (CR_WUCK_SPRE | CR_WUCK_17BIT)) {
        r += 0x10000u;
    }
    return r;
}

static mm_u32 rtc_wut_period(const struct stm32_rtc_state *s)
{
    return 16u >> (s->cr & 3u);
}

static mm_bool rtc_wut_auto_clear(const struct stm32_rtc_state *s)
{
    mm_u32 at = s->wutr >> 16;
    return (at != 0u && at <= rtc_wut_reload(s)) ? MM_TRUE : MM_FALSE;
}

static mm_u32 rtc_wut_clock(struct stm32_rtc_state *s, mm_u64 clocks)
{
    mm_u32 at = s->wutr >> 16;
    mm_bool auto_clear = rtc_wut_auto_clear(s);
    mm_u32 period = rtc_wut_reload(s) + 1u;

    if (clocks < s->wut_count) {
        mm_u32 before = s->wut_count;
        s->wut_count -= (mm_u32)clocks;
        if (auto_clear && before > at && s->wut_count <= at) {
            s->sr &= ~SR_WUTF;
        }
        return 0u;
    }
    s->wut_count = period - (mm_u32)((clocks - s->wut_count) % period);
    if (auto_clear && s->wut_count <= at) {
        s->sr &= ~SR_WUTF;
    } else {
        s->sr |= SR_WUTF;
    }
    return SR_WUTF;
}

/* ---- Time ---- */

/* m ck_apre pulses, at least 1. Returns the flags that were set on the way. */
static mm_u32 rtc_count(struct stm32_rtc_state *s, mm_u64 m)
{
    mm_u64 first[2] = { NO_EVENT, NO_EVENT };
    mm_u32 period = rtc_prediv_s(s) + 1u;
    mm_bool second = MM_FALSE;
    mm_u32 raised = 0u;
    mm_u32 x;

    for (x = 0u; x < 2u; ++x) {
        mm_bool wanted = (s->sr & (SR_ALRAF << x)) == 0u || (s->cr & (CR_ALRAFCLR << x)) != 0u;
        if (m > 1u && wanted && (s->cr & (CR_ALRAE << x)) != 0u) {
            first[x] = rtc_alarm_ticks(s, x);
        }
    }
    if (m <= s->ss) {
        s->ss -= (mm_u32)m;
    } else {
        mm_u64 rest = m - s->ss - 1u;
        mm_u64 seconds = 1u + rest / period;
        s->ss = period - 1u - (mm_u32)(rest % period);
        second = rtc_add_seconds(s, seconds) == seconds && rest % period == 0u;
        if (s->hour_adj != 0u) {
            rtc_apply_hour_adj(s);
        }
        if ((s->cr & (CR_WUTE | CR_WUCK_SPRE)) == (CR_WUTE | CR_WUCK_SPRE)) {
            raised |= rtc_wut_clock(s, seconds);
        }
    }
    for (x = 0u; x < 2u; ++x) {
        mm_u32 flag = SR_ALRAF << x;
        mm_bool hit = (s->cr & (CR_ALRAE << x)) != 0u && rtc_alarm_hit(s, x, second);
        if (hit || first[x] <= m) {
            raised |= flag;
            s->sr |= flag;
        }
        if (!hit && (s->cr & (CR_ALRAFCLR << x)) != 0u) {
            s->sr &= ~flag;
        }
    }
    return raised;
}

/* n RTCCLK pulses without a synchronisation delay ending before the last one. */
static mm_u32 rtc_run(struct stm32_rtc_state *s, mm_u64 n)
{
    mm_u32 raised = 0u;
    mm_u32 cal_div = rtc_cal_div(s->calr, s->prer);
    mm_u32 apre_div = rtc_prediv_a(s) + 1u;
    mm_u64 m;

    if ((s->cr & (CR_WUTE | CR_WUCK_SPRE)) == CR_WUTE) {
        if (n < s->wut_div) {
            s->wut_div -= (mm_u32)n;
        } else {
            mm_u32 period = rtc_wut_period(s);
            mm_u64 rest = n - s->wut_div;
            s->wut_div = period - (mm_u32)(rest % period);
            raised |= rtc_wut_clock(s, 1u + rest / period);
        }
    }
    if (!rtc_counting(s)) {
        return raised;
    }
    m = n * CAL_ONE + s->cal_acc;
    s->cal_acc = (mm_u32)(m % cal_div);
    m = m / cal_div + s->apre;
    s->apre = (mm_u32)(m % apre_div);
    m /= apre_div;
    while (m != 0u) {
        mm_u64 step = m;
        if (s->hour_adj != 0u && m > s->ss) {
            step = s->ss != 0u ? s->ss : 1u;
        }
        raised |= rtc_count(s, step);
        m -= step;
    }
    return raised;
}

static mm_bool rtc_rsf_blocked(const struct stm32_rtc_state *s)
{
    return ((s->icsr & ICSR_INITF) != 0u || (s->cr & CR_BYPSHAD) != 0u ||
            s->wait_restart != 0u || s->wait_shift != 0u) ? MM_TRUE : MM_FALSE;
}

static void rtc_clear_rsf(struct stm32_rtc_state *s)
{
    s->icsr &= ~ICSR_RSF;
    s->shadow_lock = 0u;
    s->wait_rsf = rtc_rsf_blocked(s) ? 0u : WAIT_RSF;
}

static void rtc_set_rsf(struct stm32_rtc_state *s)
{
    if (!rtc_rsf_blocked(s)) {
        s->icsr |= ICSR_RSF;
        s->wait_rsf = 0u;
        s->shadow_reset = 0u;
    }
}

static mm_u32 rtc_apply_shift(struct stm32_rtc_state *s)
{
    mm_u32 shift = s->shiftr;
    mm_u32 raised = 0u;
    mm_u32 x;

    s->shiftr = 0u;
    if ((s->icsr & ICSR_INITF) != 0u) {
        return 0u;
    }
    s->ss = (s->ss + (shift & SS_MASK)) & 0xFFFFu;
    if ((shift & SHIFTR_ADD1S) == 0u || rtc_add_seconds(s, 1u) == 0u) {
        return 0u;
    }
    for (x = 0u; x < 2u; ++x) {
        if ((s->cr & (CR_ALRAE << x)) != 0u && rtc_alarm_ss_mask(s, x) == 0u &&
            rtc_alarm_hit(s, x, MM_TRUE)) {
            raised |= SR_ALRAF << x;
        }
    }
    s->sr |= raised;
    return raised;
}

static mm_bool rtc_wait_ends(mm_u32 *wait, mm_u64 n)
{
    if (*wait == 0u) {
        return MM_FALSE;
    }
    *wait -= (mm_u32)n;
    return *wait == 0u ? MM_TRUE : MM_FALSE;
}

static mm_u64 rtc_cut(mm_u64 n, mm_u32 wait)
{
    return (wait != 0u && wait < n) ? wait : n;
}

static mm_u32 rtc_advance(struct stm32_rtc_state *s, mm_u64 n)
{
    mm_u32 raised = 0u;

    while (n != 0u) {
        mm_u64 step = min_u64(n, MAX_ADVANCE);
        mm_bool init_ends, restart_ends, rsf_ends, shift_ends;

        step = rtc_cut(step, s->wait_init);
        step = rtc_cut(step, s->wait_restart);
        step = rtc_cut(step, s->wait_rsf);
        step = rtc_cut(step, s->wait_wutwf);
        step = rtc_cut(step, s->wait_shift);
        step = rtc_cut(step, s->wait_recal);
        raised |= rtc_run(s, step);
        n -= step;

        (void)rtc_wait_ends(&s->wait_wutwf, step);
        (void)rtc_wait_ends(&s->wait_recal, step);
        init_ends = rtc_wait_ends(&s->wait_init, step);
        restart_ends = rtc_wait_ends(&s->wait_restart, step);
        rsf_ends = rtc_wait_ends(&s->wait_rsf, step);
        shift_ends = rtc_wait_ends(&s->wait_shift, step);
        if (shift_ends) {
            raised |= rtc_apply_shift(s);
            rtc_clear_rsf(s);
        }
        if (rsf_ends || restart_ends) {
            rtc_set_rsf(s);
        }
        if (init_ends) {
            s->icsr |= ICSR_INITF;
            s->wait_restart = 0u;
            rtc_clear_rsf(s);
        }
    }
    return raised;
}

static mm_u32 rtc_flush(struct stm32_rtc_state *s)
{
    mm_u64 frac;
    mm_u64 n;

    if (s->cpu_hz == 0u || s->rtc_hz == 0u) {
        s->pending = 0u;
        return 0u;
    }
    frac = (s->pending % s->cpu_hz) * s->rtc_hz + s->acc;
    n = (s->pending / s->cpu_hz) * s->rtc_hz + frac / s->cpu_hz;
    s->acc = frac % s->cpu_hz;
    s->pending = 0u;
    return rtc_advance(s, n);
}

/* ---- Interrupts and next event ---- */

static mm_u32 rtc_secure_flags(mm_u32 seccfgr)
{
    if ((seccfgr & SEC_ALL) != 0u) {
        return SR_MASK;
    }
    return ((seccfgr & SEC_ALRA) != 0u ? SR_ALRAF | SR_SSRUF : 0u) |
           ((seccfgr & SEC_ALRB) != 0u ? SR_ALRBF : 0u) |
           ((seccfgr & SEC_WUT) != 0u ? SR_WUTF : 0u) |
           ((seccfgr & SEC_TS) != 0u ? SR_TS_FLAGS : 0u);
}

static mm_u32 rtc_enabled_flags(mm_u32 cr)
{
    return ((cr & CR_ALRAIE) != 0u ? SR_ALRAF : 0u) | ((cr & CR_ALRBIE) != 0u ? SR_ALRBF : 0u) |
           ((cr & CR_WUTIE) != 0u ? SR_WUTF : 0u) | ((cr & CR_TSIE) != 0u ? SR_TS_FLAGS : 0u) |
           ((cr & CR_SSRUIE) != 0u ? SR_SSRUF : 0u);
}

static mm_u32 rtc_misr(const struct stm32_rtc_state *s, mm_bool secure)
{
    mm_u32 sec = rtc_secure_flags(s->seccfgr);
    return s->sr & rtc_enabled_flags(s->cr) & (secure ? sec : ~sec);
}

/* irq_held stays set while the level is 1, so a handler that leaves the flag set
 * is entered again. A new event while the line was low pends it even when active. */
static void rtc_irq_eval(struct stm32_rtc_state *s, mm_u32 raised)
{
    mm_u32 i;

    if (s->nvic == 0 || s->soc == 0) {
        return;
    }
    raised &= rtc_enabled_flags(s->cr);
    for (i = 0u; i < 2u; ++i) {
        mm_u32 sec = rtc_secure_flags(s->seccfgr);
        int irq = i != 0u ? s->soc->irq_s : s->soc->irq_ns;
        mm_u32 level = rtc_misr(s, i != 0u);
        mm_u32 fresh = raised & (i != 0u ? sec : ~sec);
        mm_bool edge = !s->irq_held[i] && fresh != 0u;

        s->irq_held[i] = level != 0u;
        if ((level | fresh) == 0u || irq < 0 || irq >= MM_MAX_IRQ) {
            continue;
        }
        if ((edge || !mm_nvic_is_active(s->nvic, (mm_u32)irq)) &&
            !mm_nvic_is_pending(s->nvic, (mm_u32)irq)) {
            mm_nvic_set_pending(s->nvic, (mm_u32)irq, MM_TRUE);
        }
    }
}

/* RTCCLK pulses until ticks ck_apre pulses are counted, both cut to the limit. */
static mm_u64 rtc_pulses_for_ticks(const struct stm32_rtc_state *s, mm_u64 ticks, mm_u64 limit)
{
    mm_u64 pulses = min_u64(ticks * (rtc_prediv_a(s) + 1u) - s->apre, limit);
    return (pulses * rtc_cal_div(s->calr, s->prer) - s->cal_acc + CAL_ONE - 1u) / CAL_ONE;
}

/* RTCCLK pulses to the next flag of an enabled interrupt. May be too short, never too long. */
static mm_u64 rtc_next_event(const struct stm32_rtc_state *s)
{
    mm_u64 limit = (mm_u64)s->rtc_hz * 3600u;
    mm_u64 best = NO_EVENT;
    mm_u64 ticks = NO_EVENT;
    mm_u32 x;

    if ((s->cr & (CR_WUTE | CR_WUTIE)) == (CR_WUTE | CR_WUTIE) &&
        ((s->sr & SR_WUTF) == 0u || rtc_wut_auto_clear(s))) {
        mm_u64 more = s->wut_count - 1u;
        if ((s->cr & CR_WUCK_SPRE) == 0u) {
            best = min_u64(s->wut_div + more * rtc_wut_period(s), limit);
        } else {
            ticks = s->ss + 1u + more * (rtc_prediv_s(s) + 1u);
        }
    }
    if ((s->icsr & ICSR_INITF) != 0u) {
        return best;
    }
    for (x = 0u; x < 2u; ++x) {
        mm_u32 need = (CR_ALRAE | CR_ALRAIE) << x;
        if ((s->cr & need) == need &&
            ((s->sr & (SR_ALRAF << x)) == 0u || (s->cr & (CR_ALRAFCLR << x)) != 0u)) {
            ticks = min_u64(ticks, rtc_alarm_ticks(s, x));
        }
    }
    if (ticks == NO_EVENT) {
        return best;
    }
    if (s->hour_adj != 0u) {
        ticks = min_u64(ticks, (mm_u64)s->ss + 1u);
    }
    ticks = rtc_pulses_for_ticks(s, ticks, limit) + s->wait_restart;
    return min_u64(best, rtc_cut(ticks, s->wait_shift));
}

static void rtc_schedule(struct stm32_rtc_state *s)
{
    mm_u64 n = NO_EVENT;

    if (s->cpu_hz != 0u && s->rtc_hz != 0u) {
        n = rtc_next_event(s);
    }
    s->due = n == NO_EVENT ? NO_EVENT : (n * s->cpu_hz - s->acc + s->rtc_hz - 1u) / s->rtc_hz;
}

/* Comes after each flush and each change of the state. */
static void rtc_update(struct stm32_rtc_state *s, mm_u32 raised)
{
    rtc_schedule(s);
    if (raised != 0u) {
        rtc_trace(s, "flags set", raised);
    }
    rtc_irq_eval(s, raised);
}

static void rtc_sync(struct stm32_rtc_state *s)
{
    rtc_update(s, rtc_flush(s));
}

void stm32_rtc_tick(struct stm32_rtc_state *s, mm_u64 cycles)
{
    mm_u64 hz;

    if (s == 0 || s->soc == 0) {
        return;
    }
    hz = s->soc->cpu_hz();
    if (hz != 0u && hz != s->cpu_hz) {
        mm_u32 raised = rtc_flush(s);
        if (s->cpu_hz != 0u) {
            s->acc = s->acc * hz / s->cpu_hz;
        }
        s->cpu_hz = hz;
        rtc_update(s, raised);
    }
    s->pending += cycles;
    if (s->pending >= s->due || s->irq_held[0] || s->irq_held[1]) {
        rtc_sync(s);
    }
}

mm_u64 stm32_rtc_cycles_until_event(const struct stm32_rtc_state *s)
{
    if (s == 0 || s->soc == 0 || s->due == NO_EVENT) {
        return NO_EVENT;
    }
    return s->due > s->pending ? s->due - s->pending : 1u;
}

/* ---- Security ---- */

static mm_u32 rtc_ns_feature_bits(mm_u32 sec, mm_u32 alra, mm_u32 alrb, mm_u32 wut, mm_u32 ts)
{
    return ((sec & SEC_ALRA) != 0u ? alra : 0u) | ((sec & SEC_ALRB) != 0u ? alrb : 0u) |
           ((sec & SEC_WUT) != 0u ? wut : 0u) | ((sec & SEC_TS) != 0u ? ts : 0u);
}

/* Bits of a register that a Non-secure access cannot read or write. */
static mm_u32 rtc_ns_denied(mm_u32 sec, mm_u32 off, mm_bool write)
{
    const mm_u32 all = 0xFFFFFFFFu;
    mm_bool init = write && (sec & SEC_INIT) != 0u;
    mm_bool cal = write && (sec & SEC_CAL) != 0u;

    if (off == RTC_SECCFGR) {
        return write ? all : 0u;
    }
    if ((sec & SEC_ALL) != 0u) {
        mm_bool open = off == RTC_PRIVCFGR || off == RTC_MISR || off == RTC_TR || off == RTC_DR ||
                       off == RTC_SSR || off == RTC_PRER || off == RTC_CALR;
        return (write || !open) ? all : 0u;
    }
    switch (off) {
    case RTC_TR:
    case RTC_DR:
    case RTC_PRER:
        return init ? all : 0u;
    case RTC_ICSR:
        return init ? (ICSR_INIT | ICSR_BIN | ICSR_BCDU) : 0u;
    case RTC_CALR:
    case RTC_SHIFTR:
        return cal ? all : 0u;
    case RTC_CR:
        return rtc_ns_feature_bits(sec, CR_F_ALRA, CR_F_ALRB, CR_F_WUT, CR_F_TS) |
               (init ? CR_FMT : 0u) | (cal ? (CR_REFCKON | CR_ADD1H | CR_SUB1H) : 0u);
    case RTC_PRIVCFGR:
        return write ? sec : 0u;
    case RTC_SR:
    case RTC_SMISR:
    case RTC_SCR:
        return rtc_secure_flags(sec);
    case RTC_ALRMAR:
    case RTC_ALRMASSR:
    case RTC_ALRABINR:
        return rtc_ns_feature_bits(sec, all, 0u, 0u, 0u);
    case RTC_ALRMBR:
    case RTC_ALRMBSSR:
    case RTC_ALRBBINR:
        return rtc_ns_feature_bits(sec, 0u, all, 0u, 0u);
    case RTC_WUTR:
        return rtc_ns_feature_bits(sec, 0u, 0u, all, 0u);
    case RTC_TSTR:
    case RTC_TSDR:
    case RTC_TSSSR:
        return rtc_ns_feature_bits(sec, 0u, 0u, 0u, all);
    default:
        return 0u;
    }
}

/* Mixed registers and WPR raise no event (RM0481 p. 2210). */
static void rtc_report_refused(const struct stm32_rtc_state *s, mm_u32 off, mm_u32 denied)
{
    if (denied == 0xFFFFFFFFu && off != RTC_WPR && s->illegal_access != 0) {
        s->illegal_access();
    }
}

/* ---- Registers ---- */

static mm_bool rtc_reads_live(const struct stm32_rtc_state *s)
{
    return ((s->icsr & ICSR_INITF) != 0u || (s->cr & CR_BYPSHAD) != 0u) ? MM_TRUE : MM_FALSE;
}

static void rtc_lock_dr(struct stm32_rtc_state *s)
{
    if ((s->shadow_lock & LOCK_DR) == 0u) {
        s->shadow_dr = s->dr;
        s->shadow_lock |= LOCK_DR;
    }
}

static mm_u32 rtc_read_calendar(struct stm32_rtc_state *s, mm_u32 off)
{
    mm_u32 v;

    if (rtc_reads_live(s)) {
        return off == RTC_TR ? s->tr : (off == RTC_DR ? s->dr : s->ss);
    }
    if (s->shadow_reset != 0u) {
        return off == RTC_DR ? DR_RESET : 0u;
    }
    if (off == RTC_DR) {
        v = (s->shadow_lock & LOCK_DR) != 0u ? s->shadow_dr : s->dr;
        s->shadow_lock = 0u;
        return v;
    }
    rtc_lock_dr(s);
    if (off == RTC_TR) {
        return (s->shadow_lock & LOCK_TR) != 0u ? s->shadow_tr : s->tr;
    }
    if ((s->shadow_lock & LOCK_TR) == 0u) {
        s->shadow_tr = s->tr;
        s->shadow_lock |= LOCK_TR;
    }
    return s->ss;
}

static mm_u32 rtc_read_icsr(const struct stm32_rtc_state *s)
{
    mm_u32 v = ICSR_RES | s->icsr;
    if ((s->cr & CR_WUTE) == 0u && s->wait_wutwf == 0u) {
        v |= ICSR_WUTWF;
    }
    if (s->wait_shift != 0u) {
        v |= ICSR_SHPF;
    }
    if ((s->dr & DR_YEAR) != 0u) {
        v |= ICSR_INITS;
    }
    if (s->wait_recal != 0u) {
        v |= ICSR_RECALPF;
    }
    return v;
}

static mm_u32 rtc_read_reg(struct stm32_rtc_state *s, mm_u32 off)
{
    switch (off) {
    case RTC_TR:
    case RTC_DR:
    case RTC_SSR:
        return rtc_read_calendar(s, off);
    case RTC_ICSR:
        return rtc_read_icsr(s);
    case RTC_PRER:
        return s->prer;
    case RTC_WUTR:
        return s->wutr;
    case RTC_CR:
        return s->cr;
    case RTC_PRIVCFGR:
        return s->privcfgr;
    case RTC_SECCFGR:
        return s->seccfgr;
    case RTC_CALR:
        return s->calr;
    case RTC_ALRMAR:
        return s->alrmr[0];
    case RTC_ALRMBR:
        return s->alrmr[1];
    case RTC_ALRMASSR:
        return s->alrmssr[0] | (s->alrbinr[0] & SS_MASK);
    case RTC_ALRMBSSR:
        return s->alrmssr[1] | (s->alrbinr[1] & SS_MASK);
    case RTC_SR:
        return s->sr;
    case RTC_MISR:
        return rtc_misr(s, MM_FALSE);
    case RTC_SMISR:
        return rtc_misr(s, MM_TRUE);
    case RTC_OR:
        return s->or_reg;
    case RTC_ALRABINR:
        return s->alrbinr[0];
    case RTC_ALRBBINR:
        return s->alrbinr[1];
    default:
        return 0u;
    }
}

static void rtc_write_wpr(struct stm32_rtc_state *s, mm_u32 key, mm_bool ns)
{
    static const mm_u32 group_sec[2] = { SEC_INIT, SEC_CAL };
    mm_u32 i;

    for (i = 0u; i < 2u; ++i) {
        if (ns && (s->seccfgr & (SEC_ALL | group_sec[i])) != 0u) {
            continue;
        }
        if (key == 0xCAu) {
            s->wpr_step[i] = 1u;
            continue;
        }
        s->wpr_open[i] = (s->wpr_step[i] != 0u && key == 0x53u) ? 1u : 0u;
        s->wpr_step[i] = 0u;
    }
}

static void rtc_leave_init(struct stm32_rtc_state *s)
{
    s->icsr &= ~(ICSR_INIT | ICSR_INITF);
    s->ss = rtc_prediv_s(s);
    s->apre = 0u;
    s->cal_acc = 0u;
    s->wait_restart = WAIT_RESTART;
}

static void rtc_write_icsr(struct stm32_rtc_state *s, mm_u32 v, mm_u32 denied)
{
    mm_bool initf = (s->icsr & ICSR_INITF) != 0u;

    if ((v & ICSR_RSF) == 0u) {
        rtc_clear_rsf(s);
    }
    if (s->wpr_open[0] == 0u || (denied & ICSR_INIT) != 0u) {
        return;
    }
    if (initf) {
        s->icsr = merge(s->icsr, v, ICSR_BIN | ICSR_BCDU);
        if ((s->icsr & ICSR_BIN) != 0u) {
            rtc_warn(s, WARN_BIN, "binary and mixed modes not modelled, counting in BCD mode");
        }
    }
    if (((v ^ s->icsr) & ICSR_INIT) == 0u) {
        return;
    }
    if ((v & ICSR_INIT) != 0u) {
        s->icsr |= ICSR_INIT;
        s->wait_init = WAIT_INIT;
    } else if (initf) {
        rtc_leave_init(s);
    } else {
        s->icsr &= ~ICSR_INIT;
        s->wait_init = 0u;
    }
}

/* WUTWF or, as HAL relies on, initialisation mode opens WUTR and WUCKSEL. */
static mm_bool rtc_wut_open(const struct stm32_rtc_state *s)
{
    return ((s->cr & CR_WUTE) == 0u &&
            (s->wait_wutwf == 0u || (s->icsr & ICSR_INITF) != 0u)) ? MM_TRUE : MM_FALSE;
}

static void rtc_write_cr(struct stm32_rtc_state *s, mm_u32 v, mm_u32 denied)
{
    mm_bool initf = (s->icsr & ICSR_INITF) != 0u;
    mm_u32 allowed = CR_FREE;
    mm_u32 changed;

    if (initf && s->wpr_open[0] != 0u) {
        allowed |= CR_FMT;
    }
    if (initf && s->wpr_open[1] != 0u) {
        allowed |= CR_REFCKON;
    }
    if (rtc_wut_open(s)) {
        allowed |= CR_WUCKSEL;
    }
    if (!initf && s->wpr_open[1] != 0u && (denied & CR_ADD1H) == 0u &&
        (v & (CR_ADD1H | CR_SUB1H)) != 0u) {
        s->hour_adj = (v & CR_SUB1H) != 0u ? CR_SUB1H : CR_ADD1H;
    }
    changed = s->cr;
    s->cr = merge(s->cr, v, allowed & ~denied);
    changed ^= s->cr;

    if ((changed & CR_WUTE) != 0u) {
        if ((s->cr & CR_WUTE) != 0u) {
            s->wait_wutwf = 0u;
            s->wut_count = rtc_wut_reload(s) + 1u;
            s->wut_div = rtc_wut_period(s);
        } else if ((s->cr & CR_WUCK_SPRE) != 0u) {
            s->wait_wutwf = rtc_prediv_a(s) + 2u;
        } else {
            s->wait_wutwf = rtc_wut_period(s) + 1u;
        }
    }
    if ((changed & CR_BYPSHAD) != 0u) {
        rtc_clear_rsf(s);
    }
}

static void rtc_write_calr(struct stm32_rtc_state *s, mm_u32 v)
{
    if (s->wpr_open[1] == 0u || s->wait_recal != 0u) {
        return;
    }
    s->calr = v & CALR_MASK;
    s->cal_acc %= rtc_cal_div(s->calr, s->prer);
    s->wait_recal = 3u * (rtc_prediv_a(s) + 1u);
}

static void rtc_write_shiftr(struct stm32_rtc_state *s, mm_u32 v)
{
    if (s->wpr_open[1] == 0u || s->wait_shift != 0u || (s->cr & CR_REFCKON) != 0u) {
        return;
    }
    s->shiftr = v & SHIFTR_MASK;
    s->wait_shift = WAIT_SHIFT;
    rtc_clear_rsf(s);
}

static void rtc_write_reg(struct stm32_rtc_state *s, mm_u32 off, mm_u32 v, mm_bool ns)
{
    mm_u32 denied = ns ? rtc_ns_denied(s->seccfgr, off, MM_TRUE) : 0u;
    mm_bool init_open = s->wpr_open[0] != 0u && (s->icsr & ICSR_INITF) != 0u;
    mm_u32 x = (off == RTC_ALRMBR || off == RTC_ALRMBSSR || off == RTC_ALRBBINR) ? 1u : 0u;
    mm_bool alarm_open = (s->cr & (CR_ALRAE << x)) == 0u;

    rtc_report_refused(s, off, denied);
    if (denied == 0xFFFFFFFFu) {
        return;
    }
    switch (off) {
    case RTC_TR:
        if (init_open) {
            s->tr = v & TR_MASK;
        }
        break;
    case RTC_DR:
        if (init_open) {
            s->dr = v & DR_MASK;
        }
        break;
    case RTC_PRER:
        if (init_open) {
            s->prer = v & PRER_MASK;
            s->apre = 0u;
            s->cal_acc = 0u;
        }
        break;
    case RTC_ICSR:
        rtc_write_icsr(s, v, denied);
        break;
    case RTC_WUTR:
        if (rtc_wut_open(s)) {
            s->wutr = v;
        }
        break;
    case RTC_CR:
        rtc_write_cr(s, v, denied);
        break;
    case RTC_PRIVCFGR:
        s->privcfgr = merge(s->privcfgr, v, CFGR_MASK & ~denied);
        break;
    case RTC_SECCFGR:
        s->seccfgr = v & CFGR_MASK;
        break;
    case RTC_WPR:
        rtc_write_wpr(s, v & 0xFFu, ns);
        break;
    case RTC_CALR:
        rtc_write_calr(s, v);
        break;
    case RTC_SHIFTR:
        rtc_write_shiftr(s, v);
        break;
    case RTC_ALRMAR:
    case RTC_ALRMBR:
        if (alarm_open) {
            s->alrmr[x] = v;
        }
        break;
    case RTC_ALRMASSR:
    case RTC_ALRMBSSR:
        if (alarm_open) {
            s->alrmssr[x] = v & ALRMSSR_MASK;
            s->alrbinr[x] = merge(s->alrbinr[x], v, SS_MASK);
        }
        break;
    case RTC_ALRABINR:
    case RTC_ALRBBINR:
        if (alarm_open) {
            s->alrbinr[x] = v;
        }
        break;
    case RTC_SCR:
        s->sr &= ~(v & ~denied);
        break;
    case RTC_OR:
        s->or_reg = v & OR_MASK;
        break;
    default:
        break;
    }
}

static mm_bool rtc_bus_clock_on(const struct stm32_rtc_state *s)
{
    return s->soc->clock_enabled() ? MM_TRUE : MM_FALSE;
}

/* Works on a copy, so it takes no shadow lock. */
static mm_bool rtc_peek_value(const struct stm32_rtc_state *s, mm_u32 offset, mm_u32 size_bytes,
                              mm_u32 *value_out)
{
    struct stm32_rtc_state copy = *s;

    *value_out = 0u;
    if ((offset & 3u) + size_bytes <= 4u && rtc_bus_clock_on(s)) {
        (void)rtc_flush(&copy);
        *value_out = read_slice(rtc_read_reg(&copy, offset & ~3u), offset & 3u, size_bytes);
    }
    return MM_TRUE;
}

static mm_bool rtc_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    const struct stm32_rtc_alias *al = (const struct stm32_rtc_alias *)opaque;
    struct stm32_rtc_state *s = al->s;
    mm_u32 off = offset & ~3u;
    mm_u32 denied = 0u;

    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if (mmio_peek_mode()) {
        return rtc_peek_value(s, offset, size_bytes, value_out);
    }
    *value_out = 0u;
    if ((offset & 3u) + size_bytes > 4u) {
        return MM_TRUE;
    }
    if (!rtc_bus_clock_on(s)) {
        rtc_warn(s, WARN_CLOCK, "access with the bus clock off");
        return MM_TRUE;
    }
    if (s->soc->access_sec(al->base + offset) == MM_NONSECURE) {
        denied = rtc_ns_denied(s->seccfgr, off, MM_FALSE);
        rtc_report_refused(s, off, denied);
    }
    rtc_sync(s);
    if (denied != 0xFFFFFFFFu) {
        *value_out = read_slice(rtc_read_reg(s, off) & ~denied, offset & 3u, size_bytes);
    }
    return MM_TRUE;
}

static mm_bool rtc_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    const struct stm32_rtc_alias *al = (const struct stm32_rtc_alias *)opaque;
    struct stm32_rtc_state *s = al->s;
    mm_bool ns;

    if (size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if (!rtc_bus_clock_on(s)) {
        rtc_warn(s, WARN_CLOCK, "access with the bus clock off");
        return MM_TRUE;
    }
    if (size_bytes != 4u || (offset & 3u) != 0u) {
        rtc_warn(s, WARN_WIDTH, "write narrower than 32 bits ignored");
        return MM_TRUE;
    }
    if (!s->soc->write_enabled()) {
        return MM_TRUE;
    }
    ns = s->soc->access_sec(al->base + offset) == MM_NONSECURE;
    rtc_sync(s);
    rtc_write_reg(s, offset, value, ns);
    rtc_update(s, 0u);
    return MM_TRUE;
}

static mmio_peek_result_t rtc_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    const struct stm32_rtc_alias *al = (const struct stm32_rtc_alias *)opaque;
    mm_u8 *d = (mm_u8 *)dst;
    mm_u32 v = 0u;
    mm_u32 i;

    if (dst == 0 || size_bytes == 0u || size_bytes > 4u ||
        !rtc_peek_value(al->s, offset, size_bytes, &v)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    for (i = 0u; i < size_bytes; ++i) {
        d[i] = (mm_u8)(v >> (8u * i));
    }
    return MMIO_PEEK_OK;
}

/* ---- Save and load ---- */

static void rtc_fields(struct stm32_rtc_state *s, mm_u32 *f[RTC_FIELDS])
{
    mm_u32 n = 0u;
    mm_u32 i;

    f[n++] = &s->tr;
    f[n++] = &s->dr;
    f[n++] = &s->ss;
    f[n++] = &s->apre;
    f[n++] = &s->cal_acc;
    f[n++] = &s->icsr;
    f[n++] = &s->prer;
    f[n++] = &s->wutr;
    f[n++] = &s->cr;
    f[n++] = &s->privcfgr;
    f[n++] = &s->seccfgr;
    f[n++] = &s->calr;
    f[n++] = &s->shiftr;
    for (i = 0u; i < 2u; ++i) {
        f[n + i] = &s->alrmr[i];
        f[n + 2u + i] = &s->alrmssr[i];
        f[n + 4u + i] = &s->alrbinr[i];
    }
    n += 6u;
    f[n++] = &s->sr;
    f[n++] = &s->or_reg;
    f[n++] = &s->wut_count;
    f[n++] = &s->wut_div;
    f[n++] = &s->hour_adj;
    f[n++] = &s->wait_init;
    f[n++] = &s->wait_restart;
    f[n++] = &s->wait_rsf;
    f[n++] = &s->wait_wutwf;
    f[n++] = &s->wait_shift;
    f[n++] = &s->wait_recal;
    for (i = 0u; i < 2u; ++i) {
        f[n + i] = &s->wpr_step[i];
        f[n + 2u + i] = &s->wpr_open[i];
    }
    n += 4u;
    f[n++] = &s->shadow_tr;
    f[n++] = &s->shadow_dr;
    f[n++] = &s->shadow_lock;
    f[n++] = &s->shadow_reset;
    f[n] = &s->rtc_hz;
}

mm_bool stm32_rtc_save(struct stm32_rtc_state *s, struct mm_snapshot_writer *w)
{
    mm_u32 *f[RTC_FIELDS];
    mm_u32 i;

    if (s == 0 || w == 0) {
        return MM_FALSE;
    }
    rtc_sync(s);
    rtc_fields(s, f);
    for (i = 0u; i < RTC_FIELDS; ++i) {
        mm_u8 b[4];
        mm_u32 k;
        for (k = 0u; k < 4u; ++k) {
            b[k] = (mm_u8)(*f[i] >> (8u * k));
        }
        if (!mm_snapshot_write(w, b, 4u)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

static mm_bool rtc_masks_valid(const struct stm32_rtc_state *s)
{
    mm_u32 i;

    for (i = 0u; i < 2u; ++i) {
        if ((s->alrmssr[i] & ~ALRMSSR_MASK) != 0u || s->wpr_step[i] > 1u || s->wpr_open[i] > 1u) {
            return MM_FALSE;
        }
    }
    return ((s->tr & ~TR_MASK) == 0u && (s->dr & ~DR_MASK) == 0u &&
            (s->shadow_tr & ~TR_MASK) == 0u && (s->shadow_dr & ~DR_MASK) == 0u &&
            (s->icsr & ~ICSR_STORED) == 0u && (s->prer & ~PRER_MASK) == 0u &&
            (s->cr & ~CR_STORED) == 0u && (s->privcfgr & ~CFGR_MASK) == 0u &&
            (s->seccfgr & ~CFGR_MASK) == 0u && (s->calr & ~CALR_MASK) == 0u &&
            (s->shiftr & ~SHIFTR_MASK) == 0u && (s->sr & ~SR_MASK) == 0u &&
            (s->or_reg & ~OR_MASK) == 0u && s->shadow_lock <= (LOCK_TR | LOCK_DR) &&
            s->shadow_reset <= 1u) ? MM_TRUE : MM_FALSE;
}

static mm_bool rtc_counters_valid(const struct stm32_rtc_state *s)
{
    if (s->ss > 0xFFFFu || s->apre > rtc_prediv_a(s) ||
        s->cal_acc >= rtc_cal_div(s->calr, s->prer) || s->rtc_hz > RTC_HZ_MAX) {
        return MM_FALSE;
    }
    if ((s->hour_adj != 0u && s->hour_adj != CR_ADD1H && s->hour_adj != CR_SUB1H) ||
        s->wait_init > WAIT_INIT || s->wait_restart > WAIT_RESTART || s->wait_rsf > WAIT_RSF ||
        s->wait_wutwf > WAIT_WUTWF_MAX || s->wait_shift > WAIT_SHIFT ||
        s->wait_recal > WAIT_RECAL_MAX) {
        return MM_FALSE;
    }
    if ((s->icsr & (ICSR_INIT | ICSR_INITF)) == ICSR_INITF) {
        return MM_FALSE;
    }
    if ((s->cr & CR_WUTE) != 0u) {
        return (s->wut_count >= 1u && s->wut_count <= rtc_wut_reload(s) + 1u &&
                s->wut_div >= 1u && s->wut_div <= rtc_wut_period(s)) ? MM_TRUE : MM_FALSE;
    }
    return (s->wut_count <= 0x20000u && s->wut_div <= 16u) ? MM_TRUE : MM_FALSE;
}

mm_bool stm32_rtc_load(struct stm32_rtc_state *s, struct mm_snapshot_reader *r)
{
    struct stm32_rtc_state next;
    mm_u32 *f[RTC_FIELDS];
    mm_u32 i;

    if (s == 0 || r == 0) {
        return MM_FALSE;
    }
    next = *s;
    rtc_fields(&next, f);
    for (i = 0u; i < RTC_FIELDS; ++i) {
        mm_u8 b[4];
        if (!mm_snapshot_read(r, b, 4u)) {
            return MM_FALSE;
        }
        *f[i] = (mm_u32)b[0] | ((mm_u32)b[1] << 8) | ((mm_u32)b[2] << 16) | ((mm_u32)b[3] << 24);
    }
    if (!rtc_masks_valid(&next) || !rtc_counters_valid(&next)) {
        return MM_FALSE;
    }
    next.acc = 0u;
    next.pending = 0u;
    *s = next;
    rtc_schedule(s);
    s->irq_held[0] = MM_TRUE;
    s->irq_held[1] = MM_TRUE;
    return MM_TRUE;
}

static mm_bool rtc_region_save(void *opaque, struct mm_snapshot_writer *w)
{
    return stm32_rtc_save(((struct stm32_rtc_alias *)opaque)->s, w);
}

static mm_bool rtc_region_load(void *opaque, struct mm_snapshot_reader *r)
{
    if (r == 0 || r->size - r->offset != RTC_FIELDS * 4u) {
        return MM_FALSE;
    }
    return stm32_rtc_load(((struct stm32_rtc_alias *)opaque)->s, r);
}

/* ---- Control ---- */

static void rtc_reset_fields(struct stm32_rtc_state *s)
{
    mm_u32 *f[RTC_FIELDS];
    mm_u32 i;

    rtc_fields(s, f);
    for (i = 0u; i < RTC_FIELDS; ++i) {
        *f[i] = 0u;
    }
    s->dr = DR_RESET;
    s->prer = PRER_RESET;
    s->wutr = WUTR_RESET;
    s->shadow_dr = DR_RESET;
    s->wait_rsf = WAIT_RSF;
}

void stm32_rtc_power_on(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc)
{
    if (s == 0) {
        return;
    }
    memset(s, 0, sizeof(*s));
    s->soc = soc;
    rtc_reset_fields(s);
    rtc_update(s, 0u);
}

mm_bool stm32_rtc_init(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc,
                       struct mmio_bus *bus, struct mm_nvic *nvic)
{
    struct mmio_region r;
    mm_u32 i;

    if (s == 0 || soc == 0 || bus == 0) {
        return MM_FALSE;
    }
    s->soc = soc;
    s->nvic = nvic;
    s->irq_held[0] = MM_TRUE;
    s->irq_held[1] = MM_TRUE;
    memset(&r, 0, sizeof(r));
    r.magic = MMIO_REGION_MAGIC;
    r.flags = MMIO_REGION_F_EXT;
    r.size = 0x400u;
    r.read = rtc_read;
    r.write = rtc_write;
    r.peek = rtc_peek;
    r.version = 1u;
    for (i = 0u; i < 2u; ++i) {
        s->alias[i].s = s;
        s->alias[i].base = soc->base + i * 0x10000000u;
        r.base = s->alias[i].base;
        r.opaque = &s->alias[i];
        r.name = i == 0u ? rtc_name(s) : 0;
        r.save = i == 0u ? rtc_region_save : 0;
        r.load = i == 0u ? rtc_region_load : 0;
        if (!mmio_bus_register_region(bus, &r)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

void stm32_rtc_backup_reset(struct stm32_rtc_state *s)
{
    if (s == 0) {
        return;
    }
    rtc_sync(s);
    rtc_reset_fields(s);
    rtc_update(s, 0u);
    rtc_trace(s, "backup-domain reset", 0u);
}

void stm32_rtc_system_reset(struct stm32_rtc_state *s)
{
    mm_u32 raised;

    if (s == 0) {
        return;
    }
    raised = rtc_flush(s);
    s->wait_init = 0u;
    if ((s->icsr & ICSR_INITF) != 0u) {
        rtc_leave_init(s);
    }
    s->icsr &= ~ICSR_INIT;
    s->shadow_reset = 1u;
    rtc_clear_rsf(s);
    rtc_update(s, raised);
    rtc_trace(s, "system reset", 0u);
}

void stm32_rtc_set_clock(struct stm32_rtc_state *s, mm_u32 rtc_hz)
{
    if (s == 0 || rtc_hz == s->rtc_hz) {
        return;
    }
    rtc_sync(s);
    s->rtc_hz = rtc_hz;
    rtc_update(s, 0u);
    rtc_trace(s, "RTCCLK Hz", rtc_hz);
}

void stm32_rtc_advance_seconds(struct stm32_rtc_state *s, mm_u64 seconds)
{
    mm_u32 raised;

    if (s == 0) {
        return;
    }
    raised = rtc_flush(s);
    raised |= rtc_advance(s, seconds * s->rtc_hz);
    rtc_update(s, raised);
}

void stm32_rtc_set_time(struct stm32_rtc_state *s, const struct mm_rtc_time *t)
{
    if (s == 0 || t == 0) {
        return;
    }
    rtc_sync(s);
    rtc_encode_time(s, t->hour * 3600u + t->minute * 60u + t->second);
    rtc_encode_date(s, day_from_date(t->year % 100u, t->month, t->day), mm_rtc_weekday(t));
    s->ss = rtc_prediv_s(s);
    s->apre = 0u;
    s->cal_acc = 0u;
    s->hour_adj = 0u;
    s->shiftr = 0u;
    s->shadow_lock = 0u;
    rtc_update(s, 0u);
    rtc_trace(s, "time set", 0u);
}

mm_bool stm32_rtc_any_secure(const struct stm32_rtc_state *s)
{
    return (s != 0 && s->seccfgr != 0u) ? MM_TRUE : MM_FALSE;
}
