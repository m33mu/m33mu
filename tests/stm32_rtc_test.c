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
#include <string.h>
#include "stm32_rtc.h"

#define BASE      0x44007800u
#define BASE_S    0x54007800u

#define TR        0x00u
#define DR        0x04u
#define SSR       0x08u
#define ICSR      0x0Cu
#define PRER      0x10u
#define WUTR      0x14u
#define CR        0x18u
#define PRIVCFGR  0x1Cu
#define SECCFGR   0x20u
#define WPR       0x24u
#define CALR      0x28u
#define SHIFTR    0x2Cu
#define TSTR      0x30u
#define ALRMAR    0x40u
#define ALRMASSR  0x44u
#define ALRMBR    0x48u
#define ALRMBSSR  0x4Cu
#define SR        0x50u
#define MISR      0x54u
#define SMISR     0x58u
#define SCR       0x5Cu
#define OR        0x60u
#define ALRABINR  0x70u
#define ALRBBINR  0x74u

#define WUTWF     (1u << 2)
#define SHPF      (1u << 3)
#define INITS     (1u << 4)
#define RSF       (1u << 5)
#define INITF     (1u << 6)
#define INIT      (1u << 7)
#define RECALPF   (1u << 16)

#define REFCKON   (1u << 4)
#define BYPSHAD   (1u << 5)
#define FMT       (1u << 6)
#define ALRAE     (1u << 8)
#define ALRBE     (1u << 9)
#define WUTE      (1u << 10)
#define ALRAIE    (1u << 12)
#define ALRBIE    (1u << 13)
#define WUTIE     (1u << 14)
#define ADD1H     (1u << 16)
#define SUB1H     (1u << 17)
#define BKP       (1u << 18)
#define ALRAFCLR  (1u << 27)
#define ALRBFCLR  (1u << 28)

#define ALRAF     1u
#define ALRBF     2u
#define WUTF      4u

#define SEC       (1u << 15)
#define INITSEC   (1u << 14)
#define CALSEC    (1u << 13)
#define TSSEC     (1u << 3)
#define WUTSEC    (1u << 2)
#define ALRBSEC   (1u << 1)
#define ALRASEC   (1u << 0)

#define LSE       32768u
/* 1000 CPU cycles per RTCCLK pulse. */
#define CPU       32768000u
#define FIELDS    39u
#define SAVE_SIZE (FIELDS * 4u)
#define DAY       86400u
#define EVERY_SEC 0x80808080u

/* Sunday 1 March 2026, 12:00:00. */
#define NOON      0x120000u
#define SUNDAY    0x26E301u

#ifndef DRIFT_HOURS
#define DRIFT_HOURS 8u
#endif

#define CHECK(c) \
    do { \
        if (!(c)) { \
            printf("  line %d: %s\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

static struct mmio_region g_regions[4];
static struct mmio_bus g_bus;
static struct mm_nvic g_nvic;
static struct stm32_rtc_state g_rtc;
static mm_u64 g_cpu_hz;
static mm_bool g_clock;
static mm_bool g_dbp;
static enum mm_sec_state g_sec;
static mm_u32 g_sec_addr;

static mm_u64 fake_cpu_hz(void)
{
    return g_cpu_hz;
}

static mm_bool fake_clock(void)
{
    return g_clock;
}

static mm_bool fake_write_enabled(void)
{
    return g_dbp;
}

static enum mm_sec_state fake_sec(mm_u32 addr)
{
    g_sec_addr = addr;
    return g_sec;
}

static const struct stm32_rtc_soc g_soc = {
    "RTC", BASE, 2, 3, fake_cpu_hz, fake_clock, fake_write_enabled, fake_sec
};

static void attach(void)
{
    mmio_bus_init(&g_bus, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    mmio_bus_enable_step_hooks(&g_bus);
    (void)stm32_rtc_init(&g_rtc, &g_soc, &g_bus, &g_nvic);
    mm_nvic_init(&g_nvic);
}

static void setup_stopped(void)
{
    g_cpu_hz = CPU;
    g_clock = MM_TRUE;
    g_dbp = MM_TRUE;
    g_sec = MM_NONSECURE;
    stm32_rtc_power_on(&g_rtc, &g_soc);
    attach();
}

static void setup(void)
{
    setup_stopped();
    stm32_rtc_set_clock(&g_rtc, LSE);
    stm32_rtc_tick(&g_rtc, 0u);
}

static void wr(mm_u32 off, mm_u32 v)
{
    (void)mmio_bus_write(&g_bus, BASE + off, 4u, v);
}

static mm_u32 rd_n(mm_u32 off, mm_u32 size)
{
    mm_u32 v = 0xDEADBEEFu;
    (void)mmio_bus_read(&g_bus, BASE + off, size, &v);
    return v;
}

static mm_u32 rd(mm_u32 off)
{
    return rd_n(off, 4u);
}

static void set_bits(mm_u32 off, mm_u32 bits)
{
    wr(off, rd(off) | bits);
}

static void clear_bits(mm_u32 off, mm_u32 bits)
{
    wr(off, rd(off) & ~bits);
}

static void wr_secure(mm_u32 off, mm_u32 v)
{
    enum mm_sec_state old = g_sec;
    g_sec = MM_SECURE;
    wr(off, v);
    g_sec = old;
}

static mm_u32 rd_secure(mm_u32 off)
{
    enum mm_sec_state old = g_sec;
    mm_u32 v;
    g_sec = MM_SECURE;
    v = rd(off);
    g_sec = old;
    return v;
}

static void pulses(mm_u64 n)
{
    stm32_rtc_tick(&g_rtc, n * (CPU / LSE));
}

static void unlock(void)
{
    wr(WPR, 0xCAu);
    wr(WPR, 0x53u);
}

static void enter_init(void)
{
    unlock();
    set_bits(ICSR, INIT);
    pulses(2u);
}

static void leave_init(void)
{
    clear_bits(ICSR, INIT);
}

/* The calendar starts to count at the return, with SSR = PREDIV_S and live reads. */
static void start_calendar(mm_u32 tr, mm_u32 dr, mm_u32 fmt)
{
    enter_init();
    wr(TR, tr);
    wr(DR, dr);
    wr(CR, (rd(CR) & ~FMT) | fmt | BYPSHAD);
    leave_init();
    pulses(4u);
}

static void set_cpu_hz(mm_u64 hz)
{
    g_cpu_hz = hz;
    stm32_rtc_tick(&g_rtc, 0u);
}

static mm_bool pended(mm_u32 irq)
{
    return mm_nvic_is_pending(&g_nvic, irq);
}

static mm_bool save_bytes(struct stm32_rtc_state *s, mm_u8 *buf)
{
    struct mm_snapshot_writer w;
    mm_snapshot_writer_init(&w, buf, SAVE_SIZE);
    return stm32_rtc_save(s, &w) && mm_snapshot_bytes_used(&w) == SAVE_SIZE;
}

static mm_bool load_bytes(struct stm32_rtc_state *s, const mm_u8 *buf, mm_u32 size)
{
    struct mm_snapshot_reader r;
    mm_snapshot_reader_init(&r, buf, size);
    return stm32_rtc_load(s, &r);
}

static void put_field(mm_u8 *buf, mm_u32 index, mm_u32 v)
{
    mm_u32 i;
    for (i = 0u; i < 4u; ++i) {
        buf[index * 4u + i] = (mm_u8)(v >> (8u * i));
    }
}

/* ---- 1. Registers ---- */

static int test_reset_values(void)
{
    mm_u32 off;

    setup_stopped();
    for (off = 0u; off < 0x400u; off += 4u) {
        mm_u32 want = 0u;
        if (off == DR) want = 0x2101u;
        if (off == ICSR) want = 0x7u;
        if (off == PRER) want = 0x007F00FFu;
        if (off == WUTR) want = 0xFFFFu;
        CHECK(rd(off) == want);
    }
    CHECK(!stm32_rtc_any_secure(&g_rtc));
    return 0;
}

static int test_masks(void)
{
    static const mm_u32 plain[12][2] = {
        { TR, 0x007F7F7Fu }, { DR, 0x00FFFF3Fu }, { PRER, 0x007F7FFFu }, { WUTR, 0xFFFFFFFFu },
        { CALR, 0xF1FFu }, { ALRMAR, 0xFFFFFFFFu }, { ALRMBR, 0xFFFFFFFFu },
        { ALRMASSR, 0xBF007FFFu }, { ALRMBSSR, 0xBF007FFFu }, { ALRABINR, 0xFFFFFFFFu },
        { ALRBBINR, 0xFFFFFFFFu }, { OR, 1u }
    };
    static const mm_u32 zero[10] = {
        WPR, SHIFTR, TSTR, 0x34u, 0x38u, 0x3Cu, SR, SCR, 0x64u, 0x3FCu
    };
    mm_u32 i;

    setup();
    enter_init();
    for (i = 0u; i < 12u; ++i) {
        wr(plain[i][0], 0xFFFFFFFFu);
        CHECK(rd(plain[i][0]) == plain[i][1]);
    }
    wr(CR, 0xFFFFFFFFu);
    CHECK(rd(CR) == 0xFFFCFFFFu);
    wr(ICSR, 0xFFFFFFFFu);
    CHECK((rd(ICSR) & 0xFFFEFFC0u) == 0x1FC0u);
    wr(PRIVCFGR, 0xFFFFFFFFu);
    CHECK(rd(PRIVCFGR) == 0xE00Fu);
    for (i = 0u; i < 10u; ++i) {
        wr(zero[i], 0xFFFFFFFFu);
        CHECK(rd(zero[i]) == 0u);
    }
    wr(SECCFGR, 0xFFFFFFFFu);
    CHECK(rd(SECCFGR) == 0u);
    wr_secure(SECCFGR, 0xFFFFFFFFu);
    CHECK(rd(SECCFGR) == 0xE00Fu);
    CHECK(stm32_rtc_any_secure(&g_rtc));
    return 0;
}

static int test_access_width(void)
{
    mm_u32 v = 0u;

    setup();
    CHECK(rd_n(PRER, 1u) == 0xFFu);
    CHECK(rd_n(PRER + 2u, 1u) == 0x7Fu);
    CHECK(rd_n(PRER, 2u) == 0xFFu);
    CHECK(rd_n(PRER + 2u, 2u) == 0x7Fu);
    CHECK(mmio_bus_write(&g_bus, BASE + OR, 1u, 1u));
    CHECK(mmio_bus_write(&g_bus, BASE + OR, 2u, 1u));
    CHECK(rd(OR) == 0u);
    CHECK(mmio_bus_write(&g_bus, BASE_S + OR, 4u, 1u));
    CHECK(g_sec_addr == BASE_S + OR);
    CHECK(rd(OR) == 1u);
    CHECK(g_sec_addr == BASE + OR);
    CHECK(mmio_bus_read(&g_bus, BASE_S + PRER, 4u, &v) && v == 0x007F00FFu);
    return 0;
}

static int test_gates(void)
{
    setup();
    g_dbp = MM_FALSE;
    wr(OR, 1u);
    wr(ALRMAR, 0x1234u);
    unlock();
    CHECK(rd(OR) == 0u && rd(ALRMAR) == 0u);
    CHECK(rd(PRER) == 0x007F00FFu);
    g_dbp = MM_TRUE;
    set_bits(ICSR, INIT);
    CHECK((rd(ICSR) & INIT) == 0u);
    g_clock = MM_FALSE;
    wr(OR, 1u);
    CHECK(rd(PRER) == 0u);
    g_clock = MM_TRUE;
    CHECK(rd(OR) == 0u);
    return 0;
}

/* ---- 2. Calendar ---- */

static int test_rollover(void)
{
    static const mm_u32 cases[][5] = {
        /* FMT, TR, DR, then TR and DR one second later */
        { 0u, 0x000009u, 0x26E301u, 0x000010u, 0x26E301u },
        { 0u, 0x000059u, 0x26E301u, 0x000100u, 0x26E301u },
        { 0u, 0x095959u, 0x26E301u, 0x100000u, 0x26E301u },
        { 0u, 0x195959u, 0x26E301u, 0x200000u, 0x26E301u },
        { 0u, 0x235959u, 0x26E301u, 0x000000u, 0x262302u },
        { 0u, 0x235959u, 0x268430u, 0x000000u, 0x26A501u },
        { 0u, 0x235959u, 0x262831u, 0x000000u, 0x264901u },
        { 0u, 0x235959u, 0x269231u, 0x000000u, 0x27A101u },
        { 0u, 0x235959u, 0x234228u, 0x000000u, 0x236301u },
        { 0u, 0x235959u, 0x246228u, 0x000000u, 0x248229u },
        { 0u, 0x235959u, 0x248229u, 0x000000u, 0x24A301u },
        { 0u, 0x235959u, 0x002228u, 0x000000u, 0x004229u },
        { 0u, 0x235958u, 0x999231u, 0x235959u, 0x999231u },
        { 0u, 0x235959u, 0x999231u, 0x235959u, 0x999231u },
        { FMT, 0x115959u, 0x26E301u, 0x520000u, 0x26E301u },
        { FMT, 0x525959u, 0x26E301u, 0x410000u, 0x26E301u },
        { FMT, 0x515959u, 0x26E301u, 0x120000u, 0x262302u },
        { FMT, 0x125959u, 0x26E301u, 0x010000u, 0x26E301u },
        /* A wrong week day still counts; invalid digits are cut at the carry. */
        { 0u, 0x235959u, 0x262301u, 0x000000u, 0x264302u },
        { 0u, 0x01017Au, 0x26E301u, 0x010200u, 0x26E301u }
    };
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        start_calendar(cases[i][1], cases[i][2], cases[i][0]);
        pulses(LSE - 1u);
        CHECK(rd(TR) == cases[i][1] && rd(DR) == cases[i][2]);
        pulses(1u);
        CHECK(rd(TR) == cases[i][3] && rd(DR) == cases[i][4]);
    }
    return 0;
}

/* 29 February 2024 to 29 February 2028 is 1461 days. */
static int test_long_jump(void)
{
    setup();
    start_calendar(NOON, 0x248229u, 0u);
    pulses((mm_u64)1461u * DAY * LSE);
    CHECK(rd(TR) == NOON);
    CHECK(rd(DR) == 0x284229u);
    return 0;
}

/* ---- 3. Prescalers ---- */

static int test_prescalers(void)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    CHECK(rd(SSR) == 255u);
    pulses(127u);
    CHECK(rd(SSR) == 255u);
    pulses(1u);
    CHECK(rd(SSR) == 254u);
    pulses(254u * 128u);
    CHECK(rd(SSR) == 0u && rd(TR) == NOON);
    pulses(128u);
    CHECK(rd(SSR) == 255u && rd(TR) == NOON + 1u);

    enter_init();
    wr(PRER, 0x7FFFu);
    leave_init();
    pulses(3u);
    CHECK(rd(SSR) == 0x7FFFu);
    pulses(1u + 1000u);
    CHECK(rd(SSR) == 0x7FFFu - 1000u);
    pulses(LSE - 1000u);
    CHECK(rd(SSR) == 0x7FFFu && rd(TR) == NOON + 2u);

    /* HSE / 2 = 4 MHz = 125 x 32000. */
    enter_init();
    wr(PRER, (124u << 16) | 31999u);
    leave_init();
    pulses(4u);
    stm32_rtc_set_clock(&g_rtc, 4000000u);
    stm32_rtc_tick(&g_rtc, CPU);
    CHECK(rd(SSR) == 31999u && rd(TR) == NOON + 3u);
    return 0;
}

/* ---- 4. Write protection ---- */

static int test_wpr(void)
{
    setup();
    set_bits(ICSR, INIT);
    CHECK((rd(ICSR) & INIT) == 0u);
    wr(CALR, 5u);
    CHECK(rd(CALR) == 0u);
    wr(SHIFTR, 5u);
    CHECK((rd(ICSR) & SHPF) == 0u);
    wr(CR, ADD1H | BKP | BYPSHAD);
    CHECK(rd(CR) == (BKP | BYPSHAD));
    CHECK(g_rtc.hour_adj == 0u);
    wr(CR, 0u);
    wr(WPR, 0x53u);
    wr(CALR, 5u);
    CHECK(rd(CALR) == 0u);
    wr(WPR, 0xCAu);
    wr(WPR, 0x54u);
    wr(WPR, 0x53u);
    wr(CALR, 5u);
    CHECK(rd(CALR) == 0u);

    enter_init();
    CHECK((rd(ICSR) & INITF) != 0u);
    wr(WPR, 0xFFu);
    wr(TR, NOON);
    wr(DR, SUNDAY);
    wr(PRER, 0u);
    wr(CR, FMT | REFCKON | BKP);
    CHECK(rd(TR) == 0u && rd(DR) == 0x2101u && rd(PRER) == 0x007F00FFu);
    CHECK(rd(CR) == BKP);
    wr(ICSR, 0x1F00u);
    CHECK((rd(ICSR) & (0x1F00u | INIT | INITF)) == (INIT | INITF));
    unlock();
    wr(TR, NOON);
    wr(DR, SUNDAY);
    wr(PRER, 0x007F00FEu);
    wr(CR, FMT | REFCKON);
    CHECK(rd(TR) == NOON && rd(DR) == SUNDAY && rd(PRER) == 0x007F00FEu);
    CHECK(rd(CR) == (FMT | REFCKON));
    wr(CALR, 5u);
    CHECK(rd(CALR) == 5u);
    return 0;
}

/* Registers that HAL writes with WPR locked. */
static int test_wpr_free(void)
{
    setup();
    wr(ALRMAR, 0x80808080u);
    wr(ALRABINR, 7u);
    wr(WUTR, 3u);
    wr(CR, ALRAE | ALRAIE | 4u);
    CHECK(rd(ALRMAR) == 0x80808080u && rd(ALRMASSR) == 7u && rd(WUTR) == 3u);
    CHECK(rd(CR) == (ALRAE | ALRAIE | 4u));
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    clear_bits(ICSR, RSF);
    CHECK((rd(ICSR) & RSF) == 0u);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    return 0;
}

/* ---- 5. Initialisation mode ---- */

static int test_init_mode(void)
{
    setup();
    unlock();
    wr(TR, NOON);
    wr(DR, SUNDAY);
    wr(PRER, 0u);
    wr(CR, FMT | REFCKON);
    CHECK(rd(CR) == 0u && rd(PRER) == 0x007F00FFu);
    /* LL_RTC_ClearFlag_RS writes ones to BIN and BCDU. */
    wr(ICSR, 0xFFFFFF5Fu);
    CHECK((rd(ICSR) & 0x1FC0u) == 0u);

    set_bits(ICSR, INIT);
    pulses(1u);
    CHECK((rd(ICSR) & (INIT | INITF)) == INIT);
    pulses(1u);
    CHECK((rd(ICSR) & (INIT | INITF | RSF)) == (INIT | INITF));
    CHECK((rd(ICSR) & INITS) == 0u);
    wr(TR, NOON);
    pulses((mm_u64)10u * LSE);
    CHECK(rd(TR) == NOON);
    leave_init();
    CHECK((rd(ICSR) & (INIT | INITF | RSF)) == 0u);
    pulses(3u);
    CHECK((rd(ICSR) & RSF) == 0u);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    pulses(LSE - 1u);
    CHECK(rd(TR) == NOON);
    (void)rd(DR);
    pulses(1u);
    CHECK(rd(TR) == NOON + 1u);
    (void)rd(DR);

    /* The second session writes the date only and keeps the time. */
    enter_init();
    wr(DR, 0x002101u);
    CHECK((rd(ICSR) & INITS) == 0u);
    wr(DR, 0x012101u);
    CHECK((rd(ICSR) & INITS) != 0u);
    leave_init();
    pulses(4u);
    CHECK(rd(SSR) == 255u);
    CHECK(rd(TR) == NOON + 1u);
    CHECK(rd(DR) == 0x012101u);

    /* INIT cleared before INITF. */
    set_bits(ICSR, INIT);
    leave_init();
    pulses(10u);
    CHECK((rd(ICSR) & (INIT | INITF)) == 0u);
    return 0;
}

static int test_reset_in_init(void)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    enter_init();
    wr(TR, 0x130000u);
    stm32_rtc_system_reset(&g_rtc);
    CHECK((rd(ICSR) & (INIT | INITF)) == 0u);
    pulses(4u + LSE);
    CHECK(rd(TR) == 0x130001u && rd(DR) == SUNDAY);
    return 0;
}

/* ---- 6. Shadow registers ---- */

static void shadow_setup(void)
{
    setup();
    start_calendar(0x235959u, SUNDAY, 0u);
    clear_bits(CR, BYPSHAD);
    pulses(1u);
}

static int test_shadow_locks(void)
{
    shadow_setup();
    CHECK((rd(ICSR) & RSF) != 0u);
    CHECK(rd(SSR) == 255u);
    pulses(LSE);
    CHECK(rd(SSR) == 255u);
    CHECK(rd(TR) == 0x235959u && rd(TR) == 0x235959u);
    CHECK(rd(DR) == SUNDAY);
    CHECK(rd(TR) == 0u && rd(DR) == 0x262302u);

    shadow_setup();
    CHECK(rd(TR) == 0x235959u);
    pulses(LSE);
    CHECK(rd(TR) == 0u);
    CHECK(rd(DR) == SUNDAY);
    CHECK(rd(DR) == 0x262302u);
    return 0;
}

static int test_shadow_releases(void)
{
    mm_u32 how;

    for (how = 0u; how < 4u; ++how) {
        shadow_setup();
        (void)rd(SSR);
        pulses(LSE);
        if (how == 0u) {
            clear_bits(ICSR, RSF);
        } else if (how == 1u) {
            enter_init();
        } else if (how == 2u) {
            set_bits(CR, BYPSHAD);
            CHECK((rd(ICSR) & RSF) == 0u);
        } else {
            stm32_rtc_system_reset(&g_rtc);
            pulses(1u);
        }
        CHECK(rd(TR) == 0u);
        CHECK(rd(DR) == 0x262302u);
    }

    /* RSF comes back while a lock is held. */
    shadow_setup();
    clear_bits(ICSR, RSF);
    (void)rd(SSR);
    pulses(LSE);
    CHECK((rd(ICSR) & RSF) != 0u);
    CHECK(rd(TR) == 0x235959u);

    /* Live reads take no lock. */
    shadow_setup();
    set_bits(CR, BYPSHAD);
    (void)rd(SSR);
    pulses(LSE);
    CHECK((rd(ICSR) & RSF) == 0u);
    CHECK(rd(TR) == 0u && rd(DR) == 0x262302u);
    return 0;
}

static int test_shadow_after_reset(void)
{
    shadow_setup();
    pulses(1280u);
    stm32_rtc_system_reset(&g_rtc);
    CHECK((rd(ICSR) & RSF) == 0u);
    CHECK(rd(SSR) == 0u && rd(TR) == 0u && rd(DR) == 0x2101u);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    CHECK(rd(SSR) == 245u && rd(TR) == 0x235959u && rd(DR) == SUNDAY);
    return 0;
}

/* ---- 7. Daylight saving and shift ---- */

static int test_hour_adjust(void)
{
    static const mm_u32 cases[][6] = {
        /* CR bits, FMT, TR, DR, then TR and DR one second later */
        { ADD1H, 0u, 0x015959u, SUNDAY, 0x030000u, SUNDAY },
        { SUB1H, 0u, 0x025959u, SUNDAY, 0x020000u, SUNDAY },
        { SUB1H, 0u, 0x003000u, SUNDAY, 0x003001u, SUNDAY },
        { ADD1H | SUB1H, 0u, 0x100000u, SUNDAY, 0x090001u, SUNDAY },
        { ADD1H, 0u, 0x233000u, SUNDAY, 0x003001u, 0x262302u },
        { ADD1H, FMT, 0x113000u, SUNDAY, 0x523001u, SUNDAY }
    };
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        start_calendar(cases[i][2], cases[i][3], cases[i][1]);
        set_bits(CR, cases[i][0]);
        CHECK((rd(CR) & (ADD1H | SUB1H)) == 0u);
        pulses(LSE - 1u);
        CHECK(rd(TR) == cases[i][2]);
        pulses(1u);
        CHECK(rd(TR) == cases[i][4] && rd(DR) == cases[i][5]);
    }
    /* The adjustment happens once, also inside a long jump. */
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    set_bits(CR, ADD1H);
    pulses((mm_u64)60u * LSE);
    CHECK(rd(TR) == 0x130100u);
    enter_init();
    set_bits(CR, ADD1H);
    leave_init();
    pulses(4u + LSE);
    CHECK(rd(TR) == 0x130101u);
    return 0;
}

static int test_shift(void)
{
    /* Delay by 10/256 s. */
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(SHIFTR, 10u);
    CHECK((rd(ICSR) & SHPF) != 0u && rd(SHIFTR) == 0u);
    wr(SHIFTR, 100u);
    pulses(1u);
    CHECK((rd(ICSR) & SHPF) != 0u && rd(SSR) == 255u);
    pulses(1u);
    CHECK((rd(ICSR) & SHPF) == 0u && rd(SSR) == 265u);
    pulses(266u * 128u - 3u);
    CHECK(rd(TR) == NOON && rd(SSR) == 0u);
    pulses(1u);
    CHECK(rd(TR) == NOON + 1u && rd(SSR) == 255u);

    /* Advance by 1 - 56/256 s: the next second begins 200 ck_apre earlier. */
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(SHIFTR, 0x80000000u | 56u);
    pulses(2u);
    CHECK(rd(TR) == NOON + 1u && rd(SSR) == 311u);
    pulses(312u * 128u - 3u);
    CHECK(rd(TR) == NOON + 1u);
    pulses(1u);
    CHECK(rd(TR) == NOON + 2u && rd(SSR) == 255u);

    /* RSF waits for the end of the shift. */
    clear_bits(CR, BYPSHAD);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    wr(SHIFTR, 1u);
    CHECK((rd(ICSR) & RSF) == 0u);
    pulses(2u);
    CHECK((rd(ICSR) & (RSF | SHPF)) == 0u);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);

    enter_init();
    set_bits(CR, REFCKON);
    leave_init();
    pulses(4u);
    wr(SHIFTR, 10u);
    CHECK((rd(ICSR) & SHPF) == 0u);
    return 0;
}

/* ---- 8. Calibration ---- */

/* 8 h of calendar time are 900 x 2^20 calibrated pulses, and 2^20 of them take
 * 2^20 + CALM - 512 x CALP pulses of RTCCLK. */
static int test_calibration(void)
{
    static const mm_u32 cases[][3] = {
        /* CALR, PRER, RTCCLK pulses for 8 h */
        { 0x0000u, 0x007F00FFu, 943718400u },
        { 0x01FFu, 0x007F00FFu, 944178300u },
        { 0x8000u, 0x007F00FFu, 943257600u },
        { 0x81FFu, 0x007F00FFu, 943717500u },
        { 0x41FFu, 0x007F00FFu, 944175600u },
        { 0x21FFu, 0x007F00FFu, 944177400u },
        { 0x8000u, 0x00031FFFu, 943257600u },
        { 0x8000u, 0x00013FFFu, 943718400u }
    };
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        enter_init();
        wr(PRER, cases[i][1]);
        wr(CALR, cases[i][0]);
        CHECK(rd(CALR) == cases[i][0]);
        start_calendar(0u, SUNDAY, 0u);
        pulses(cases[i][2] - 1u);
        CHECK(rd(TR) == 0x075959u && rd(SSR) == 0u);
        pulses(1u);
        CHECK(rd(TR) == 0x080000u && rd(SSR) == (cases[i][1] & 0x7FFFu));
    }
    return 0;
}

static int test_recalpf(void)
{
    setup();
    unlock();
    wr(CALR, 0x10u);
    CHECK((rd(ICSR) & RECALPF) != 0u);
    wr(CALR, 0x20u);
    CHECK(rd(CALR) == 0x10u);
    pulses(3u * 128u - 1u);
    CHECK((rd(ICSR) & RECALPF) != 0u);
    pulses(1u);
    CHECK((rd(ICSR) & RECALPF) == 0u);
    wr(CALR, 0x20u);
    CHECK(rd(CALR) == 0x20u);
    return 0;
}

/* ---- 9. Alarms ---- */

struct alarm_case {
    mm_u32 fmt;
    mm_u32 tr;
    mm_u32 alrmr;
    mm_u32 ssr;
    mm_u64 ticks;               /* ck_apre pulses to the flag, 0 = never */
};

static int test_alarm_matches(void)
{
    static const struct alarm_case cases[] = {
        { 0u, NOON, 0x80808080u, 0u, 256u },
        { 0u, NOON, 0x80808030u, 0u, 30u * 256u },
        { 0u, NOON, 0x80800510u, 0u, 310u * 256u },
        { 0u, NOON, 0x80800080u, 0u, 256u },
        { 0u, NOON, 0x80110000u, 0u, (mm_u64)82800u * 256u },
        { 0u, NOON, 0x80120000u, 0u, (mm_u64)86400u * 256u },
        { 0u, NOON, 0x28120000u, 0u, (mm_u64)27u * DAY * 256u },
        { 0u, NOON, 0x31115959u, 0u, ((mm_u64)30u * DAY - 1u) * 256u },
        { 0u, NOON, 0x02808080u, 0u, (mm_u64)43200u * 256u },
        { 0u, NOON, 0x47120000u, 0u, (mm_u64)7u * DAY * 256u },
        { 0u, NOON, 0x41000000u, 0u, (mm_u64)43200u * 256u },
        { 0u, NOON, 0x32120000u, 0u, 0u },
        { 0u, NOON, 0x40120000u, 0u, 0u },
        { 0u, NOON, 0x80240000u, 0u, 0u },
        { 0u, NOON, 0x8080805Au, 0u, 0u },
        { 0u, NOON, 0x80520000u, 0u, 0u },
        { FMT, 0x520000u, 0x80410000u, 0u, (mm_u64)3600u * 256u },
        { FMT, 0x520000u, 0x80120000u, 0u, (mm_u64)43200u * 256u },
        { FMT, 0x520000u, 0x80010000u, 0u, (mm_u64)46800u * 256u },
        /* Sub-seconds: SSR counts down from 255. */
        { 0u, NOON, 0x80808080u, (15u << 24) | 100u, 155u },
        { 0u, NOON, 0x80808080u, (63u << 24) | 100u, 155u },
        { 0u, NOON, 0x80808080u, (1u << 24) | 0u, 1u },
        { 0u, NOON, 0x80808080u, (1u << 24) | 1u, 2u },
        { 0u, NOON, 0x80808080u, (4u << 24) | 5u, 10u },
        { 0u, NOON, 0x80808002u, (4u << 24) | 5u, 2u * 256u + 10u },
        { 0u, NOON, 0x80808002u, (8u << 24) | 255u, 2u * 256u },
        { 0u, NOON, 0x80808080u, (15u << 24) | 300u, 0u }
    };
    mm_u32 x;
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        for (x = 0u; x < 2u; ++x) {
            const struct alarm_case *c = &cases[i];
            mm_u32 flag = ALRAF << x;
            setup();
            start_calendar(c->tr, SUNDAY, c->fmt);
            wr(ALRMAR + 8u * x, c->alrmr);
            wr(ALRMASSR + 8u * x, c->ssr);
            set_bits(CR, ALRAE << x);
            if (c->ticks == 0u) {
                pulses((mm_u64)400u * DAY * LSE);
                CHECK(rd(SR) == 0u);
                continue;
            }
            pulses(c->ticks * 128u - 1u);
            CHECK(rd(SR) == 0u);
            pulses(1u);
            CHECK(rd(SR) == flag);
            wr(SCR, flag);
            CHECK(rd(SR) == 0u);
        }
    }
    return 0;
}

static int test_alarm_date_gap(void)
{
    /* From 31 January 2026 the next day 31 is 31 March, 59 days later. */
    setup();
    start_calendar(NOON, 0x26C131u, 0u);
    wr(ALRMAR, 0x31120000u);
    set_bits(CR, ALRAE);
    pulses((mm_u64)59u * DAY * LSE - 1u);
    CHECK(rd(SR) == 0u);
    pulses(1u);
    CHECK(rd(SR) == ALRAF && rd(DR) == 0x264331u);
    return 0;
}

static int test_alarm_registers(void)
{
    setup();
    wr(ALRABINR, 0x12345678u);
    CHECK(rd(ALRMASSR) == 0x5678u);
    wr(ALRMASSR, (3u << 24) | 0x1111u);
    CHECK(rd(ALRABINR) == 0x12341111u && rd(ALRMASSR) == 0x03001111u);
    CHECK(rd(ALRMBSSR) == 0u && rd(ALRBBINR) == 0u);
    set_bits(CR, ALRAE);
    wr(ALRMAR, 1u);
    wr(ALRMASSR, 0u);
    wr(ALRABINR, 0u);
    CHECK(rd(ALRMAR) == 0u && rd(ALRABINR) == 0x12341111u && rd(ALRMASSR) == 0x03001111u);
    wr(ALRMBR, 1u);
    wr(ALRMBSSR, 2u);
    CHECK(rd(ALRMBR) == 1u && rd(ALRBBINR) == 2u);
    /* The write that clears ALRAE does not open the registers for itself. */
    clear_bits(CR, ALRAE);
    wr(ALRMAR, 1u);
    CHECK(rd(ALRMAR) == 1u);
    return 0;
}

static int test_alarm_auto_clear(void)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(ALRMAR, 0x80808001u);
    wr(ALRMBR, EVERY_SEC);
    wr(ALRMBSSR, 1u << 24);
    set_bits(CR, ALRAE | ALRAFCLR | ALRBE | ALRBFCLR);
    pulses(LSE);
    CHECK((rd(SR) & ALRAF) != 0u);
    pulses(127u);
    CHECK((rd(SR) & ALRAF) != 0u);
    pulses(1u);
    CHECK((rd(SR) & ALRAF) == 0u);
    /* Alarm B matches each even SSR: 254 now, 253 next. */
    CHECK((rd(SR) & ALRBF) != 0u);
    pulses(128u);
    CHECK((rd(SR) & ALRBF) == 0u);
    /* A jump over the event leaves no flag, one that ends on it does. */
    pulses((mm_u64)60u * LSE);
    CHECK((rd(SR) & ALRAF) == 0u);
    pulses((mm_u64)60u * LSE - 256u);
    CHECK((rd(SR) & ALRAF) != 0u);
    return 0;
}

static int test_alarm_after_hour_adjust(void)
{
    setup();
    start_calendar(0x015959u, SUNDAY, 0u);
    wr(ALRMAR, 0x80030000u);
    wr(ALRMBR, 0x80020000u);
    set_bits(CR, ALRAE | ALRBE | ADD1H);
    pulses((mm_u64)10u * LSE);
    CHECK(rd(TR) == 0x030009u);
    CHECK(rd(SR) == ALRAF);
    return 0;
}

/* ---- 10. Wake-up timer ---- */

static int test_wut_periods(void)
{
    static const mm_u32 cases[][3] = {
        /* WUCKSEL, WUT, RTCCLK pulses per period */
        { 0u, 4u, 80u }, { 1u, 4u, 40u }, { 2u, 4u, 20u }, { 3u, 4u, 10u },
        { 0u, 0u, 16u }, { 4u, 1u, 2u * LSE }, { 5u, 0u, LSE }
    };
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        start_calendar(NOON, SUNDAY, 0u);
        wr(WUTR, cases[i][1]);
        set_bits(CR, cases[i][0]);
        set_bits(CR, WUTE);
        pulses(cases[i][2] - 1u);
        CHECK(rd(SR) == 0u);
        pulses(1u);
        CHECK(rd(SR) == WUTF);
        wr(SCR, WUTF);
        pulses(cases[i][2] - 1u);
        CHECK(rd(SR) == 0u);
        pulses(1u);
        CHECK(rd(SR) == WUTF);
    }

    for (i = 6u; i < 8u; ++i) {
        setup();
        start_calendar(NOON, SUNDAY, 0u);
        wr(WUTR, 2u);
        set_bits(CR, i);
        set_bits(CR, WUTE);
        pulses((mm_u64)65539u * LSE - 1u);
        CHECK(rd(SR) == 0u);
        pulses(1u);
        CHECK(rd(SR) == WUTF);
    }
    return 0;
}

static int test_wut_write_flag(void)
{
    static const mm_u32 delay[8] = { 17u, 9u, 5u, 3u, 129u, 129u, 129u, 129u };
    mm_u32 i;

    for (i = 0u; i < 8u; ++i) {
        setup();
        wr(CR, i);
        set_bits(CR, WUTE);
        CHECK((rd(ICSR) & WUTWF) == 0u);
        wr(WUTR, 1u);
        wr(CR, WUTE | (i ^ 1u));
        CHECK(rd(WUTR) == 0xFFFFu && rd(CR) == (WUTE | i));
        clear_bits(CR, WUTE);
        pulses(delay[i] - 1u);
        CHECK((rd(ICSR) & WUTWF) == 0u);
        wr(WUTR, 1u);
        CHECK(rd(WUTR) == 0xFFFFu);
        pulses(1u);
        CHECK((rd(ICSR) & WUTWF) != 0u);
        wr(WUTR, 1u);
        wr(CR, i ^ 1u);
        CHECK(rd(WUTR) == 1u && rd(CR) == (i ^ 1u));
    }

    /* Initialisation mode opens the registers without WUTWF. */
    setup();
    enter_init();
    set_bits(CR, WUTE);
    clear_bits(CR, WUTE);
    CHECK((rd(ICSR) & WUTWF) == 0u);
    wr(WUTR, 1u);
    wr(CR, 3u);
    CHECK(rd(WUTR) == 1u && rd(CR) == 3u);
    return 0;
}

static int test_wut_auto_clear(void)
{
    /* RTCCLK/2: WUT = 9 gives a flag each 20 pulses, cleared WUT - WUTOCLR + 1 clocks later. */
    static const mm_u32 cases[2][2] = { { 1u, 18u }, { 9u, 2u } };
    mm_u32 i;

    for (i = 0u; i < 2u; ++i) {
        setup();
        wr(WUTR, (cases[i][0] << 16) | 9u);
        wr(CR, 3u);
        set_bits(CR, WUTE);
        pulses(20u);
        CHECK(rd(SR) == WUTF);
        pulses(cases[i][1] - 1u);
        CHECK(rd(SR) == WUTF);
        pulses(1u);
        CHECK(rd(SR) == 0u);
        pulses(20u - cases[i][1]);
        CHECK(rd(SR) == WUTF);
        pulses(2000u + cases[i][1]);
        CHECK(rd(SR) == 0u);
        pulses(2000u - 1u);
        CHECK(rd(SR) == WUTF);
        pulses(1u);
        CHECK(rd(SR) == 0u);
    }

    /* 17 bits: R = 0x10001, period 0x10002 s, cleared after R - 5 + 1 = 0xFFFD s. */
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(WUTR, (5u << 16) | 1u);
    set_bits(CR, 6u);
    set_bits(CR, WUTE);
    pulses((mm_u64)0x10002u * LSE);
    CHECK(rd(SR) == WUTF);
    pulses((mm_u64)0xFFFDu * LSE - 1u);
    CHECK(rd(SR) == WUTF);
    pulses(1u);
    CHECK(rd(SR) == 0u);

    /* WUTOCLR above WUT: only software clears the flag. */
    setup();
    wr(WUTR, (3u << 16) | 2u);
    wr(CR, 3u);
    set_bits(CR, WUTE);
    pulses(6u);
    CHECK(rd(SR) == WUTF);
    pulses(600u);
    CHECK(rd(SR) == WUTF);
    return 0;
}

static int test_wut_runs_over_reset_and_init(void)
{
    setup();
    wr(WUTR, 99u);
    wr(CR, WUTE);
    pulses(800u);
    stm32_rtc_system_reset(&g_rtc);
    enter_init();
    pulses(797u);
    CHECK(rd(SR) == 0u);
    pulses(1u);
    CHECK(rd(SR) == WUTF);

    /* ck_spre stops in initialisation mode. */
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(WUTR, 0u);
    set_bits(CR, 4u);
    set_bits(CR, WUTE);
    enter_init();
    pulses((mm_u64)10u * LSE);
    CHECK(rd(SR) == 0u);
    leave_init();
    pulses(4u + LSE);
    CHECK(rd(SR) == WUTF);
    return 0;
}

/* ---- 11. Interrupts ---- */

static int test_irq_routing(void)
{
    static const mm_u32 cases[][3] = {
        /* SECCFGR, MISR, SMISR */
        { 0u, 7u, 0u }, { ALRASEC, 6u, 1u }, { ALRBSEC, 5u, 2u }, { WUTSEC, 3u, 4u },
        { TSSEC | INITSEC | CALSEC, 7u, 0u }, { SEC, 0u, 7u }
    };
    mm_u32 i;

    for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        setup();
        g_sec = MM_SECURE;
        start_calendar(NOON, SUNDAY, 0u);
        wr(SECCFGR, cases[i][0]);
        wr(ALRMAR, EVERY_SEC);
        wr(ALRMBR, EVERY_SEC);
        wr(WUTR, 0u);
        set_bits(CR, 4u);
        set_bits(CR, WUTE | ALRAE | ALRBE);
        pulses(LSE);
        CHECK(rd(SR) == 7u && rd(MISR) == 0u && rd(SMISR) == 0u);
        CHECK(!pended(2u) && !pended(3u));
        set_bits(CR, WUTIE | ALRAIE | ALRBIE);
        CHECK(rd(MISR) == cases[i][1] && rd(SMISR) == cases[i][2]);
        CHECK((pended(2u) != 0) == (cases[i][1] != 0u));
        CHECK((pended(3u) != 0) == (cases[i][2] != 0u));
    }
    return 0;
}

static void alarm_irq_setup(mm_u32 extra)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(ALRMAR, EVERY_SEC);
    set_bits(CR, ALRAE | ALRAIE | extra);
}

static void take_irq(void)
{
    mm_nvic_set_pending(&g_nvic, 2u, MM_FALSE);
    mm_nvic_set_active(&g_nvic, 2u, MM_TRUE);
}

static int test_irq_level(void)
{
    alarm_irq_setup(0u);
    pulses(LSE - 1u);
    CHECK(!pended(2u));
    pulses(1u);
    CHECK(pended(2u));

    /* A handler that clears the flag is not entered again. */
    take_irq();
    stm32_rtc_tick(&g_rtc, 10u);
    CHECK(!pended(2u));
    wr(SCR, ALRAF);
    mm_nvic_set_active(&g_nvic, 2u, MM_FALSE);
    stm32_rtc_tick(&g_rtc, 10u);
    CHECK(!pended(2u));
    pulses(LSE);
    CHECK(pended(2u));

    /* One that does not is entered at the first tick after its return. */
    take_irq();
    stm32_rtc_tick(&g_rtc, 10u);
    CHECK(!pended(2u));
    mm_nvic_set_active(&g_nvic, 2u, MM_FALSE);
    stm32_rtc_tick(&g_rtc, 10u);
    CHECK(pended(2u));

    /* The flag outlives a system reset, which drops the pending state. */
    stm32_rtc_system_reset(&g_rtc);
    attach();
    CHECK(!pended(2u));
    stm32_rtc_tick(&g_rtc, 1u);
    CHECK(pended(2u));
    return 0;
}

static int test_irq_auto_clear(void)
{
    alarm_irq_setup(ALRAFCLR);
    stm32_rtc_tick(&g_rtc, stm32_rtc_cycles_until_event(&g_rtc));
    CHECK(pended(2u));
    mm_nvic_set_pending(&g_nvic, 2u, MM_FALSE);
    pulses(200u);
    CHECK(!pended(2u));
    stm32_rtc_tick(&g_rtc, stm32_rtc_cycles_until_event(&g_rtc));
    CHECK(pended(2u));

    /* A tick that runs past the clear still pends the line. */
    alarm_irq_setup(ALRAFCLR);
    pulses(LSE + 128u);
    CHECK(pended(2u));
    CHECK(rd(SR) == 0u);
    return 0;
}

/* The flag is set and cleared again while the handler of the previous one runs. */
static int test_irq_event_in_handler(void)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr(WUTR, (9u << 16) | 9u);
    set_bits(CR, 3u);
    set_bits(CR, WUTE | WUTIE);
    pulses(20u);
    CHECK(pended(2u));
    take_irq();
    pulses(2u);
    CHECK(rd(SR) == 0u && !pended(2u));
    pulses(18u);
    CHECK(rd(SR) == WUTF && pended(2u));
    pulses(2u);
    CHECK(rd(SR) == 0u && pended(2u));

    /* The same within one tick. */
    take_irq();
    pulses(20u);
    CHECK(rd(SR) == 0u && pended(2u));
    return 0;
}

/* ---- 12. Next event ---- */

static int check_bound(mm_u32 flag)
{
    mm_u64 n = stm32_rtc_cycles_until_event(&g_rtc);
    CHECK(n != STM32_RTC_NO_EVENT && n > 1u);
    stm32_rtc_tick(&g_rtc, n - 1u);
    CHECK((rd(SR) & flag) == 0u);
    CHECK(stm32_rtc_cycles_until_event(&g_rtc) == 1u);
    stm32_rtc_tick(&g_rtc, 1u);
    CHECK((rd(SR) & flag) != 0u);
    CHECK(pended(2u));
    return 0;
}

static int test_bound_exact(void)
{
    static const mm_u32 hz[3] = { 32000000u, 250000000u, 64123457u };
    static const mm_u32 calr[3] = { 0u, 0x1FFu, 0x8000u };
    mm_u32 i, k;

    for (i = 0u; i < 3u; ++i) {
        for (k = 0u; k < 3u; ++k) {
            setup();
            enter_init();
            wr(CALR, calr[k]);
            start_calendar(NOON, SUNDAY, 0u);
            set_cpu_hz(hz[i]);
            stm32_rtc_tick(&g_rtc, 1234567u);
            wr(ALRMAR, 0x80803000u);
            wr(ALRMASSR, (15u << 24) | 77u);
            set_bits(CR, ALRAE | ALRAIE);
            CHECK(check_bound(ALRAF) == 0);
            CHECK(stm32_rtc_cycles_until_event(&g_rtc) == STM32_RTC_NO_EVENT);

            clear_bits(CR, ALRAE | ALRAIE);
            wr(SCR, ALRAF);
            mm_nvic_set_pending(&g_nvic, 2u, MM_FALSE);
            wr(WUTR, 0x1234u);
            set_bits(CR, 2u);
            set_bits(CR, WUTE | WUTIE);
            CHECK(check_bound(WUTF) == 0);

            clear_bits(CR, WUTE);
            wr(SCR, WUTF);
            mm_nvic_set_pending(&g_nvic, 2u, MM_FALSE);
            stm32_rtc_tick(&g_rtc, hz[i]);
            wr(WUTR, (1u << 16) | 59u);
            wr(CR, rd(CR) & ~7u);
            set_bits(CR, 4u);
            set_bits(CR, WUTE);
            CHECK(check_bound(WUTF) == 0);
            CHECK(stm32_rtc_cycles_until_event(&g_rtc) != STM32_RTC_NO_EVENT);
        }
    }
    return 0;
}

static int test_bound_none(void)
{
    mm_u64 n;

    setup();
    start_calendar(NOON, SUNDAY, 0u);
    CHECK(stm32_rtc_cycles_until_event(&g_rtc) == STM32_RTC_NO_EVENT);
    wr(ALRMAR, EVERY_SEC);
    set_bits(CR, ALRAE);
    CHECK(stm32_rtc_cycles_until_event(&g_rtc) == STM32_RTC_NO_EVENT);
    set_bits(CR, ALRAIE);
    CHECK(stm32_rtc_cycles_until_event(&g_rtc) == CPU);
    stm32_rtc_set_clock(&g_rtc, 0u);
    CHECK(stm32_rtc_cycles_until_event(&g_rtc) == STM32_RTC_NO_EVENT);

    /* The day 30 after 30 January 2028 is 30 March, 60 days later. */
    setup();
    start_calendar(NOON, 0x28E130u, 0u);
    set_cpu_hz(250000000u);
    wr(ALRMAR, 0x30120000u);
    set_bits(CR, ALRAE | ALRAIE);
    n = stm32_rtc_cycles_until_event(&g_rtc);
    CHECK(n == (mm_u64)250000000u * 3600u);
    return 0;
}

/* Waiting only for the bound reaches an event some hours away exactly. */
static int test_bound_long_wait(void)
{
    mm_u32 jumps = 0u;

    setup();
    start_calendar(NOON, SUNDAY, 0u);
    set_cpu_hz(250000000u);
    wr(ALRMAR, 0x80200000u);
    set_bits(CR, ALRAE | ALRAIE);
    while (!pended(2u) && jumps < 20u) {
        stm32_rtc_tick(&g_rtc, stm32_rtc_cycles_until_event(&g_rtc));
        jumps++;
    }
    CHECK(jumps <= 9u);
    CHECK(rd(TR) == 0x200000u && rd(SSR) == 255u);
    return 0;
}

/* ---- 13. No drift ---- */

static int run_steps(mm_u64 cpu_hz, mm_u64 step)
{
    mm_u64 total = cpu_hz * 3600u * DRIFT_HOURS;
    mm_u64 left;

    alarm_irq_setup(ALRAFCLR);
    start_calendar(0u, SUNDAY, 0u);
    set_cpu_hz(cpu_hz);
    for (left = total - 1u; left != 0u; left -= step) {
        if (step > left) {
            step = left;
        }
        stm32_rtc_tick(&g_rtc, step);
    }
    CHECK(rd(TR) == (((DRIFT_HOURS - 1u) << 16) | 0x5959u) && rd(SSR) == 0u);
    stm32_rtc_tick(&g_rtc, 1u);
    CHECK(rd(TR) == (DRIFT_HOURS << 16) && rd(SSR) == 255u);
    return 0;
}

static int test_no_drift_steps(void)
{
    CHECK(run_steps(1000u, 1u) == 0);
    CHECK(run_steps(40000u, 64u) == 0);
    CHECK(run_steps(4000000u, 7919u) == 0);
    CHECK(run_steps(250000000u, 1000000000u) == 0);
    return 0;
}

/* 1000 segments of 28.8 s are 8 h. Each change loses less than one CPU cycle. */
static int test_no_drift_clock_changes(void)
{
    static const mm_u32 hz[3] = { 32000000u, 250000000u, 64000000u };
    mm_u32 i;

    setup();
    start_calendar(0u, SUNDAY, 0u);
    for (i = 0u; i < 1000u; ++i) {
        g_cpu_hz = hz[i % 3u];
        if (i == 999u) {
            stm32_rtc_tick(&g_rtc, g_cpu_hz / 10u * 288u - g_cpu_hz / LSE);
            CHECK(rd(TR) == 0x075959u && rd(SSR) == 0u);
            stm32_rtc_tick(&g_rtc, 2u * (g_cpu_hz / LSE));
        } else {
            stm32_rtc_tick(&g_rtc, g_cpu_hz / 10u * 288u);
        }
    }
    CHECK(rd(TR) == 0x080000u && rd(SSR) == 255u);
    return 0;
}

/* ---- 14. Long flushes ---- */

static void busy_setup(void)
{
    setup();
    enter_init();
    wr(CALR, 0x8055u);
    start_calendar(NOON, SUNDAY, 0u);
    wr(ALRMAR, 0x80808030u);
    wr(ALRMASSR, (6u << 24) | 9u);
    wr(ALRMBR, 0x29120000u);
    wr(WUTR, (20u << 16) | 40u);
    set_bits(CR, 4u);
    set_bits(CR, WUTE | ALRAE | ALRAFCLR | ALRBE | ALRBFCLR);
}

static int test_long_flush(void)
{
    static struct stm32_rtc_state one;
    static struct stm32_rtc_state many;
    static mm_u8 a[SAVE_SIZE];
    static mm_u8 b[SAVE_SIZE];
    mm_u64 left;
    mm_u32 i;

    busy_setup();
    CHECK(save_bytes(&g_rtc, a));
    stm32_rtc_power_on(&one, &g_soc);
    stm32_rtc_power_on(&many, &g_soc);
    CHECK(load_bytes(&one, a, SAVE_SIZE));
    CHECK(load_bytes(&many, a, SAVE_SIZE));

    stm32_rtc_advance_seconds(&one, 315360000u);
    for (left = 315360000u; left > 99991u; left -= 99991u) {
        stm32_rtc_advance_seconds(&many, 99991u);
    }
    stm32_rtc_advance_seconds(&many, left);
    CHECK(save_bytes(&one, a) && save_bytes(&many, b));
    CHECK(memcmp(a, b, SAVE_SIZE) == 0);

    /* The same in steps of 1/2 ck_apre, with a check at each stop. */
    stm32_rtc_tick(&one, 0u);
    stm32_rtc_tick(&many, 0u);
    for (i = 1u; i <= 40u; ++i) {
        mm_u32 k;
        stm32_rtc_tick(&one, (mm_u64)i * 97u * 64000u);
        for (k = 0u; k < i * 97u; ++k) {
            stm32_rtc_tick(&many, 64000u);
            if (k % 16u == 0u) {
                (void)save_bytes(&many, b);
            }
        }
        CHECK(save_bytes(&one, a) && save_bytes(&many, b));
        CHECK(memcmp(a, b, SAVE_SIZE) == 0);
    }
    return 0;
}

/* ---- 15. Stopped clock ---- */

static int test_stopped_clock(void)
{
    static mm_u8 a[SAVE_SIZE];
    static mm_u8 b[SAVE_SIZE];

    setup();
    start_calendar(NOON, SUNDAY, 0u);
    clear_bits(CR, BYPSHAD);
    pulses(1000u);
    wr(WUTR, 3u);
    set_bits(CR, WUTE);
    clear_bits(CR, WUTE);
    stm32_rtc_set_clock(&g_rtc, 0u);
    clear_bits(ICSR, RSF);
    wr(SHIFTR, 5u);
    wr(CALR, 5u);
    set_bits(ICSR, INIT);
    CHECK(save_bytes(&g_rtc, a));
    pulses((mm_u64)100u * LSE);
    CHECK((rd(ICSR) & (INIT | INITF | RSF | SHPF | RECALPF | WUTWF)) == (INIT | SHPF | RECALPF));
    CHECK(save_bytes(&g_rtc, b));
    CHECK(memcmp(a, b, SAVE_SIZE) == 0);
    stm32_rtc_set_clock(&g_rtc, LSE);
    pulses(3u * 128u);
    CHECK((rd(ICSR) & (INIT | INITF | RSF | SHPF | RECALPF | WUTWF)) == (INIT | INITF | WUTWF));
    return 0;
}

/* ---- 16. Before init ---- */

static int test_before_init(void)
{
    static const struct mm_rtc_time t = { 2026u, 12u, 31u, 23u, 59u, 50u };
    static struct stm32_rtc_state s;
    static mm_u8 buf[SAVE_SIZE];

    alarm_irq_setup(0u);
    CHECK(save_bytes(&g_rtc, buf));

    stm32_rtc_power_on(&s, &g_soc);
    CHECK(stm32_rtc_cycles_until_event(&s) == STM32_RTC_NO_EVENT);
    CHECK(load_bytes(&s, buf, SAVE_SIZE));
    stm32_rtc_set_clock(&s, LSE);
    stm32_rtc_advance_seconds(&s, 3600u);
    CHECK(s.tr == 0x130000u && s.dr == SUNDAY && s.sr == ALRAF);
    stm32_rtc_set_time(&s, &t);
    CHECK(s.tr == 0x235950u && s.dr == 0x269231u && s.ss == 255u && s.sr == ALRAF);
    stm32_rtc_advance_seconds(&s, 10u);
    CHECK(s.tr == 0u && s.dr == 0x27A101u);
    stm32_rtc_system_reset(&s);
    CHECK(s.tr == 0u && s.dr == 0x27A101u);
    CHECK(stm32_rtc_cycles_until_event(&s) == STM32_RTC_NO_EVENT);

    g_rtc = s;
    attach();
    stm32_rtc_tick(&g_rtc, 1u);
    CHECK(pended(2u));
    CHECK((rd(ICSR) & INITS) != 0u);

    /* A new domain gets the time, but not a clock. */
    setup_stopped();
    stm32_rtc_set_time(&g_rtc, &t);
    pulses((mm_u64)10u * LSE);
    CHECK(rd(TR) == 0x235950u && (rd(ICSR) & INITS) != 0u);
    return 0;
}

static int test_backup_reset(void)
{
    alarm_irq_setup(0u);
    unlock();
    wr(CALR, 1u);
    wr_secure(SECCFGR, SEC);
    pulses(LSE);
    stm32_rtc_backup_reset(&g_rtc);
    stm32_rtc_set_clock(&g_rtc, 0u);
    CHECK(rd(TR) == 0u && rd(DR) == 0x2101u && rd(SSR) == 0u && rd(CR) == 0u);
    CHECK(rd(ICSR) == 7u && rd(PRER) == 0x007F00FFu && rd(CALR) == 0u && rd(SECCFGR) == 0u);
    CHECK(rd(SR) == 0u && rd(ALRMAR) == 0u);
    wr(CALR, 1u);
    CHECK(rd(CALR) == 0u);
    stm32_rtc_set_clock(&g_rtc, LSE);
    pulses(1u);
    CHECK((rd(ICSR) & RSF) != 0u);
    return 0;
}

/* ---- 17. Peek, save and load ---- */

static int test_peek(void)
{
    static mm_u8 a[SAVE_SIZE];
    static mm_u8 b[SAVE_SIZE];
    mm_u8 v[4];
    mm_u32 off;

    shadow_setup();
    wr_secure(SECCFGR, SEC | ALRASEC);
    CHECK(save_bytes(&g_rtc, a));
    for (off = 0u; off < 0x80u; off += 4u) {
        CHECK(mmio_bus_peek(&g_bus, BASE + off, 4u, v) == MMIO_PEEK_OK);
    }
    CHECK(save_bytes(&g_rtc, b));
    CHECK(memcmp(a, b, SAVE_SIZE) == 0);
    CHECK(mmio_bus_peek(&g_bus, BASE + WUTR, 4u, v) == MMIO_PEEK_OK);
    CHECK(v[0] == 0xFFu && v[1] == 0xFFu && v[2] == 0u && v[3] == 0u);
    pulses(LSE);
    CHECK(mmio_bus_peek(&g_bus, BASE + DR, 4u, v) == MMIO_PEEK_OK);
    CHECK(v[0] == 0x02u && v[1] == 0x23u && v[2] == 0x26u && v[3] == 0u);
    g_clock = MM_FALSE;
    CHECK(mmio_bus_peek(&g_bus, BASE + DR, 4u, v) == MMIO_PEEK_OK);
    CHECK(v[0] == 0u && v[1] == 0u);
    return 0;
}

static int test_save_load(void)
{
    static const mm_u32 bad[][2] = {
        /* Index in the saved fields, value */
        { 0u, 0x80u }, { 1u, 0x40u }, { 2u, 0x10000u }, { 3u, 128u }, { 4u, 0x100000u + 0x55u },
        { 5u, 0x10u }, { 5u, INITF }, { 6u, 0x8000u }, { 8u, ADD1H }, { 9u, 0x10u },
        { 10u, 0x10u }, { 11u, 0x200u }, { 12u, 0x8000u }, { 15u, 1u }, { 16u, 1u },
        { 19u, 0x80u }, { 20u, 2u }, { 21u, 0u }, { 21u, 42u }, { 22u, 0u }, { 22u, 17u },
        { 23u, 1u }, { 24u, 3u }, { 25u, 5u }, { 26u, 2u }, { 27u, 130u }, { 28u, 3u },
        { 29u, 385u }, { 30u, 2u }, { 31u, 2u }, { 32u, 2u }, { 33u, 2u }, { 34u, 0x80u },
        { 35u, 0x40u }, { 36u, 4u }, { 37u, 2u }, { 38u, 8000001u }
    };
    static mm_u8 good[SAVE_SIZE];
    static mm_u8 now[SAVE_SIZE];
    static mm_u8 trial[SAVE_SIZE];
    mm_u32 i;

    busy_setup();
    pulses(1234567u);
    CHECK(save_bytes(&g_rtc, good));
    pulses(7654321u);
    CHECK(save_bytes(&g_rtc, now));
    CHECK(memcmp(good, now, SAVE_SIZE) != 0);
    for (i = 0u; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        memcpy(trial, good, SAVE_SIZE);
        put_field(trial, bad[i][0], bad[i][1]);
        CHECK(!load_bytes(&g_rtc, trial, SAVE_SIZE));
    }
    CHECK(!load_bytes(&g_rtc, good, SAVE_SIZE - 1u));
    CHECK(save_bytes(&g_rtc, trial));
    CHECK(memcmp(trial, now, SAVE_SIZE) == 0);
    CHECK(load_bytes(&g_rtc, good, SAVE_SIZE));
    pulses(7654321u);
    CHECK(save_bytes(&g_rtc, trial));
    CHECK(memcmp(trial, now, SAVE_SIZE) == 0);
    return 0;
}

/* ---- Security ---- */

static int test_security_global(void)
{
    static const mm_u32 open[7] = { SECCFGR, PRIVCFGR, TR, DR, SSR, PRER, CALR };
    static const mm_u32 closed[9] = {
        ICSR, WUTR, CR, ALRMAR, ALRMASSR, ALRABINR, SR, SMISR, OR
    };
    mm_u32 i;

    setup();
    g_sec = MM_SECURE;
    start_calendar(NOON, SUNDAY, 0u);
    wr(ALRMAR, EVERY_SEC);
    wr(ALRABINR, 1u);
    wr(OR, 1u);
    wr(CALR, 1u);
    set_bits(CR, ALRAE | ALRAIE);
    pulses(LSE + 1u);
    wr(SECCFGR, SEC);
    g_sec = MM_NONSECURE;
    for (i = 0u; i < 7u; ++i) {
        CHECK(rd(open[i]) == rd_secure(open[i]));
    }
    for (i = 0u; i < 9u; ++i) {
        CHECK(rd(closed[i]) == 0u && rd_secure(closed[i]) != 0u);
    }
    wr(OR, 0u);
    wr(PRIVCFGR, 0xE00Fu);
    wr(SECCFGR, 0u);
    wr(SCR, 0x7Fu);
    CHECK(rd_secure(OR) == 1u && rd_secure(PRIVCFGR) == 0u && rd_secure(SECCFGR) == SEC);
    CHECK(rd_secure(SR) == ALRAF);
    /* A Non-secure key does not move the lock. */
    wr(WPR, 0xFFu);
    pulses(384u);
    wr_secure(CALR, 2u);
    CHECK(rd_secure(CALR) == 2u);
    return 0;
}

static int test_security_read_bits(void)
{
    static const mm_u32 cases[4][3] = {
        /* SECCFGR bit, hidden CR bits, hidden SR bits */
        { ALRASEC, 0x08001180u, 0x41u }, { ALRBSEC, 0x10002200u, 0x02u },
        { WUTSEC, 0x00004407u, 0x04u }, { TSSEC, 0x03008808u, 0x38u }
    };
    static const mm_u32 regs[7][2] = {
        /* Offset, index of the case that blocks it */
        { ALRMAR, 0u }, { ALRMASSR, 0u }, { ALRABINR, 0u },
        { ALRMBR, 1u }, { ALRMBSSR, 1u }, { ALRBBINR, 1u }, { WUTR, 2u }
    };
    mm_u32 i;

    for (i = 0u; i < 4u; ++i) {
        mm_u32 cr, sr, k;
        setup();
        start_calendar(NOON, SUNDAY, 0u);
        wr(ALRMAR, EVERY_SEC);
        wr(ALRMBR, EVERY_SEC);
        wr(WUTR, 0x10000u);
        set_bits(CR, 0x07000007u);
        set_bits(CR, 0x1B00FF88u);
        pulses((mm_u64)65537u * LSE);
        wr_secure(SECCFGR, cases[i][0]);
        cr = rd_secure(CR);
        CHECK((cr & 0x1B00FF8Fu) == 0x1B00FF8Fu);
        CHECK(rd(CR) == (cr & ~cases[i][1]));
        CHECK(rd(SR) == (rd_secure(SR) & ~cases[i][2]));
        CHECK(rd(SMISR) == 0u);
        CHECK((rd(ALRMAR) == 0u) == (i == 0u));
        CHECK((rd(ALRMBR) == 0u) == (i == 1u));
        CHECK((rd(WUTR) == 0u) == (i == 2u));
        wr(CR, 0u);
        /* WUCKSEL is locked while WUTE = 1. */
        CHECK(rd_secure(CR) == (cr & (cases[i][1] | 7u)));
        wr_secure(CR, cr & ~(ALRAFCLR | ALRBFCLR | ALRAE | ALRBE | WUTE));
        /* WUTWF comes after PREDIV_A + 2 pulses. */
        pulses(129u);
        for (k = 0u; k < 7u; ++k) {
            mm_u32 old = rd_secure(regs[k][0]);
            mm_u32 v = old ^ 0x01000001u;
            wr(regs[k][0], v);
            CHECK(rd_secure(regs[k][0]) == (regs[k][1] == i ? old : v));
        }
        sr = rd_secure(SR);
        CHECK(sr == (ALRAF | ALRBF | WUTF));
        wr(SCR, 0x7Fu);
        CHECK(rd_secure(SR) == (sr & cases[i][2]));
    }
    return 0;
}

static int test_security_write_bits(void)
{
    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr_secure(SECCFGR, INITSEC);
    wr(WPR, 0xFFu);
    wr(CALR, 3u);
    CHECK(rd(CALR) == 0u);
    set_bits(ICSR, INIT);
    CHECK((rd(ICSR) & INIT) == 0u);
    /* The initialisation group is still open for Secure code. */
    wr_secure(ICSR, rd_secure(ICSR) | INIT);
    pulses(2u);
    wr(TR, 0u);
    wr(DR, 0x2101u);
    wr(PRER, 0u);
    wr(ICSR, 0x1F00u);
    set_bits(CR, FMT | BKP);
    CHECK(rd(TR) == NOON && rd(DR) == SUNDAY && rd(PRER) == 0x007F00FFu);
    CHECK((rd(ICSR) & (INITF | 0x1F00u)) == INITF);
    CHECK((rd(CR) & (FMT | BKP)) == BKP);
    wr(PRIVCFGR, 0xE00Fu);
    CHECK(rd(PRIVCFGR) == (0xE00Fu & ~INITSEC));

    setup();
    start_calendar(NOON, SUNDAY, 0u);
    wr_secure(SECCFGR, CALSEC);
    wr(CALR, 3u);
    wr(SHIFTR, 3u);
    set_bits(CR, ADD1H | BKP);
    CHECK(rd(CALR) == 0u && (rd(ICSR) & SHPF) == 0u);
    CHECK((rd(CR) & BKP) != 0u);
    pulses(LSE);
    CHECK(rd(TR) == NOON + 1u);
    set_bits(ICSR, INIT);
    CHECK((rd(ICSR) & INIT) != 0u);
    return 0;
}

int main(void)
{
    struct {
        const char *name;
        int (*fn)(void);
    } tests[] = {
        { "reset_values", test_reset_values },
        { "masks", test_masks },
        { "access_width", test_access_width },
        { "gates", test_gates },
        { "rollover", test_rollover },
        { "long_jump", test_long_jump },
        { "prescalers", test_prescalers },
        { "wpr", test_wpr },
        { "wpr_free", test_wpr_free },
        { "init_mode", test_init_mode },
        { "reset_in_init", test_reset_in_init },
        { "shadow_locks", test_shadow_locks },
        { "shadow_releases", test_shadow_releases },
        { "shadow_after_reset", test_shadow_after_reset },
        { "hour_adjust", test_hour_adjust },
        { "shift", test_shift },
        { "calibration", test_calibration },
        { "recalpf", test_recalpf },
        { "alarm_matches", test_alarm_matches },
        { "alarm_date_gap", test_alarm_date_gap },
        { "alarm_registers", test_alarm_registers },
        { "alarm_auto_clear", test_alarm_auto_clear },
        { "alarm_after_hour_adjust", test_alarm_after_hour_adjust },
        { "wut_periods", test_wut_periods },
        { "wut_write_flag", test_wut_write_flag },
        { "wut_auto_clear", test_wut_auto_clear },
        { "wut_runs_over_reset_and_init", test_wut_runs_over_reset_and_init },
        { "irq_routing", test_irq_routing },
        { "irq_level", test_irq_level },
        { "irq_auto_clear", test_irq_auto_clear },
        { "irq_event_in_handler", test_irq_event_in_handler },
        { "bound_exact", test_bound_exact },
        { "bound_none", test_bound_none },
        { "bound_long_wait", test_bound_long_wait },
        { "no_drift_steps", test_no_drift_steps },
        { "no_drift_clock_changes", test_no_drift_clock_changes },
        { "long_flush", test_long_flush },
        { "stopped_clock", test_stopped_clock },
        { "before_init", test_before_init },
        { "backup_reset", test_backup_reset },
        { "peek", test_peek },
        { "save_load", test_save_load },
        { "security_global", test_security_global },
        { "security_read_bits", test_security_read_bits },
        { "security_write_bits", test_security_write_bits }
    };
    size_t i;
    int failures = 0;

    for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        int rc = tests[i].fn();
        printf("%-45s %s\n", tests[i].name, rc == 0 ? "PASS" : "FAIL");
        if (rc != 0) failures++;
    }
    return (failures == 0) ? 0 : 1;
}
