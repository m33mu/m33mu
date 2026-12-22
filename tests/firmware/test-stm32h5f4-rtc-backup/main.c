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

/* RTC and backup domain over four runs, see docs/rtc-backup.md. BKP0R holds the
 * stage. Run n passes with BKPT 0x70 + n, so a run that finds the wrong stage
 * fails; the breakpoint code of a failure is the number of the failed STEP. */

#include <stdint.h>
#include "signal_test.h"

#ifndef BKPSRAM_SIZE
#define BKPSRAM_SIZE    0x1000u
#endif

#define REG8(addr)      (*(volatile uint8_t *)(addr))

#define POLL_MAX        2000000u

#define SCB_AIRCR           REG32(0xE000ED0Cu)
#define SCB_AIRCR_SYSRESET  0x05FA0004u

#define RCC_S_BASE      0x54020C00u
#define RCC_AHB1ENR     REG32(RCC_S_BASE + 0x88u)
#define RCC_APB3ENR     REG32(RCC_S_BASE + 0xA8u)
#define RCC_BDCR_ADDR   (RCC_S_BASE + 0xF0u)
#define RCC_BDCR        REG32(RCC_BDCR_ADDR)
#define AHB1ENR_GTZC1EN     (1u << 24)
#define AHB1ENR_BKPRAMEN    (1u << 28)
#define APB3ENR_RTCAPBEN    (1u << 21)
#define BDCR_LSEON      (1u << 0)
#define BDCR_LSERDY     (1u << 1)
#define BDCR_RTCSEL     (3u << 8)
#define BDCR_RTCSEL_LSE (1u << 8)
#define BDCR_RTCEN      (1u << 15)
#define BDCR_VSWRST     (1u << 16)
#define BDCR_CLOCK      (BDCR_LSEON | BDCR_LSERDY | BDCR_RTCSEL | BDCR_RTCEN)
#define BDCR_CLOCK_LSE  (BDCR_LSEON | BDCR_LSERDY | BDCR_RTCSEL_LSE | BDCR_RTCEN)

#define PWR_S_BASE      0x54020800u
#define PWR_BDCR        REG32(PWR_S_BASE + 0x20u)
#define PWR_DBPCR       REG32(PWR_S_BASE + 0x24u)
#define PWR_BDSR_ADDR   (PWR_S_BASE + 0x28u)
#define PWR_BDCR_BREN   (1u << 0)
#define PWR_DBPCR_DBP   (1u << 0)
#define PWR_BDSR_BRRDY  (1u << 16)

#define RTC_S_BASE      0x54007800u
#define RTC_NS_BASE     0x44007800u
#define RTC_TR          REG32(RTC_S_BASE + 0x00u)
#define RTC_DR          REG32(RTC_S_BASE + 0x04u)
#define RTC_SSR         REG32(RTC_S_BASE + 0x08u)
#define RTC_ICSR_ADDR   (RTC_S_BASE + 0x0Cu)
#define RTC_ICSR        REG32(RTC_ICSR_ADDR)
#define RTC_WUTR        REG32(RTC_S_BASE + 0x14u)
#define RTC_CR          REG32(RTC_S_BASE + 0x18u)
#define RTC_SECCFGR     REG32(RTC_S_BASE + 0x20u)
#define RTC_WPR         REG32(RTC_S_BASE + 0x24u)
#define RTC_ALRMAR      REG32(RTC_S_BASE + 0x40u)
#define RTC_ALRMASSR    REG32(RTC_S_BASE + 0x44u)
#define RTC_ALRMBR      REG32(RTC_S_BASE + 0x48u)
#define RTC_ALRMBSSR    REG32(RTC_S_BASE + 0x4Cu)
#define RTC_SR          REG32(RTC_S_BASE + 0x50u)
#define RTC_MISR        REG32(RTC_S_BASE + 0x54u)
#define RTC_SMISR       REG32(RTC_S_BASE + 0x58u)
#define RTC_SCR         REG32(RTC_S_BASE + 0x5Cu)
#define RTC_IRQN        2
#define RTC_S_IRQN      3

#define ICSR_WUTWF      (1u << 2)
#define ICSR_INITS      (1u << 4)
#define ICSR_RSF        (1u << 5)
#define ICSR_INITF      (1u << 6)
#define ICSR_INIT       (1u << 7)
#define CR_WUCKSEL      7u
#define CR_WUCKSEL_SPRE 4u
#define CR_FMT          (1u << 6)
#define CR_ALRAE        (1u << 8)
#define CR_ALRBE        (1u << 9)
#define CR_WUTE         (1u << 10)
#define CR_ALRAIE       (1u << 12)
#define CR_WUTIE        (1u << 14)
#define ALRM_MSK4       (1u << 31)
#define FLAG_ALRA       (1u << 0)
#define FLAG_ALRB       (1u << 1)
#define FLAG_WUT        (1u << 2)
#define RTC_SEC         (1u << 15)

#define TAMP_SECCFGR    REG32(0x54007C20u)
#define BKP_NS_ADDR(n)  (0x44007D00u + 4u * (n))
#define BKPR(n)         REG32(0x54007D00u + 4u * (n))
#define BKP_COUNT       32u
#define BKP_STAGE       BKPR(0u)
#define BKP_LAST        BKPR(31u)       /* second of the day when the stage ended */
/* TAMPSEC; BKP0R in zone 1, all others in zone 2. */
#define TAMP_SEC        ((1u << 31) | (32u << 16) | 1u)

#define SRAM_S          0x50036400u
#define SRAM_NS         0x40036400u

#define DR_RESET        0x00002101u
#define DR_START        0x0026E301u     /* Sunday 2026-03-01 */
#define DAY_START       1u
#define TR_START        0x00120000u
#define TR_ALARM        0x00120002u
#define NOON            43200u
#define HOUR            3600u
#define BAD_TIME        0xFFFFFFFFu

#define SAU_CTRL        REG32(0xE000EDD0u)
#define SAU_RNR         REG32(0xE000EDD8u)
#define SAU_RBAR        REG32(0xE000EDDCu)
#define SAU_RLAR        REG32(0xE000EDE0u)

#define MPCWM4_ACFGR    REG32(0x50032470u)
#define MPCWM4_AR       REG32(0x50032474u)
#define MPCWM_OPEN      1u              /* SREN, SEC = 0 */
#define MPCWM_1KB       (32u << 16)     /* from 0, in 32-byte units */

/* 512 bytes of SRAM1 for the Non-secure code, clear of .bss and the stack. */
#define NS_CODE_OFFSET  0x10000u
#define NS_CODE_S       (0x30000000u + NS_CODE_OFFSET)
#define NS_CODE_NS      (0x20000000u + NS_CODE_OFFSET)
#define NS_CODE_SECCFGR REG32(0x50032D00u + 4u * (NS_CODE_OFFSET / 0x4000u))

/* The code must be a literal: BKPT takes an immediate. */
#define STOP(code)                              \
    do {                                        \
        __asm volatile("bkpt #" #code);         \
        while (1) {                             \
            __asm volatile("wfi");              \
        }                                       \
    } while (0)

#define STEP(code, ok)                          \
    do {                                        \
        if (!(ok)) {                            \
            STOP(code);                         \
        }                                       \
    } while (0)

static volatile uint32_t g_ns_count;
static volatile uint32_t g_ns_flags;
static volatile uint32_t g_s_count;
static volatile uint32_t g_s_flags;

void RTC_Handler(void)
{
    uint32_t flags = RTC_MISR;

    RTC_SCR = flags;
    (void)RTC_SR;
    g_ns_flags |= flags;
    g_ns_count++;
}

void RTC_S_Handler(void)
{
    uint32_t flags = RTC_SMISR;

    RTC_SCR = flags;
    (void)RTC_SR;
    g_s_flags |= flags;
    g_s_count++;
}

static int wait_reg(uint32_t addr, uint32_t mask, uint32_t value)
{
    uint32_t n;

    for (n = 0; (REG32(addr) & mask) != value; ++n) {
        if (n > POLL_MAX) return 0;
    }
    return 1;
}

static uint32_t pattern(uint32_t index)
{
    return (index + 1u) * 0x9E3779B1u;
}

static void data_fill(void)
{
    uint32_t i;

    for (i = 1u; i < BKP_COUNT - 1u; ++i) {
        BKPR(i) = pattern(i);
    }
    for (i = 0; i < BKPSRAM_SIZE / 4u; ++i) {
        REG32(SRAM_S + 4u * i) = pattern(i);
    }
}

static int data_kept(void)
{
    uint32_t i;

    for (i = 1u; i < BKP_COUNT - 1u; ++i) {
        if (BKPR(i) != pattern(i)) return 0;
    }
    for (i = 0; i < BKPSRAM_SIZE / 4u; ++i) {
        if (REG32(SRAM_S + 4u * i) != pattern(i)) return 0;
    }
    return REG8(SRAM_S + 5u) == (uint8_t)(pattern(1u) >> 8);
}

static int bkp_is_zero(void)
{
    uint32_t i;

    for (i = 0; i < BKP_COUNT; ++i) {
        if (BKPR(i) != 0u) return 0;
    }
    return 1;
}

static int sram_is_zero(void)
{
    uint32_t i;

    for (i = 0; i < BKPSRAM_SIZE / 4u; ++i) {
        if (REG32(SRAM_S + 4u * i) != 0u) return 0;
    }
    return 1;
}

static uint32_t from_bcd(uint32_t v)
{
    return (v >> 4) * 10u + (v & 0xFu);
}

static uint32_t day_seconds(uint32_t tr)
{
    return from_bcd((tr >> 16) & 0x3Fu) * HOUR + from_bcd((tr >> 8) & 0x7Fu) * 60u +
           from_bcd(tr & 0x7Fu);
}

/* All four runs stay on the start date. */
static uint32_t rtc_now(void)
{
    uint32_t tr = RTC_TR;

    return RTC_DR == DR_START ? day_seconds(tr) : BAD_TIME;
}

static int elapsed(uint32_t since, uint32_t seconds)
{
    uint32_t now = rtc_now();

    return now != BAD_TIME && now >= since + seconds && now <= since + seconds + 1u;
}

static int rtc_runs(void)
{
    uint32_t start = RTC_SSR;
    uint32_t n;

    for (n = 0; RTC_SSR == start; ++n) {
        if (n > POLL_MAX) return 0;
    }
    (void)RTC_DR;                       /* ends the shadow lock */
    return 1;
}

static int backup_unlock(void)
{
    PWR_DBPCR |= PWR_DBPCR_DBP;
    return (PWR_DBPCR & PWR_DBPCR_DBP) != 0u;
}

/* HAL_RCC_OscConfig, then __HAL_RCC_RTC_CONFIG and __HAL_RCC_RTC_ENABLE */
static int rtc_clock_start(void)
{
    RCC_BDCR |= BDCR_LSEON;
    if (!wait_reg(RCC_BDCR_ADDR, BDCR_LSERDY, BDCR_LSERDY)) return 0;
    RCC_BDCR &= ~BDCR_RTCSEL;
    RCC_BDCR |= BDCR_RTCSEL_LSE;
    RCC_BDCR |= BDCR_RTCEN;
    return (RCC_BDCR & BDCR_CLOCK) == BDCR_CLOCK_LSE;
}

static int rtc_init_enter(void)
{
    RTC_WPR = 0xCAu;
    RTC_WPR = 0x53u;
    RTC_ICSR |= ICSR_INIT;
    return wait_reg(RTC_ICSR_ADDR, ICSR_INITF, ICSR_INITF);
}

static int rtc_init_exit(void)
{
    int ok;

    RTC_ICSR &= ~ICSR_INIT;
    RTC_ICSR &= ~ICSR_RSF;
    ok = wait_reg(RTC_ICSR_ADDR, ICSR_RSF, ICSR_RSF);
    RTC_WPR = 0xFFu;
    return ok;
}

static int rtc_set_start(void)
{
    if (!rtc_init_enter()) return 0;
    RTC_TR = TR_START;
    RTC_DR = DR_START;
    RTC_CR &= ~CR_FMT;
    return rtc_init_exit();
}

/* The RTC is Non-secure here, so the alarm comes on IRQ 2. */
static int alarm_a_after_two_seconds(void)
{
    RTC_CR &= ~(CR_ALRAE | CR_ALRAIE);
    RTC_ALRMAR = ALRM_MSK4 | TR_ALARM;
    RTC_ALRMASSR = 0u;
    RTC_SCR = FLAG_ALRA;
    RTC_CR |= CR_ALRAE | CR_ALRAIE;
    while (g_ns_count == 0u) {
        __asm volatile("wfi");
    }
    RTC_CR &= ~(CR_ALRAE | CR_ALRAIE);
    return g_ns_count == 1u && g_ns_flags == FLAG_ALRA && g_s_count == 0u &&
           rtc_now() == NOON + 2u;
}

static void alarm_b_in_one_hour(void)
{
    RTC_CR &= ~CR_ALRBE;
    RTC_ALRMBR = (DAY_START << 24) | (RTC_TR + 0x00010000u);
    (void)RTC_DR;
    RTC_ALRMBSSR = 0u;
    RTC_SCR = FLAG_ALRB;
    RTC_CR |= CR_ALRBE;
}

static int hourly_wakeups(uint32_t count)
{
    uint32_t start = rtc_now();

    RTC_CR &= ~(CR_WUTE | CR_WUTIE);
    if (!wait_reg(RTC_ICSR_ADDR, ICSR_WUTWF, ICSR_WUTWF)) return 0;
    RTC_WUTR = HOUR - 1u;
    RTC_CR = (RTC_CR & ~CR_WUCKSEL) | CR_WUCKSEL_SPRE;
    RTC_SCR = FLAG_WUT;
    RTC_CR |= CR_WUTE | CR_WUTIE;
    while (g_s_count < count) {
        __asm volatile("wfi");
    }
    RTC_CR &= ~(CR_WUTE | CR_WUTIE);
    /* The first period may be short by a part of a second. */
    return g_s_count == count && g_s_flags == FLAG_WUT && g_ns_count == 0u &&
           elapsed(start, count * HOUR);
}

static void sau_region(uint32_t index, uint32_t base, uint32_t size)
{
    SAU_RNR = index;
    SAU_RBAR = base;
    SAU_RLAR = (base + size - 0x20u) | 1u;
}

static void sau_enable(uint32_t on)
{
    SAU_CTRL = on;
    __asm volatile("dsb\n isb");
}

/* ldr r0, [r0]; bx lr, then str r1, [r0]; bx lr. */
static void ns_code_install(void)
{
    RCC_AHB1ENR |= AHB1ENR_GTZC1EN;
    (void)RCC_AHB1ENR;
    REG32(NS_CODE_S) = 0x47706800u;
    REG32(NS_CODE_S + 4u) = 0x47706001u;
    __asm volatile("dsb");
    NS_CODE_SECCFGR &= ~1u;
    sau_region(0u, NS_CODE_NS, 0x200u);
    sau_region(1u, RTC_NS_BASE, 0x800u);    /* RTC and TAMP */
    sau_region(2u, SRAM_NS, BKPSRAM_SIZE);
}

/* Interrupts stay masked: there is no Non-secure stack. */
static uint32_t ns_call(uint32_t entry, uint32_t addr, uint32_t value)
{
    register uint32_t r0 __asm("r0") = addr;
    register uint32_t r1 __asm("r1") = value;
    register uint32_t r3 __asm("r3") = entry;

    sau_enable(1u);
    __asm volatile("cpsid i\n blxns r3\n cpsie i"
                   : "+r"(r0), "+r"(r1), "+r"(r3) : : "r2", "r12", "lr", "cc", "memory");
    __asm volatile("dsb");
    sau_enable(0u);
    return r0;
}

static uint32_t ns_load(uint32_t addr)
{
    return ns_call(NS_CODE_NS, addr, 0u);
}

static void ns_store(uint32_t addr, uint32_t value)
{
    (void)ns_call(NS_CODE_NS + 4u, addr, value);
}

static void nonsecure_part(void)
{
    uint32_t tr;
    uint32_t now;

    ns_code_install();

    now = rtc_now();
    tr = ns_load(RTC_NS_BASE);
    (void)RTC_DR;
    STEP(0x30, day_seconds(tr) - now <= 1u);

    /* Initialisation mode is open, so only the security can stop the write. */
    STEP(0x31, rtc_init_enter());
    tr = RTC_TR;
    ns_store(RTC_NS_BASE, 0x00010203u);
    STEP(0x32, RTC_TR == tr);
    STEP(0x33, rtc_init_exit());

    STEP(0x34, ns_load(BKP_NS_ADDR(0u)) == 0u);
    STEP(0x35, ns_load(BKP_NS_ADDR(1u)) == pattern(1u));
    ns_store(BKP_NS_ADDR(1u), 0x55667788u);
    STEP(0x36, BKPR(1u) == pattern(1u));

    STEP(0x37, ns_load(SRAM_NS) == 0u);
    ns_store(SRAM_NS, 0x55667788u);
    STEP(0x38, REG32(SRAM_S) == pattern(0u));

    MPCWM4_AR = MPCWM_1KB;
    MPCWM4_ACFGR = MPCWM_OPEN;
    __asm volatile("dsb");
    STEP(0x39, ns_load(SRAM_NS) == pattern(0u));
    STEP(0x3a, ns_load(SRAM_NS + 0x400u) == 0u);
    ns_store(SRAM_NS, 0x55667788u);
    MPCWM4_ACFGR = 0u;
    __asm volatile("dsb");
    STEP(0x3b, REG32(SRAM_S) == 0x55667788u);
    REG32(SRAM_S) = pattern(0u);
}

static void stage_end(uint32_t next)
{
    uint32_t now = rtc_now();

    STEP(0x08, now != BAD_TIME);
    BKP_LAST = now;
    BKP_STAGE = next;
    __asm volatile("dsb");
}

static void first_start(void)
{
    STEP(0x10, RTC_DR == DR_RESET && (RCC_BDCR & BDCR_CLOCK) == 0u);
    STEP(0x11, bkp_is_zero());
    STEP(0x12, backup_unlock());
    STEP(0x13, rtc_clock_start());
    STEP(0x14, rtc_set_start());
    STEP(0x15, (RTC_ICSR & ICSR_INITS) != 0u);

    PWR_BDCR |= PWR_BDCR_BREN;
    STEP(0x16, wait_reg(PWR_BDSR_ADDR, PWR_BDSR_BRRDY, PWR_BDSR_BRRDY));
    data_fill();
    STEP(0x17, data_kept());
    STEP(0x18, alarm_a_after_two_seconds());

    TAMP_SECCFGR = TAMP_SEC;
    RTC_SECCFGR = RTC_SEC;
    stage_end(1u);
    SCB_AIRCR = SCB_AIRCR_SYSRESET;
    while (1) {
    }
}

static void after_system_reset(void)
{
    STEP(0x20, (PWR_DBPCR & PWR_DBPCR_DBP) == 0u);
    BKPR(1u) = 0u;
    REG32(SRAM_S) = 0u;
    RCC_BDCR &= ~BDCR_RTCEN;
    STEP(0x21, (RCC_BDCR & BDCR_CLOCK) == BDCR_CLOCK_LSE);
    STEP(0x22, data_kept());
    STEP(0x23, RTC_SECCFGR == RTC_SEC && TAMP_SECCFGR == TAMP_SEC);
    STEP(0x24, wait_reg(RTC_ICSR_ADDR, ICSR_RSF, ICSR_RSF));
    STEP(0x25, elapsed(BKP_LAST, 0u) && rtc_runs());

    STEP(0x26, backup_unlock());
    alarm_b_in_one_hour();
    stage_end(2u);
    STOP(0x71);
}

static void after_one_hour_off(void)
{
    STEP(0x28, (RTC_ICSR & ICSR_INITS) != 0u);
    STEP(0x29, (RCC_BDCR & BDCR_CLOCK) == BDCR_CLOCK_LSE);
    STEP(0x2a, wait_reg(RTC_ICSR_ADDR, ICSR_RSF, ICSR_RSF));
    STEP(0x2b, elapsed(BKP_LAST, HOUR));
    STEP(0x2c, (RTC_SR & FLAG_ALRB) != 0u);
    STEP(0x2d, data_kept());

    STEP(0x2e, backup_unlock());
    RTC_CR &= ~CR_ALRBE;
    RTC_SCR = FLAG_ALRB;
    STEP(0x2f, hourly_wakeups(8u));
    nonsecure_part();
    stage_end(3u);
    STOP(0x72);
}

static void after_no_time_off(void)
{
    STEP(0x40, wait_reg(RTC_ICSR_ADDR, ICSR_RSF, ICSR_RSF));
    STEP(0x41, elapsed(BKP_LAST, 0u));
    STEP(0x42, data_kept());

    STEP(0x43, backup_unlock());
    RCC_BDCR |= BDCR_VSWRST;
    STEP(0x44, (RCC_BDCR & BDCR_VSWRST) != 0u);
    RCC_BDCR &= ~BDCR_VSWRST;
    STEP(0x45, (RCC_BDCR & (BDCR_CLOCK | BDCR_VSWRST)) == 0u);
    STEP(0x46, (RTC_ICSR & ICSR_INITS) == 0u && RTC_DR == DR_RESET);
    STEP(0x47, RTC_SECCFGR == 0u && TAMP_SECCFGR == 0u);
    STEP(0x48, bkp_is_zero());
    STEP(0x49, sram_is_zero());
    STEP(0x4a, (PWR_BDCR & PWR_BDCR_BREN) == 0u);
    STEP(0x4b, (PWR_DBPCR & PWR_DBPCR_DBP) != 0u);
    STOP(0x73);
}

static void preset_time(void)
{
    STEP(0x50, backup_unlock());
    STEP(0x51, rtc_clock_start());
    STEP(0x52, wait_reg(RTC_ICSR_ADDR, ICSR_RSF, ICSR_RSF));
    STEP(0x53, elapsed(NOON, 0u));
    STEP(0x54, alarm_a_after_two_seconds());
    STOP(0x74);
}

void Reset_Handler(void)
{
    crt_init();
    RCC_AHB1ENR |= AHB1ENR_BKPRAMEN;
    RCC_APB3ENR |= APB3ENR_RTCAPBEN;
    (void)RCC_APB3ENR;
    nvic_enable_irq(RTC_IRQN);
    nvic_enable_irq(RTC_S_IRQN);
    enable_irqs();

    switch (BKP_STAGE) {
        case 0u:
            if ((RTC_ICSR & ICSR_INITS) == 0u) {
                first_start();
            }
            preset_time();
            break;
        case 1u:
            after_system_reset();
            break;
        case 2u:
            after_one_hour_off();
            break;
        case 3u:
            after_no_time_off();
            break;
        default:
            break;
    }
    test_fail();
}
