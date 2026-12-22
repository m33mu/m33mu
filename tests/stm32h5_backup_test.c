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

/* The H5 backup domain on the memory map of each part. */

#include <stdio.h>
#include <string.h>
#include "m33mu/backup.h"
#include "m33mu/execution_state.h"
#include "m33mu/memmap.h"
#include "m33mu/nvic.h"
#include "m33mu/snapshot.h"
#include "m33mu/target.h"
#include "m33mu/target_hal.h"
#include "m33mu/timer.h"

#define NS_ALIAS      0x10000000u               /* subtract from a Secure address */
#define RCC(o)        (0x54020C00u + (o))
#define PWR(o)        (0x54020800u + (o))
#define RTC(o)        (0x54007800u + (o))
#define TAMP(o)       (0x54007C00u + (o))
#define BKP(n)        (0x54007D00u + 4u * (n))
#define SRAM          0x50036400u
#define MPCBB1_SEC0   0x50032D00u
#define MPCWM4_CFG    0x50032470u
#define MPCWM4_AR     0x50032474u
#define IWDG_KR       0x50003000u
#define TIM2(o)       (0x40000000u + (o))

#define RCC_CR        RCC(0x00u)
#define RCC_CFGR1     RCC(0x1Cu)
#define RCC_AHB1ENR   RCC(0x88u)
#define RCC_APB1LENR  RCC(0x9Cu)
#define RCC_APB3ENR   RCC(0xA8u)
#define RCC_APB3LPENR RCC(0xD0u)
#define RCC_BDCR      RCC(0xF0u)
#define RCC_SECCFGR   RCC(0x110u)
#define PWR_BDCR      PWR(0x20u)
#define PWR_DBPCR     PWR(0x24u)
#define PWR_BDSR      PWR(0x28u)
#define PWR_SECCFGR   PWR(0x100u)

#define HSEON         (1u << 16)
#define RTCPRE(n)     ((mm_u32)(n) << 8)
#define RTCPRE_MASK   RTCPRE(0x3Fu)
#define BKPRAMEN      (1u << 28)
#define RTCAPB        (1u << 21)
#define LSEON         (1u << 0)
#define LSERDY        (1u << 1)
#define LSEBYP        (1u << 2)
#define LSEDRV        (3u << 3)
#define LSECSSON      (1u << 5)
#define LSEEXT        (1u << 7)
#define SEL_LSE       (1u << 8)
#define SEL_LSI       (2u << 8)
#define SEL_HSE       (3u << 8)
#define RTCEN         (1u << 15)
#define VSWRST        (1u << 16)
#define LSCOEN        (1u << 24)
#define LSCOSEL       (1u << 25)
#define LSION         (1u << 26)
#define LSIRDY        (1u << 27)
#define BREN          (1u << 0)
#define MONEN         (1u << 1)
#define VBE           (1u << 8)
#define VBRS          (1u << 9)

#define RTC_TR        RTC(0x00u)
#define RTC_DR        RTC(0x04u)
#define RTC_SSR       RTC(0x08u)
#define RTC_ICSR      RTC(0x0Cu)
#define RTC_PRER      RTC(0x10u)
#define RTC_WUTR      RTC(0x14u)
#define RTC_CR        RTC(0x18u)
#define RTC_SECCFGR   RTC(0x20u)
#define RTC_WPR       RTC(0x24u)
#define RTC_ALRMAR    RTC(0x40u)
#define RTC_ALRMASSR  RTC(0x44u)
#define RTC_SR        RTC(0x50u)
#define RTC_SCR       RTC(0x5Cu)
#define WUTWF         (1u << 2)
#define INITS         (1u << 4)
#define RSF           (1u << 5)
#define INITF         (1u << 6)
#define INIT          (1u << 7)
#define ALRAE         (1u << 8)
#define WUTE          (1u << 10)
#define ALRAIE        (1u << 12)
#define WUTIE         (1u << 14)
#define TAMP_CR2      TAMP(0x04u)
#define TAMP_SECCFGR  TAMP(0x20u)
#define TAMP_RPCFGR   TAMP(0x54u)

#define RTC_IRQ       2u
#define NO_EVENT      ((mm_u64)-1)
/* Sunday 1 March 2026, 12:00:00. */
#define NOON          0x120000u
#define SUNDAY        0x26E301u

#define CHECK(c) \
    do { \
        if (!(c)) { \
            printf("  line %d: %s\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

struct part {
    const char *name;
    mm_u32 sram_size;
    mm_u32 bdcr_reset;
    mm_u32 bdcr_free;           /* stored bits that DBP does not protect */
};

static const struct part g_parts[] = {
    { "stm32h563", 0x1000u, 0u, LSCOEN | LSCOSEL | LSION },
    { "stm32h533", 0x800u, 0u, LSCOEN | LSCOSEL | LSION },
    { "stm32h5f4", 0x1000u, 0x88u, LSION }
};

static const struct mm_rtc_time g_noon = { 2026u, 3u, 1u, 12u, 0u, 0u };

static struct mm_execution_state g_st;
static const struct part *g_part;
static const struct mm_target_backup_ops *g_ops;
static enum mm_sec_state g_sec;
static mm_bool g_sau_ns;                /* the SAU makes 0x4xxxxxxx Non-secure */
static mm_u8 g_payload[MM_BACKUP_PAYLOAD_MAX];

static enum mm_sec_state bus_attr(void *opaque, mm_u32 addr)
{
    (void)opaque;
    return (g_sau_ns && addr >= 0x40000000u && addr < 0x50000000u) ? MM_NONSECURE : MM_SECURE;
}

/* ---- Bring-up ---- */

/* The order of src/main.c, without the devices that the domain does not use. */
static mm_bool system_reset(void)
{
    g_sec = MM_SECURE;
    g_sau_ns = MM_FALSE;
    mm_execution_state_init_memory_map(&g_st);
    mmio_bus_enable_step_hooks(&g_st.map.mmio);
    mm_execution_state_reset_soc(&g_st);
    if (!mm_execution_state_configure_memory(&g_st) ||
        !mm_execution_state_register_target_mmio(&g_st) ||
        !mm_execution_state_bind_target_flash(&g_st, g_st.storage.flash,
                                              g_st.target.flash_size_s, 0)) {
        return MM_FALSE;
    }
    mm_memmap_set_bus_attr(&g_st.map, bus_attr, 0);
    mm_timer_init(&g_st.target, &g_st.map.mmio, &g_st.cores[0].nvic);
    mm_nvic_init(&g_st.cores[0].nvic);
    mm_nvic_set_lines(&g_st.cores[0].nvic, g_st.target.irq_lines);
    return MM_TRUE;
}

static mm_bool power_on(void)
{
    g_ops->power_on();
    return system_reset();
}

static mm_bool open_part(const struct part *p)
{
    g_part = p;
    if (!mm_execution_state_init(&g_st) || !mm_execution_state_select_target(&g_st, p->name) ||
        !mm_execution_state_allocate_storage(&g_st)) {
        return MM_FALSE;
    }
    g_ops = g_st.target.backup;
    return g_ops != 0 ? MM_TRUE : MM_FALSE;
}

/* ---- Accesses ---- */

static void wr(mm_u32 addr, mm_u32 v)
{
    (void)mm_memmap_write(&g_st.map, g_sec, addr, 4u, v);
}

static mm_u32 rd(mm_u32 addr)
{
    mm_u32 v = 0xDEADBEEFu;
    if (!mm_memmap_read(&g_st.map, g_sec, addr, 4u, &v)) {
        return 0xDEADBEEFu;
    }
    return v;
}

static void set_bits(mm_u32 addr, mm_u32 bits)
{
    wr(addr, rd(addr) | bits);
}

static void clear_bits(mm_u32 addr, mm_u32 bits)
{
    wr(addr, rd(addr) & ~bits);
}

static mm_u32 ns_rd(mm_u32 secure_addr)
{
    mm_u32 v;
    g_sec = MM_NONSECURE;
    v = rd(secure_addr - NS_ALIAS);
    g_sec = MM_SECURE;
    return v;
}

static void ns_wr(mm_u32 secure_addr, mm_u32 v)
{
    g_sec = MM_NONSECURE;
    wr(secure_addr - NS_ALIAS, v);
    g_sec = MM_SECURE;
}

static mm_u64 cpu_hz(void)
{
    return mm_target_cpu_hz(&g_st.target);
}

static void tick(mm_u64 cycles)
{
    mm_timer_tick(&g_st.target, cycles);
}

static mm_u64 bound(void)
{
    return mm_timer_adc_cycles_until_event(&g_st.target);
}

static mm_bool irq_pending(mm_u32 irq)
{
    return mm_nvic_is_pending(&g_st.cores[0].nvic, irq);
}

/* ---- Firmware steps, in the order of the HAL ---- */

/* HAL polls for at most one second. */
static mm_bool wait_for(mm_u32 addr, mm_u32 mask, mm_u32 value)
{
    mm_u32 ms;
    for (ms = 0u; ms < 1000u; ++ms) {
        if ((rd(addr) & mask) == value) {
            return MM_TRUE;
        }
        tick(cpu_hz() / 1000u);
    }
    return MM_FALSE;
}

static void unlock(void)
{
    set_bits(RCC_APB3ENR, RTCAPB);
    set_bits(PWR_DBPCR, 1u);
}

/* HAL_RCCEx_PeriphCLKConfig, __HAL_RCC_RTC_CONFIG, __HAL_RCC_RTC_ENABLE. */
static mm_bool select_rtc_clock(mm_u32 sel)
{
    mm_u32 v;
    set_bits(PWR_DBPCR, 1u);
    v = rd(RCC_BDCR) & SEL_HSE;
    if (v != 0u && v != sel) {
        v = rd(RCC_BDCR) & ~SEL_HSE;
        set_bits(RCC_BDCR, VSWRST);
        clear_bits(RCC_BDCR, VSWRST);
        wr(RCC_BDCR, v);
        if ((v & LSEON) != 0u && !wait_for(RCC_BDCR, LSERDY, LSERDY)) {
            return MM_FALSE;
        }
    }
    clear_bits(RCC_CFGR1, RTCPRE_MASK);
    if (sel == SEL_HSE) {
        set_bits(RCC_CFGR1, RTCPRE(8u));
    }
    clear_bits(RCC_BDCR, SEL_HSE);
    set_bits(RCC_BDCR, sel);
    set_bits(RCC_BDCR, RTCEN);
    return MM_TRUE;
}

static mm_bool start_on_lse(void)
{
    unlock();
    set_bits(RCC_BDCR, LSEON);
    return wait_for(RCC_BDCR, LSERDY, LSERDY) && select_rtc_clock(SEL_LSE);
}

static mm_bool set_noon(void)
{
    mm_bool ok;
    wr(RTC_WPR, 0xCAu);
    wr(RTC_WPR, 0x53u);
    set_bits(RTC_ICSR, INIT);
    ok = wait_for(RTC_ICSR, INITF, INITF);
    wr(RTC_TR, NOON);
    wr(RTC_DR, SUNDAY);
    clear_bits(RTC_ICSR, INIT);
    clear_bits(RTC_ICSR, RSF);
    ok = wait_for(RTC_ICSR, RSF, RSF) && ok;
    wr(RTC_WPR, 0xFFu);
    return ok;
}

static mm_bool start_at_noon(void)
{
    return power_on() && start_on_lse() && set_noon();
}

static mm_u32 seconds_of_day(void)
{
    mm_u32 tr = rd(RTC_TR);
    mm_u32 h = (tr >> 20) * 10u + ((tr >> 16) & 0xFu);
    mm_u32 m = ((tr >> 12) & 7u) * 10u + ((tr >> 8) & 0xFu);
    (void)rd(RTC_DR);
    return h * 3600u + m * 60u + ((tr >> 4) & 7u) * 10u + (tr & 0xFu);
}

static void arm_alarm(mm_u32 alrmar)
{
    clear_bits(RTC_CR, ALRAE | ALRAIE);
    wr(RTC_SCR, 1u);
    wr(RTC_ALRMAR, alrmar);
    wr(RTC_ALRMASSR, 0u);
    set_bits(RTC_CR, ALRAE | ALRAIE);
}

/* Firmware that uses TrustZone gives some SRAM to the Non-secure side. */
static void open_ns_sram(void)
{
    wr(MPCBB1_SEC0, 0xFFFF0000u);
}

/* ---- Tests ---- */

static int test_map(void)
{
    mm_u32 last = SRAM + g_part->sram_size - 4u;
    mm_u32 v;

    CHECK(power_on());
    CHECK(rd(RCC_BDCR) == g_part->bdcr_reset);
    CHECK(rd(RCC_BDCR - NS_ALIAS) == g_part->bdcr_reset);
    CHECK((rd(RCC_AHB1ENR) & BKPRAMEN) != 0u);
    unlock();
    CHECK(rd(RTC_DR) == 0x2101u);
    CHECK(rd(RTC_PRER - NS_ALIAS) == 0x007F00FFu);
    CHECK(rd(TAMP(0x10u)) == 0x00070000u);
    CHECK((rd(RTC_ICSR) & INITS) == 0u);

    set_bits(RCC_BDCR - NS_ALIAS, LSEON);
    CHECK((rd(RCC_BDCR) & (LSEON | LSERDY)) == (LSEON | LSERDY));

    wr(last, 0x11223344u);
    CHECK(rd(last - NS_ALIAS) == 0x11223344u);
    CHECK(!mm_memmap_read(&g_st.map, MM_SECURE, last + 4u, 4u, &v));
    CHECK(!mm_memmap_read(&g_st.map, MM_SECURE, last + 2u, 4u, &v));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, SRAM + 1u, 4u, 0xA1B2C3D4u));
    CHECK(mm_memmap_read(&g_st.map, MM_SECURE, SRAM + 2u, 2u, &v) && v == 0xB2C3u);
    return 0;
}

static int test_dbp(void)
{
    mm_u32 free_bits = LSCOEN | LSCOSEL | LSION;
    mm_u32 sram;

    CHECK(power_on());
    set_bits(RCC_APB3ENR, RTCAPB);
    CHECK(rd(PWR_DBPCR) == 0u);
    sram = rd(SRAM);
    CHECK(sram != 0u);
    wr(SRAM, ~sram);
    wr(BKP(3u), 5u);
    wr(RTC_ALRMAR, 0x1234u);
    wr(PWR_BDCR, BREN | MONEN | VBE | VBRS);
    wr(RCC_BDCR, rd(RCC_BDCR) | LSEON | SEL_LSE | RTCEN | VSWRST | free_bits);
    CHECK(rd(SRAM) == sram && rd(BKP(3u)) == 0u && rd(RTC_ALRMAR) == 0u);
    CHECK(rd(PWR_BDCR) == (VBE | VBRS));
    CHECK((rd(RCC_BDCR) & ~LSIRDY) == (g_part->bdcr_reset | g_part->bdcr_free));

    set_bits(PWR_DBPCR, 1u);
    CHECK(rd(PWR_DBPCR) == 1u);
    wr(SRAM, 0x55u);
    wr(BKP(3u), 5u);
    wr(RTC_ALRMAR, 0x1234u);
    wr(PWR_BDCR, BREN | MONEN);
    wr(RCC_BDCR, rd(RCC_BDCR) | free_bits);
    CHECK((rd(RCC_BDCR) & free_bits) == free_bits);
    wr(PWR_DBPCR, 0u);
    CHECK(rd(SRAM) == 0x55u && rd(BKP(3u)) == 5u && rd(RTC_ALRMAR) == 0x1234u);
    CHECK(rd(PWR_BDCR) == (BREN | MONEN));
    CHECK(rd(PWR_BDSR) == (1u << 16));

    set_bits(PWR_DBPCR, 1u);
    CHECK(system_reset());
    CHECK(rd(PWR_DBPCR) == 0u);
    return 0;
}

static int test_system_reset(void)
{
    mm_u32 bdcr;

    CHECK(start_at_noon());
    set_bits(RCC_BDCR, LSCOEN | LSION);
    bdcr = rd(RCC_BDCR);
    wr(PWR_BDCR, BREN | VBE | VBRS);
    wr(SRAM + 8u, 0xCAFEF00Du);
    wr(BKP(31u), 0x31u);
    wr(RTC_SECCFGR, 1u);
    wr(PWR_SECCFGR, 1u << 14);
    tick(cpu_hz() * 10u);
    CHECK(system_reset());

    CHECK(rd(RCC_BDCR) == bdcr);
    CHECK(rd(PWR_BDCR) == (BREN | VBE | VBRS));
    CHECK(rd(PWR_SECCFGR) == 0u);
    CHECK((rd(RCC_APB3ENR) & RTCAPB) == 0u);
    CHECK(rd(SRAM + 8u) == 0xCAFEF00Du);
    set_bits(RCC_APB3ENR, RTCAPB);
    CHECK(rd(BKP(31u)) == 0x31u && rd(RTC_SECCFGR) == 1u);
    CHECK((rd(RTC_ICSR) & (RSF | INITS)) == INITS);
    CHECK(rd(RTC_TR) == 0u);
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(seconds_of_day() == 43210u && rd(RTC_DR) == SUNDAY);

    set_bits(PWR_DBPCR, 1u);
    set_bits(RCC_BDCR, VSWRST);
    CHECK((rd(RCC_BDCR) & VSWRST) != 0u);
    CHECK(system_reset());
    CHECK(rd(RCC_BDCR) == (g_part->bdcr_reset | LSCOEN | LSION | LSIRDY));
    CHECK(rd(SRAM + 8u) == 0u);
    CHECK(rd(PWR_BDCR) == VBE);
    return 0;
}

static int test_vswrst(void)
{
    mm_u32 saved;

    CHECK(start_at_noon());
    wr(PWR_BDCR, BREN | MONEN | VBE | VBRS);
    wr(SRAM, 1u);
    wr(BKP(0u), 2u);
    set_bits(RCC_BDCR, LSCOSEL | LSECSSON);
    saved = rd(RCC_BDCR) & ~SEL_HSE;

    set_bits(RCC_BDCR, VSWRST);
    CHECK(rd(RCC_BDCR) == (g_part->bdcr_reset | VSWRST | LSCOSEL));
    CHECK(rd(SRAM) == 0u && rd(BKP(0u)) == 0u && rd(RTC_DR) == 0x2101u);
    CHECK(rd(PWR_BDCR) == VBE);
    CHECK(rd(PWR_DBPCR) == 1u);
    wr(SRAM, 1u);
    wr(BKP(0u), 2u);
    wr(RTC_ALRMAR, 3u);
    wr(RCC_BDCR, VSWRST | LSEON | SEL_LSE | RTCEN | LSION);
    CHECK(rd(RCC_BDCR) == (g_part->bdcr_reset | VSWRST | LSION | LSIRDY));
    CHECK(rd(SRAM) == 0u && rd(BKP(0u)) == 0u && rd(RTC_ALRMAR) == 0u);

    clear_bits(RCC_BDCR, VSWRST);
    CHECK((rd(RCC_BDCR) & VSWRST) == 0u);
    wr(RCC_BDCR, saved);
    CHECK(rd(RCC_BDCR) == saved);
    wr(SRAM, 1u);
    CHECK(rd(SRAM) == 1u);
    return 0;
}

static int test_vswrst_sram2(void)
{
    const mm_bool erased = g_part->bdcr_reset == 0u;
    const struct mm_ram_region *r = 0;
    mm_u32 end;
    mm_u32 i;

    CHECK(power_on());
    for (i = 0u; i < g_st.map.ram_region_count; ++i) {
        if (g_st.map.ram_regions[i].mpcbb_index == 1) {
            r = &g_st.map.ram_regions[i];
        }
    }
    CHECK(r != 0);
    end = r->base_s + r->size;
    wr(r->base_s - 4u, 1u);
    wr(r->base_s, 2u);
    wr(end - 4u, 3u);
    wr(end, 4u);
    CHECK(rd(r->base_s) == 2u && rd(end - 4u) == 3u);

    set_bits(RCC_BDCR, VSWRST);
    CHECK(rd(r->base_s) == 2u && rd(end - 4u) == 3u);
    unlock();
    set_bits(RCC_BDCR, VSWRST);
    CHECK(rd(r->base_s) == (erased ? 0u : 2u) && rd(end - 4u) == (erased ? 0u : 3u));
    CHECK(rd(r->base_s - 4u) == 1u && rd(end) == 4u);

    wr(r->base_s, 5u);
    set_bits(RCC_BDCR, VSWRST);
    clear_bits(RCC_BDCR, VSWRST);
    CHECK(rd(r->base_s) == 5u);
    return 0;
}

static int test_bdcr_rules(void)
{
    CHECK(power_on());
    unlock();
    wr(RCC_BDCR, LSEDRV | LSEBYP);
    CHECK(rd(RCC_BDCR) == (LSEDRV | LSEBYP));
    set_bits(RCC_BDCR, LSEON);
    CHECK((rd(RCC_BDCR) & LSERDY) != 0u);
    wr(RCC_BDCR, LSEON | LSEEXT);
    CHECK(rd(RCC_BDCR) == (LSEON | LSERDY | LSEDRV | LSEBYP));

    clear_bits(RCC_BDCR, SEL_HSE);
    set_bits(RCC_BDCR, SEL_LSI);
    CHECK((rd(RCC_BDCR) & SEL_HSE) == SEL_LSI);
    clear_bits(RCC_BDCR, SEL_HSE);
    CHECK((rd(RCC_BDCR) & SEL_HSE) == SEL_LSI);
    set_bits(RCC_BDCR, SEL_LSE);
    CHECK((rd(RCC_BDCR) & SEL_HSE) == SEL_LSI);

    set_bits(RCC_BDCR, LSECSSON);
    clear_bits(RCC_BDCR, LSECSSON);
    CHECK((rd(RCC_BDCR) & LSECSSON) != 0u);
    clear_bits(RCC_BDCR, LSEON);
    clear_bits(RCC_BDCR, LSEBYP | LSEDRV);
    CHECK((rd(RCC_BDCR) & (LSEON | LSERDY | LSEBYP | LSEDRV)) == 0u);

    CHECK(mm_memmap_write8(&g_st.map, MM_SECURE, RCC_BDCR + 3u, LSION >> 24));
    CHECK((rd(RCC_BDCR) & (LSION | LSIRDY)) == (LSION | LSIRDY));
    CHECK((rd(RCC_BDCR) & SEL_HSE) == SEL_LSI);
    return 0;
}

/* SSR counts down once per PREDIV_A + 1 = 128 pulses of RTCCLK. */
static mm_u32 ssr_ticks_in_half_second(void)
{
    mm_u32 before = rd(RTC_SSR);
    mm_u32 after;
    tick(cpu_hz() / 2u);
    after = rd(RTC_SSR);
    (void)rd(RTC_DR);
    return (before - after) & 0xFFu;
}

static int test_rtcclk(void)
{
    CHECK(power_on());
    unlock();
    CHECK(wait_for(RTC_ICSR, RSF, RSF) == MM_FALSE);
    CHECK((rd(RCC_BDCR) & LSIRDY) == 0u);
    CHECK(select_rtc_clock(SEL_LSI));
    CHECK((rd(RCC_BDCR) & (LSION | LSIRDY)) == LSIRDY);
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(ssr_ticks_in_half_second() == 125u);

    CHECK(start_at_noon());
    CHECK(ssr_ticks_in_half_second() == 128u);
    clear_bits(RCC_BDCR, LSEON);
    CHECK(ssr_ticks_in_half_second() == 0u);

    /* 8 MHz / 8 is 7812.5 ticks per second. */
    CHECK(power_on());
    unlock();
    CHECK(select_rtc_clock(SEL_HSE));
    CHECK(wait_for(RTC_ICSR, RSF, RSF) == MM_FALSE);
    set_bits(RCC_CR, HSEON);
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    {
        mm_u32 ticks = ssr_ticks_in_half_second();
        CHECK(ticks == (3906u & 0xFFu) || ticks == (3907u & 0xFFu));
    }
    CHECK(system_reset());
    set_bits(RCC_APB3ENR, RTCAPB);
    CHECK((rd(RCC_BDCR) & (RTCEN | SEL_HSE)) == (RTCEN | SEL_HSE));
    CHECK(wait_for(RTC_ICSR, RSF, RSF) == MM_FALSE);

    CHECK(power_on());
    wr(IWDG_KR, 0xCCCCu);
    CHECK((rd(RCC_BDCR) & (LSION | LSIRDY)) == LSIRDY);
    return 0;
}

static int test_clock_gates(void)
{
    CHECK(start_at_noon());
    wr(SRAM, 7u);
    wr(BKP(1u), 8u);
    wr(RCC_APB3ENR, 0u);
    CHECK(rd(RTC_PRER) == 0u && rd(BKP(1u)) == 0u);
    wr(BKP(1u), 9u);
    set_bits(RCC_APB3ENR - NS_ALIAS, RTCAPB);
    CHECK(rd(RTC_PRER) == 0x007F00FFu && rd(BKP(1u)) == 8u);

    clear_bits(RCC_AHB1ENR, BKPRAMEN);
    clear_bits(RCC_AHB1ENR - NS_ALIAS, BKPRAMEN);
    CHECK(rd(SRAM) == 0u);
    wr(SRAM, 9u);
    set_bits(RCC_AHB1ENR, BKPRAMEN);
    CHECK(rd(SRAM) == 7u);
    return 0;
}

static int test_rtc_security(void)
{
    static const mm_u32 features[] = { 1u << 0, 1u << 1, 1u << 2, 1u << 3, 1u << 13,
                                       1u << 14, 1u << 15 };
    mm_u32 i;

    CHECK(start_at_noon());
    set_bits(RCC_APB3ENR - NS_ALIAS, RTCAPB);
    ns_wr(RTC_ALRMAR, 0x11u);
    CHECK(rd(RTC_ALRMAR) == 0x11u);
    ns_wr(RTC_SECCFGR, 1u);
    CHECK(rd(RTC_SECCFGR) == 0u);
    CHECK((ns_rd(RCC_BDCR) & (RTCEN | SEL_LSE)) == (RTCEN | SEL_LSE));

    for (i = 0u; i < sizeof(features) / sizeof(features[0]); ++i) {
        wr(RTC_SECCFGR, features[i]);
        CHECK((ns_rd(RCC_BDCR) & (RTCEN | SEL_HSE | VSWRST)) == 0u);
        CHECK((ns_rd(RCC_BDCR) & LSEON) != 0u);
        CHECK((ns_rd(RCC_APB3ENR) & RTCAPB) == 0u);
        wr(RTC_SECCFGR, 0u);
        CHECK((ns_rd(RCC_APB3ENR) & RTCAPB) != 0u);
    }

    wr(RTC_SECCFGR, 1u);
    ns_wr(RTC_ALRMAR, 0x22u);
    CHECK(rd(RTC_ALRMAR) == 0x11u && ns_rd(RTC_ALRMAR) == 0u);
    ns_wr(RCC_BDCR, VSWRST);
    ns_wr(RCC_CFGR1, RTCPRE(5u));
    ns_wr(RCC_APB3ENR, 0u);
    ns_wr(RCC_APB3LPENR, RTCAPB);
    CHECK((rd(RCC_BDCR) & (RTCEN | SEL_HSE | VSWRST)) == (RTCEN | SEL_LSE));
    CHECK((rd(RCC_CFGR1 - NS_ALIAS) & RTCPRE_MASK) == 0u);
    CHECK((rd(RCC_APB3ENR - NS_ALIAS) & RTCAPB) != 0u);
    CHECK((rd(RCC_APB3LPENR - NS_ALIAS) & RTCAPB) == 0u);
    CHECK((rd(RTC_DR) & 0xFFFFFFu) == SUNDAY);

    wr(RTC_SECCFGR, 0u);
    wr(TAMP_SECCFGR, 4u);
    CHECK((ns_rd(RCC_BDCR) & RTCEN) == 0u);
    wr(BKP(0u), 6u);
    CHECK(ns_rd(BKP(0u)) == 0u && rd(BKP(0u)) == 6u);
    wr(TAMP_SECCFGR, 0u);

    g_sau_ns = MM_TRUE;
    wr(RTC_SECCFGR - NS_ALIAS, 1u);
    CHECK(rd(RTC_SECCFGR) == 0u);
    g_sau_ns = MM_FALSE;
    wr(RTC_SECCFGR - NS_ALIAS, 1u);
    CHECK(rd(RTC_SECCFGR) == 1u);
    return 0;
}

static int test_rcc_pwr_security(void)
{
    CHECK(power_on());
    unlock();
    set_bits(RCC_BDCR, LSEON | LSION);
    wr(RCC_SECCFGR, 1u << 3);
    ns_wr(RCC_SECCFGR, 0u);
    CHECK(rd(RCC_SECCFGR) == 1u << 3);
    CHECK((ns_rd(RCC_BDCR) & 0x0F000003u) == (LSEON | LSERDY));
    ns_wr(RCC_BDCR, ns_rd(RCC_BDCR) & ~LSEON);
    CHECK((rd(RCC_BDCR) & (LSEON | LSION)) == LSION);
    set_bits(RCC_BDCR, LSEON | LSCOEN);
    wr(RCC_SECCFGR, 1u << 4);
    CHECK((ns_rd(RCC_BDCR) & 0x0F0000FFu) == (LSION | LSIRDY));
    ns_wr(RCC_BDCR, 0u);
    CHECK((rd(RCC_BDCR) & (LSEON | LSION | LSCOEN)) == (LSEON | LSCOEN));

    wr(PWR_BDCR, BREN);
    CHECK(ns_rd(PWR_BDCR) == BREN && ns_rd(PWR_DBPCR) == 1u);
    wr(PWR_SECCFGR, 1u << 14);
    ns_wr(PWR_SECCFGR, 0u);
    CHECK(rd(PWR_SECCFGR) == 1u << 14);
    CHECK(ns_rd(PWR_BDCR) == 0u && ns_rd(PWR_DBPCR) == 0u);
    ns_wr(PWR_BDCR, 0u);
    ns_wr(PWR_DBPCR, 0u);
    CHECK(rd(PWR_BDCR) == BREN && rd(PWR_DBPCR) == 1u);
    return 0;
}

static int test_sram_security(void)
{
    mm_u8 b = 0xFFu;
    mm_u32 v;

    CHECK(power_on());
    unlock();
    wr(SRAM + 0x3Cu, 0x3C3C3C3Cu);
    wr(SRAM + 0x40u, 0x40404040u);
    wr(SRAM + 0x5Cu, 0x5C5C5C5Cu);
    wr(SRAM + 0x60u, 0x60606060u);
    CHECK(ns_rd(SRAM + 0x40u) == 0x40404040u);

    open_ns_sram();
    CHECK(ns_rd(SRAM + 0x40u) == 0u);
    ns_wr(SRAM + 0x40u, 1u);
    CHECK(rd(SRAM + 0x40u) == 0x40404040u);

    /* 32 bytes from 0x40 */
    wr(MPCWM4_AR, (1u << 16) | 2u);
    wr(MPCWM4_CFG, 0x101u);
    CHECK(ns_rd(SRAM + 0x40u) == 0u);
    wr(MPCWM4_CFG, 1u);
    CHECK(ns_rd(SRAM + 0x3Cu) == 0u && ns_rd(SRAM + 0x40u) == 0x40404040u);
    CHECK(ns_rd(SRAM + 0x5Cu) == 0x5C5C5C5Cu && ns_rd(SRAM + 0x60u) == 0u);
    CHECK(ns_rd(SRAM + 0x5Eu) == 0u);
    ns_wr(SRAM + 0x44u, 0x44u);
    CHECK(rd(SRAM + 0x44u) == 0x44u);

    CHECK(rd(SRAM + 0x3Cu) == 0x3C3C3C3Cu);
    CHECK(mm_memmap_read8(&g_st.map, MM_NONSECURE, SRAM - NS_ALIAS + 0x3Cu, &b) && b == 0u);
    CHECK(ns_rd(SRAM + 0x3Cu) == 0u);
    CHECK(mm_memmap_read8(&g_st.map, MM_SECURE, SRAM + 0x3Cu, &b) && b == 0x3Cu);
    CHECK(mm_memmap_write8(&g_st.map, MM_NONSECURE, SRAM - NS_ALIAS + 0x3Cu, 0u));
    CHECK(rd(SRAM + 0x3Cu) == 0x3C3C3C3Cu);
    g_sau_ns = MM_TRUE;
    CHECK(rd(SRAM - NS_ALIAS + 0x3Cu) == 0u && rd(SRAM + 0x3Cu) == 0x3C3C3C3Cu);
    g_sau_ns = MM_FALSE;

    CHECK(mm_memmap_dma_write(&g_st.map, MM_SECURE, SRAM + 0x80u, 4u, 0x80u));
    CHECK(mm_memmap_dma_read(&g_st.map, MM_SECURE, SRAM + 0x80u, 4u, &v) && v == 0x80u);
    CHECK(mm_memmap_dma_read(&g_st.map, MM_NONSECURE, SRAM - NS_ALIAS + 0x80u, 4u, &v) && v == 0u);
    CHECK(mm_memmap_dma_read(&g_st.map, MM_NONSECURE, SRAM - NS_ALIAS + 0x44u, 2u, &v) &&
          v == 0x44u);

    wr(TAMP_CR2, 1u << 22);
    CHECK(rd(SRAM + 0x80u) == 0x80u);
    wr(TAMP_RPCFGR, 1u);
    CHECK(rd(SRAM + 0x80u) == 0u);
    wr(TAMP_CR2, 0u);
    CHECK(rd(SRAM + 0x80u) == 0x80u);
    wr(TAMP_CR2, 1u << 23);
    CHECK(rd(SRAM + 0x80u) == 0u && rd(SRAM + 0x3Cu) == 0u);
    return 0;
}

static int trustzone_off_checks(void)
{
    unlock();
    set_bits(RCC_APB3ENR - NS_ALIAS, RTCAPB);
    ns_wr(TAMP_SECCFGR, 0xFFFFFFFFu & ~(1u << 30));
    CHECK(ns_rd(TAMP_SECCFGR) == 0x00FF00FFu);
    ns_wr(BKP(0u), 0x77u);
    CHECK(ns_rd(BKP(0u)) == 0x77u);
    ns_wr(RCC_BDCR, ns_rd(RCC_BDCR) | LSEON | SEL_LSE);
    ns_wr(RCC_BDCR, ns_rd(RCC_BDCR) | RTCEN);
    CHECK((ns_rd(RCC_BDCR) & (RTCEN | SEL_HSE)) == (RTCEN | SEL_LSE));
    ns_wr(RTC_SECCFGR, 1u);
    CHECK(ns_rd(RTC_SECCFGR) == 0u);
    open_ns_sram();
    ns_wr(SRAM, 0x99u);
    CHECK(ns_rd(SRAM) == 0x99u);
    return 0;
}

static int test_trustzone_off(void)
{
    mm_bool (*block_secure)(int bank, mm_u32 block_index) = g_st.target.mpcbb_block_secure;
    int rc;

    CHECK(power_on());
    g_st.target.mpcbb_block_secure = 0;
    rc = trustzone_off_checks();
    g_st.target.mpcbb_block_secure = block_secure;
    return rc;
}

static int test_hal_sequences(void)
{
    CHECK(start_at_noon());
    CHECK((rd(RTC_ICSR) & INITS) != 0u);
    CHECK(rd(RTC_TR) == NOON && rd(RTC_DR) == SUNDAY);
    tick(cpu_hz() * 61u);
    CHECK(rd(RTC_TR) == 0x120101u && rd(RTC_DR) == SUNDAY);

    /* Every day at 12:01:03. */
    arm_alarm(0x80120103u);
    tick(cpu_hz());
    CHECK(!irq_pending(RTC_IRQ));
    tick(cpu_hz());
    CHECK(irq_pending(RTC_IRQ) && (rd(RTC_SR) & 1u) != 0u);
    clear_bits(RTC_CR, ALRAE | ALRAIE);
    wr(RTC_SCR, 1u);
    mm_nvic_set_pending(&g_st.cores[0].nvic, RTC_IRQ, MM_FALSE);

    clear_bits(RTC_CR, WUTE);
    wr(RTC_SCR, 4u);
    CHECK(wait_for(RTC_ICSR, WUTWF, WUTWF));
    wr(RTC_WUTR, 1u);
    wr(RTC_CR, (rd(RTC_CR) & ~7u) | 4u | WUTIE | WUTE);
    CHECK((rd(RTC_CR) & 7u) == 4u);
    tick(cpu_hz() * 3u / 4u);
    CHECK(!irq_pending(RTC_IRQ));
    tick(cpu_hz() * 3u / 2u);
    CHECK(irq_pending(RTC_IRQ) && (rd(RTC_SR) & 4u) != 0u);
    return 0;
}

static mm_bool time_kept_with(mm_u32 sel, mm_u32 lse_bits)
{
    g_ops->power_on();
    g_ops->set_time(&g_noon);
    if (!system_reset()) {
        return MM_FALSE;
    }
    unlock();
    if (lse_bits != 0u) {
        clear_bits(RCC_BDCR, LSEEXT);
        set_bits(RCC_BDCR, lse_bits & ~LSEON);
        set_bits(RCC_BDCR, LSEON);
    }
    if (sel == SEL_HSE) {
        set_bits(RCC_CR, HSEON);
    }
    if (!select_rtc_clock(sel) || !wait_for(RTC_ICSR, RSF, RSF)) {
        return MM_FALSE;
    }
    tick(cpu_hz() * 2u);
    return (seconds_of_day() >= 43201u && seconds_of_day() <= 43202u &&
            (rd(RTC_ICSR) & INITS) != 0u && rd(RTC_DR) == SUNDAY) ? MM_TRUE : MM_FALSE;
}

static int test_set_time(void)
{
    CHECK(time_kept_with(SEL_LSE, LSEON));
    CHECK(time_kept_with(SEL_LSE, LSEON | LSEBYP));
    CHECK(time_kept_with(SEL_LSE, LSEON | LSEBYP | LSEEXT));
    CHECK(time_kept_with(SEL_LSI, 0u));
    g_ops->power_on();
    g_ops->set_time(&g_noon);
    CHECK(system_reset());
    unlock();
    tick(cpu_hz() * 100u);
    CHECK((rd(RTC_ICSR) & INITS) != 0u);
    set_bits(RCC_CR, HSEON);
    CHECK(select_rtc_clock(SEL_HSE));
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    /* The default prescalers count 1 MHz / 32768 = 30.5 s in each second. */
    CHECK(seconds_of_day() >= 43200u && seconds_of_day() <= 43231u);
    return 0;
}

static int test_wfi_bound(void)
{
    mm_u64 hour;

    CHECK(start_at_noon());
    hour = cpu_hz() * 3600u;
    set_bits(RCC_APB1LENR - NS_ALIAS, 1u);
    wr(TIM2(0x2Cu), 31999u);
    wr(TIM2(0x0Cu), 1u);
    wr(TIM2(0x00u), 1u);
    CHECK(bound() == NO_EVENT);
    wr(TIM2(0x0Cu), 0u);

    arm_alarm(0x80130000u);
    CHECK(bound() <= hour && bound() > hour - cpu_hz());
    wr(TIM2(0x0Cu), 1u);
    CHECK(bound() == 32000u);
    tick(100u);
    CHECK(bound() == 31900u);
    wr(TIM2(0x0Cu), 0u);
    CHECK(bound() > hour - 2u * cpu_hz());

    wr(TIM2(0x18u), 6u << 4);
    wr(TIM2(0x34u), 1000u);
    wr(TIM2(0x20u), 1u);
    CHECK(bound() == 900u);
    wr(TIM2(0x20u), 0u);
    CHECK(bound() > hour - 2u * cpu_hz());

    /* 4095 periods of LSI / 4 */
    wr(IWDG_KR, 0xCCCCu);
    CHECK(bound() == 4095u * (cpu_hz() / 8000u));
    clear_bits(RTC_CR, ALRAE | ALRAIE);
    CHECK(bound() == NO_EVENT);
    return 0;
}

static int test_power_cycle(void)
{
    CHECK(start_at_noon());
    wr(PWR_BDCR, BREN | VBE);
    set_bits(RCC_BDCR, LSION | LSCOEN);
    wr(SRAM, 0x12u);
    wr(BKP(0u), 0x34u);
    arm_alarm(0x80123000u);
    g_ops->power_cycle(3600u);
    CHECK(system_reset());
    CHECK(rd(SRAM) == 0x12u);
    CHECK(rd(PWR_BDCR) == (BREN | VBE) && rd(PWR_DBPCR) == 0u);
    CHECK((rd(RCC_BDCR) & (LSEON | RTCEN | 0x0F000000u)) == (LSEON | RTCEN));
    unlock();
    CHECK(rd(BKP(0u)) == 0x34u);
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(seconds_of_day() == 46800u);
    CHECK((rd(RTC_SR) & 1u) != 0u);
    tick(1u);
    CHECK(irq_pending(RTC_IRQ));

    g_ops->power_cycle(0u);
    CHECK(system_reset());
    unlock();
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(seconds_of_day() == 46800u);

    wr(PWR_BDCR, 0u);
    g_ops->power_cycle(0u);
    CHECK(system_reset());
    CHECK(rd(SRAM) != 0x12u && rd(SRAM) != 0u);

    CHECK(power_on());
    unlock();
    CHECK(select_rtc_clock(SEL_LSI));
    CHECK(set_noon());
    g_ops->power_cycle(3600u);
    CHECK(system_reset());
    unlock();
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(seconds_of_day() == 43200u);
    /* The default prescalers take 32768 pulses for a second, LSI gives 32000. */
    tick(cpu_hz() * 5u);
    CHECK(seconds_of_day() == 43204u);
    return 0;
}

static mm_u32 save_payload(void)
{
    struct mm_snapshot_writer w;
    mm_snapshot_writer_init(&w, g_payload, sizeof(g_payload));
    return g_ops->save(&w) ? mm_snapshot_bytes_used(&w) : 0u;
}

static mm_bool load_payload(mm_u32 len)
{
    struct mm_snapshot_reader r;
    mm_snapshot_reader_init(&r, g_payload, len);
    return g_ops->load(&r);
}

static int test_payload(void)
{
    mm_u32 len;
    mm_u32 bdcr;

    CHECK(start_at_noon());
    wr(PWR_BDCR, BREN);
    wr(SRAM + g_part->sram_size - 4u, 0x5EEDu);
    wr(BKP(9u), 0x99u);
    bdcr = rd(RCC_BDCR);
    len = save_payload();
    CHECK(len == 8u + 39u * 4u + (22u + 32u) * 4u + 4u + g_part->sram_size);

    g_ops->power_on();
    CHECK(!load_payload(len - 1u));
    CHECK(!load_payload(len + 1u));
    g_payload[1] ^= 0x04u;              /* a reserved bit of BDCR */
    CHECK(!load_payload(len));
    g_payload[1] ^= 0x04u;
    CHECK(system_reset());
    CHECK(rd(RCC_BDCR) == g_part->bdcr_reset);
    unlock();
    CHECK(rd(BKP(9u)) == 0u);

    g_ops->power_on();
    CHECK(load_payload(len));
    CHECK(system_reset());
    CHECK(rd(RCC_BDCR) == bdcr && rd(PWR_BDCR) == BREN);
    CHECK(rd(SRAM + g_part->sram_size - 4u) == 0x5EEDu);
    unlock();
    CHECK(rd(BKP(9u)) == 0x99u);
    CHECK(wait_for(RTC_ICSR, RSF, RSF));
    CHECK(seconds_of_day() == 43200u && rd(RTC_DR) == SUNDAY);
    tick(cpu_hz());
    CHECK(seconds_of_day() == 43201u);
    return 0;
}

static int test_peek(void)
{
    mm_u8 b[4] = { 0u, 0u, 0u, 0u };

    CHECK(start_at_noon());
    wr(SRAM, 0x04030201u);
    open_ns_sram();
    mmio_set_active_sec(MM_NONSECURE);
    CHECK(mmio_bus_peek(&g_st.map.mmio, SRAM - NS_ALIAS, 4u, b) == MMIO_PEEK_OK);
    CHECK(b[0] == 1u && b[1] == 2u && b[2] == 3u && b[3] == 4u);
    clear_bits(RCC_AHB1ENR, BKPRAMEN);
    clear_bits(RCC_AHB1ENR - NS_ALIAS, BKPRAMEN);
    CHECK(mmio_bus_peek(&g_st.map.mmio, SRAM, 4u, b) == MMIO_PEEK_OK);
    CHECK(b[0] == 0u && b[3] == 0u);
    return 0;
}

/* The 2 KB and 4 KB parts refuse each other's payload. */
static int test_foreign_payload(void)
{
    mm_u32 len;
    int rc = 1;

    if (open_part(&g_parts[0]) && power_on()) {
        len = save_payload();
        mm_execution_state_destroy(&g_st);
        if (open_part(&g_parts[1]) && power_on() && len != 0u && !load_payload(len)) {
            rc = 0;
        }
    }
    mm_execution_state_destroy(&g_st);
    return rc;
}

/* Existing hosts never call power_on: init does it, and reset before that does nothing. */
static int test_implicit_power_on(void)
{
    int rc = 1;

    if (open_part(&g_parts[1]) && power_on()) {
        mm_execution_state_destroy(&g_st);
        if (open_part(&g_parts[2]) && system_reset() && rd(RCC_BDCR) == g_part->bdcr_reset &&
            rd(SRAM) != 0u) {
            rc = 0;
        }
    }
    mm_execution_state_destroy(&g_st);
    return rc;
}

struct test_case {
    const char *name;
    int (*fn)(void);
};

int main(void)
{
    static const struct test_case tests[] = {
        { "map", test_map },
        { "dbp", test_dbp },
        { "system_reset", test_system_reset },
        { "vswrst", test_vswrst },
        { "vswrst_sram2", test_vswrst_sram2 },
        { "bdcr_rules", test_bdcr_rules },
        { "rtcclk", test_rtcclk },
        { "clock_gates", test_clock_gates },
        { "rtc_security", test_rtc_security },
        { "rcc_pwr_security", test_rcc_pwr_security },
        { "sram_security", test_sram_security },
        { "trustzone_off", test_trustzone_off },
        { "hal_sequences", test_hal_sequences },
        { "set_time", test_set_time },
        { "wfi_bound", test_wfi_bound },
        { "power_cycle", test_power_cycle },
        { "payload", test_payload },
        { "peek", test_peek }
    };
    int failures = 0;
    size_t p;
    size_t i;

    if (test_implicit_power_on() != 0) {
        printf("FAIL: implicit_power_on\n");
        failures++;
    }
    if (test_foreign_payload() != 0) {
        printf("FAIL: foreign_payload\n");
        failures++;
    }
    for (p = 0; p < sizeof(g_parts) / sizeof(g_parts[0]); ++p) {
        if (!open_part(&g_parts[p])) {
            printf("FAIL: %s cannot be set up\n", g_parts[p].name);
            mm_execution_state_destroy(&g_st);
            failures++;
            continue;
        }
        for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
            if (tests[i].fn() != 0) {
                printf("FAIL: %s %s\n", g_parts[p].name, tests[i].name);
                failures++;
            }
        }
        mm_execution_state_destroy(&g_st);
    }
    if (failures != 0) {
        printf("stm32h5_backup_test: %d failures\n", failures);
        return 1;
    }
    printf("stm32h5_backup_test: ok\n");
    return 0;
}
