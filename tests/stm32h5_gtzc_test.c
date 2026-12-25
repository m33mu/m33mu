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

/* GTZC illegal-access events of the STM32H5 parts (docs/gtzc-illegal-access.md).
 * Addresses are Non-secure aliases; s_rd() and s_wr() use the Secure alias. */

#include <stdio.h>
#include <string.h>
#include "m33mu/execution_state.h"
#include "m33mu/mem_prot.h"
#include "m33mu/memmap.h"
#include "m33mu/code_cache.h"
#include "m33mu/nvic.h"
#include "m33mu/sau.h"
#include "m33mu/snapshot.h"
#include "m33mu/target_hal.h"
#include "m33mu/timer.h"
#include "m33mu/trace.h"
#include "m33mu/tt.h"
#include "m33mu/tz.h"
#include "stm32h5_mmio.h"

#define S(addr)       ((addr) + 0x10000000u)
#define ALL           0xFFFFFFFFu
#define FAULT         0xDEADBEEFu

#define FLASH         0x08000000u
#define SRAM          0x20000000u
#define BLOCK         0x200u
#define WORD_BYTES    0x4000u           /* SRAM behind one SECCFGR word */

#define TZSC(o)       (0x40032400u + (o))
#define TZSC_CR       TZSC(0x00u)
#define TZSC_SEC(n)   TZSC(0x10u + 4u * ((n) - 1u))
#define TZSC_PRIV(n)  TZSC(0x20u + 4u * ((n) - 1u))
#define MPCWM1_ACFGR  TZSC(0x40u)
#define MPCWM1_AR     TZSC(0x44u)
#define MPCWM1_BCFGR  TZSC(0x48u)
#define MPCWM4_ACFGR  TZSC(0x70u)
#define MPCWM4_AR     TZSC(0x74u)
#define TZIC(o)       (0x40032800u + (o))
#define TZIC_IER(n)   TZIC(4u * ((n) - 1u))
#define TZIC_SR(n)    TZIC(0x10u + 4u * ((n) - 1u))
#define TZIC_FCR(n)   TZIC(0x20u + 4u * ((n) - 1u))
#define MPCBB(b, o)   (0x40032C00u + 0x400u * (b) + (o))
#define BB_CR(b)      MPCBB(b, 0x00u)
#define BB_LOCK(b)    MPCBB(b, 0x10u)
#define BB_SEC(b, y)  MPCBB(b, 0x100u + 4u * (y))
#define BB_PRIV(b, y) MPCBB(b, 0x200u + 4u * (y))
#define GLOCK         (1u << 0)
#define INVSECSTATE   (1u << 30)
#define SRWILADIS     (1u << 31)

#define RCC(o)        (0x44020C00u + (o))
#define PWR(o)        (0x44020800u + (o))
#define RTC(o)        (0x44007800u + (o))
#define TAMP(o)       (0x44007C00u + (o))
#define BKP(n)        (0x44007D00u + 4u * (n))
#define BKPSRAM       0x40036400u
#define GPDMA(n)      (0x40020000u + 0x1000u * (n))
#define GPDMA_SAR(c)  (0x50u + 0x80u * (c) + 0x4Cu)
#define GPIOA(o)      (0x42020000u + (o))
#define GPIOB_SECCFGR 0x42020430u
#define TIM2_ARR      0x4000002Cu
#define SPI1_CFG1     0x40013008u
#define FLASHR(o)     (0x40022000u + (o))
#define SBS(o)        (0x44000400u + (o))
#define EXTI(o)       (0x44022000u + (o))
#define OTFDEC_R1START 0x46005024u

/* Register 4 of the TZIC, as in CMSIS. */
#define EV_FLASH      2u
#define EV_FLASH_REG  3u
#define EV_OTFDEC1    4u
#define EV_SBS        6u
#define EV_RTC        7u
#define EV_TAMP       8u
#define EV_PWR        9u
#define EV_RCC        10u
#define EV_EXTI       11u
#define EV_TZSC       16u
#define EV_TZIC       17u
#define EV_BKPSRAM    20u

#define GTZC_IRQ      8u

#define SAU_ENABLE    1u
#define SAU_ALLNS     2u

#define P563          1u
#define P533          2u
#define P5F4          4u
#define PALL          (P563 | P533 | P5F4)

#define CHECK(c) \
    do { \
        if (!(c)) { \
            printf("  line %d: %s\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

struct part {
    const char *name;
    mm_u32 id;
    mm_u32 events[4];           /* valid bits of TZIC registers 1..4 */
    mm_u32 banks;
    mm_u32 words[5];            /* SECCFGR words per MPCBB */
};

static const struct part g_parts[] = {
    { "stm32h563", P563, { 0xFFFFFFFFu, 0xFF0FFF07u, 0x05F6FF03u, 0x3F1F0FCFu },
      3u, { 16u, 4u, 20u, 0u, 0u } },
    { "stm32h533", P533, { 0xC33FFE7Fu, 0x16089F07u, 0x05BFF106u, 0x3F1F0FDFu },
      3u, { 8u, 5u, 4u, 0u, 0u } },
    { "stm32h5f4", P5F4, { 0xFFFFFFFFu, 0xFF37FF3Fu, 0xBFFFFFF7u, 0xFFFF1FFFu },
      5u, { 16u, 8u, 24u, 24u, 24u } }
};

/* SRAMx; MPCBBx_REG is the next bit. */
static const mm_u32 g_sram_ev[5] = { 24u, 26u, 28u, 22u, 30u };

static struct mm_execution_state g_st;
static const struct part *g_part;
static struct mm_scs *const g_scs = &g_st.cores[0].scs;
static struct mm_nvic *const g_nvic = &g_st.cores[0].nvic;
/* The CPU state behind n_rd() and n_wr(): both make Non-secure transactions. */
static enum mm_sec_state g_who;

/* ---- Bring-up ---- */

static enum mm_sec_state bus_attr(void *opaque, mm_u32 addr)
{
    return mm_prot_bus_attr_for_addr((const struct mm_prot_ctx *)opaque, addr);
}

/* A reset; then the SAU of ST's examples: disabled, with ALLNS = 1. */
static mm_bool setup(void)
{
    static const mm_u32 ranges[3][2] = {
        { 0x08000000u, 0x08000000u }, { 0x20000000u, 0x20000000u }, { 0x40000000u, 0x20000000u }
    };
    const mm_u8 rwx = MM_PROT_PERM_READ | MM_PROT_PERM_WRITE | MM_PROT_PERM_EXEC;
    struct mm_prot_ctx *prot = &g_st.protection[0];
    mm_u32 i;

    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
    mmio_set_active_sec(MM_SECURE);
    g_who = MM_NONSECURE;
    g_st.target.backup->power_on();
    mm_execution_state_init_memory_map(&g_st);
    mmio_bus_enable_step_hooks(&g_st.map.mmio);
    mm_execution_state_reset_soc(&g_st);
    if (!mm_execution_state_configure_memory(&g_st) ||
        !mm_execution_state_register_target_mmio(&g_st) ||
        !mm_execution_state_bind_target_flash(&g_st, g_st.storage.flash,
                                              g_st.target.flash_size_s, 0)) {
        return MM_FALSE;
    }
    memset(g_scs, 0, sizeof(*g_scs));
    mm_scs_init(g_scs, 0u);
    g_scs->sau_ctrl = SAU_ALLNS;
    mm_prot_init(prot, g_scs, &g_st.target, 0);
    for (i = 0u; i < 3u; ++i) {
        if (!mm_prot_add_region(prot, ranges[i][0], ranges[i][1], rwx, MM_SECURE) ||
            !mm_prot_add_region(prot, ranges[i][0], ranges[i][1], rwx, MM_NONSECURE)) {
            return MM_FALSE;
        }
    }
    mm_memmap_set_interceptor(&g_st.map, mm_prot_interceptor, prot);
    mm_memmap_set_bus_attr(&g_st.map, bus_attr, prot);
    mm_memmap_set_ns_entry(&g_st.map, mm_prot_ns_entry, prot);
    mm_target_usart_reset(&g_st.target);
    mm_target_usart_init(&g_st.target, &g_st.map.mmio, g_nvic);
    mm_target_spi_reset(&g_st.target);
    mm_target_spi_init(&g_st.target, &g_st.map.mmio, g_nvic);
    mm_timer_init(&g_st.target, &g_st.map.mmio, g_nvic);
    mm_nvic_init(g_nvic);
    mm_nvic_set_lines(g_nvic, g_st.target.irq_lines);
    return MM_TRUE;
}

static mm_bool open_part(const struct part *p)
{
    g_part = p;
    return mm_execution_state_init(&g_st) && mm_execution_state_select_target(&g_st, p->name) &&
           mm_execution_state_allocate_storage(&g_st) && g_st.target.backup != 0;
}

/* ---- Accesses ---- */

static mm_u32 acc_rd(enum mm_sec_state cpu, mm_u32 addr)
{
    mm_u32 v = FAULT;
    return mm_memmap_read(&g_st.map, cpu, addr, 4u, &v) ? v : FAULT;
}

static mm_bool acc_wr(enum mm_sec_state cpu, mm_u32 addr, mm_u32 v)
{
    return mm_memmap_write(&g_st.map, cpu, addr, 4u, v);
}

static mm_u32 s_rd(mm_u32 addr)
{
    return acc_rd(MM_SECURE, S(addr));
}

static void s_wr(mm_u32 addr, mm_u32 v)
{
    (void)acc_wr(MM_SECURE, S(addr), v);
}

static mm_u32 n_rd(mm_u32 addr)
{
    return acc_rd(g_who, addr);
}

static mm_bool n_wr(mm_u32 addr, mm_u32 v)
{
    return acc_wr(g_who, addr, v);
}

static mm_u32 dma_rd(enum mm_sec_state sec, mm_u32 addr)
{
    mm_u32 v = FAULT;
    return mm_memmap_dma_read(&g_st.map, sec, addr, 4u, &v) ? v : FAULT;
}

static mm_u32 dbg_rd(mm_u32 addr)
{
    enum mm_access_mode prev = mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG);
    mm_u32 v = acc_rd(MM_SECURE, addr);
    (void)mm_memmap_set_access_mode(prev);
    return v;
}

/* The flag reg.bit and no other is set; clears it. */
static mm_bool only_flag(mm_u32 reg, mm_u32 bit)
{
    mm_bool ok = MM_TRUE;
    mm_u32 n;

    for (n = 1u; n <= 4u; ++n) {
        mm_u32 sr = s_rd(TZIC_SR(n));
        if (sr != (n == reg ? 1u << bit : 0u)) {
            printf("  SR%u = 0x%08lx\n", (unsigned)n, (unsigned long)sr);
            ok = MM_FALSE;
        }
        s_wr(TZIC_FCR(n), ALL);
    }
    return ok;
}

static mm_bool no_flag(void)
{
    return only_flag(0u, 0u);
}

static mm_bool no_fault(void)
{
    return !g_scs->securefault_pending && g_scs->sau_sfsr == 0u && g_scs->cfsr_s == 0u &&
           g_scs->cfsr_ns == 0u;
}

static void clear_faults(void)
{
    g_scs->securefault_pending = MM_FALSE;
    g_scs->sau_sfsr = 0u;
    g_scs->sau_sfar = 0u;
    g_scs->cfsr_s = 0u;
    g_scs->cfsr_ns = 0u;
}

static mm_bool rw_allowed(enum mm_sec_state cpu, mm_u32 addr)
{
    mm_u32 v = dbg_rd(addr);
    return acc_rd(cpu, addr) == v && acc_wr(cpu, addr, ~v) && dbg_rd(addr) == ~v &&
           acc_wr(cpu, addr, v) && no_flag() && no_fault();
}

static mm_bool rw_blocked(enum mm_sec_state cpu, mm_u32 addr, mm_u32 ev)
{
    mm_u32 v = dbg_rd(addr);
    return v != 0u && acc_rd(cpu, addr) == 0u && only_flag(4u, ev) &&
           acc_wr(cpu, addr, ~v) && only_flag(4u, ev) && dbg_rd(addr) == v && no_fault();
}

static mm_bool fetch_allowed(enum mm_sec_state cpu, mm_u32 addr)
{
    mm_u32 v = 0u;
    return mm_memmap_fetch_read16(&g_st.map, cpu, addr, &v) &&
           v == (dbg_rd(addr) & 0xFFFFu) && !mm_memmap_take_bus_error() && no_flag() && no_fault();
}

static mm_bool fetch_blocked(enum mm_sec_state cpu, mm_u32 addr, mm_u32 ev)
{
    mm_u32 v = 0u;
    return !mm_memmap_fetch_read16(&g_st.map, cpu, addr, &v) && mm_memmap_take_bus_error() &&
           !mm_memmap_take_bus_error() && only_flag(4u, ev) && no_fault();
}

/* A Non-secure fetch from NSC memory passes only for SG. */
static mm_bool only_sg_enters(mm_u32 addr)
{
    enum mm_access_mode prev = mm_memmap_set_access_mode(MM_ACCESS_MODE_SPECULATIVE);
    struct mm_fetch_result f = mm_fetch_t32_memmap_at(&g_st.map, MM_NONSECURE, addr);
    mm_bool ok = f.fault && no_fault();

    (void)mm_memmap_set_access_mode(prev);
    f = mm_fetch_t32_memmap_at(&g_st.map, MM_NONSECURE, addr);
    ok = ok && f.fault && !mm_memmap_take_bus_error() && g_scs->securefault_pending &&
         (g_scs->sau_sfsr & 1u) != 0u && g_scs->cfsr_ns == 0u;     /* INVEP */
    clear_faults();
    f = mm_fetch_t32_memmap_at(&g_st.map, MM_SECURE, addr);
    ok = ok && !f.fault;
    f = mm_fetch_t32_memmap_at(&g_st.map, MM_NONSECURE, addr + 4u);
    return ok && !f.fault && f.insn == 0xE97FE97Fu && no_flag() && no_fault();
}

/* Refused by the SAU: SecureFault, and nothing reaches the GTZC. */
static mm_bool sau_refuses(mm_u32 addr)
{
    mm_u32 v = 0u;
    mm_bool ok = !mm_memmap_read(&g_st.map, MM_NONSECURE, addr, 4u, &v) &&
                 g_scs->securefault_pending && g_scs->sau_sfar == addr && no_flag();
    clear_faults();
    return ok;
}

static void sau_region(mm_u32 n, mm_u32 first, mm_u32 last, mm_u32 nsc)
{
    g_scs->sau_rbar[n] = first & ~0x1Fu;
    g_scs->sau_rlar[n] = (last & ~0x1Fu) | (nsc << 1) | 1u;
}

/* Clocks of the peripherals under test, in both RCC views; DBP = 1. */
static void clocks_on(void)
{
    static const mm_u32 enr[3][2] = {
        { 0x88u, 1u << 28 },                                     /* BKPRAM */
        { 0x8Cu, (0x1Fu << 16) | (1u << 10) | (1u << 24) | 1u }, /* crypto, ADC, ADC3, GPIOA */
        { 0xA8u, 1u << 21 }                                      /* RTCAPB */
    };
    mm_u32 i;

    for (i = 0u; i < 3u; ++i) {
        s_wr(RCC(enr[i][0]), s_rd(RCC(enr[i][0])) | enr[i][1]);
        (void)acc_wr(MM_SECURE, RCC(enr[i][0]), acc_rd(MM_SECURE, RCC(enr[i][0])) | enr[i][1]);
    }
    s_wr(PWR(0x24u), 1u);
}

static mm_u32 bank_base(mm_u32 bank)
{
    mm_u32 base = SRAM;
    mm_u32 i;

    for (i = 0u; i < bank; ++i) {
        base += g_part->words[i] * WORD_BYTES;
    }
    return base;
}

/* Block 0 of the bank is Non-secure, all others are Secure. */
static mm_u32 split_bank(mm_u32 bank)
{
    mm_u32 base = bank_base(bank);
    mm_u32 i;

    s_wr(BB_CR(bank), 0u);
    s_wr(BB_SEC(bank, 0u), ~1u);
    for (i = 0u; i < 4u * BLOCK; i += 4u) {
        (void)mm_memmap_write_ram_raw(&g_st.map, base + i, 4u, 0xA5000001u + i * 0x101u);
    }
    return base;
}

/* ---- Tests: registers ---- */

static int test_tzic_registers(void)
{
    mm_u32 n;

    CHECK(setup());
    for (n = 1u; n <= 4u; ++n) {
        CHECK(s_rd(TZIC_IER(n)) == 0u && s_rd(TZIC_SR(n)) == 0u);
        s_wr(TZIC_IER(n), ALL);
        CHECK(s_rd(TZIC_IER(n)) == g_part->events[n - 1u]);
        s_wr(TZIC_SR(n), ALL);
        CHECK(s_rd(TZIC_SR(n)) == 0u);
    }
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, S(TZIC_IER(4u)), 2u, 0u));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, S(TZIC_IER(4u)), 1u, 0u));
    CHECK(s_rd(TZIC_IER(4u)) == g_part->events[3]);

    CHECK(n_rd(TZIC_SR(1u)) == 0u);
    CHECK(n_wr(TZSC_SEC(1u), 1u));
    CHECK(s_rd(TZIC_SR(4u)) == ((1u << EV_TZIC) | (1u << EV_TZSC)));
    CHECK(s_rd(TZIC_FCR(4u)) == 0u);
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, S(TZIC_FCR(4u) + 2u), 2u, 0xFFFFu));
    CHECK(s_rd(TZIC_SR(4u)) == ((1u << EV_TZIC) | (1u << EV_TZSC)));
    /* HAL_GTZC_TZIC_ClearFlag() */
    s_wr(TZIC_FCR(4u), s_rd(TZIC_FCR(4u)) | (1u << EV_TZIC));
    CHECK(only_flag(4u, EV_TZSC));

    CHECK(n_rd(TZIC_IER(4u)) == 0u);
    CHECK(setup());
    CHECK(no_flag());
    for (n = 1u; n <= 4u; ++n) {
        CHECK(s_rd(TZIC_IER(n)) == 0u);
    }
    return 0;
}

static int test_interrupt(void)
{
    CHECK(setup());
    s_wr(TZIC_IER(4u), 1u << EV_TZSC);
    s_wr(TZIC_IER(1u), ALL);
    (void)n_rd(TZIC_SR(1u));
    CHECK(s_rd(TZIC_SR(4u)) == 1u << EV_TZIC);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    s_wr(TZIC_IER(4u), 1u << EV_TZIC);
    CHECK(mm_nvic_is_pending(g_nvic, GTZC_IRQ));

    /* The handler clears the flag, and nothing follows. */
    mm_nvic_set_pending(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_TRUE);
    CHECK(only_flag(4u, EV_TZIC));
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));

    (void)n_rd(TZIC_SR(1u));
    CHECK(mm_nvic_is_pending(g_nvic, GTZC_IRQ));

    /* A second flag during the handler pends again after it returns. */
    s_wr(TZIC_IER(4u), (1u << EV_TZIC) | (1u << EV_TZSC));
    mm_nvic_set_pending(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_TRUE);
    (void)n_wr(TZSC_SEC(1u), 1u);
    s_wr(TZIC_FCR(4u), 1u << EV_TZIC);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_FALSE);
    CHECK(stm32h5_watchdog_cycles_until_event() == 1u);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    CHECK(stm32h5_watchdog_cycles_until_event() == (mm_u64)-1);

    /* A second flag that the handler clears too. */
    mm_nvic_set_pending(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_TRUE);
    (void)n_rd(TZIC_SR(1u));
    s_wr(TZIC_FCR(4u), ALL);
    mm_nvic_set_active(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    CHECK(no_flag());

    /* The line stays high until the flag is cleared, whatever the ICPR gets. */
    (void)n_rd(TZIC_SR(1u));
    mm_nvic_set_pending(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    s_wr(TZIC_IER(4u), 0u);
    mm_nvic_set_pending(g_nvic, GTZC_IRQ, MM_FALSE);
    mm_timer_tick(&g_st.target, 1u);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    s_wr(TZIC_IER(4u), 1u << EV_TZIC);
    CHECK(mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    return 0;
}

/* Non-secure: reads 0, ignores writes, and reports both. */
static mm_bool secure_only(mm_u32 addr, mm_u32 v, mm_u32 ev)
{
    s_wr(addr, v);
    return s_rd(addr) == v && no_flag() && n_rd(addr) == 0u && only_flag(4u, ev) &&
           n_wr(addr, ~v) && only_flag(4u, ev) && s_rd(addr) == v && no_fault();
}

/* Non-secure: reads the value without an event, and reports a write. */
static mm_bool seccfgr_rules(mm_u32 addr, mm_u32 v, mm_u32 ev)
{
    s_wr(addr, v);
    return s_rd(addr) == v && n_rd(addr) == v && no_flag() && n_wr(addr, ~v) &&
           only_flag(4u, ev) && s_rd(addr) == v && no_fault();
}

static int register_access(void)
{
    mm_u32 b;
    mm_u32 n;

    CHECK(secure_only(MPCWM1_ACFGR, 0x101u, EV_TZSC));
    CHECK(secure_only(MPCWM1_AR, 0x00010002u, EV_TZSC));
    CHECK(seccfgr_rules(TZSC_SEC(1u), 0x4001u, EV_TZSC));
    CHECK(seccfgr_rules(TZSC_SEC(2u), 1u << 11, EV_TZSC));
    CHECK(seccfgr_rules(TZSC_SEC(3u), 1u << 14, EV_TZSC));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, S(TZSC_SEC(1u)), 2u, 0u));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, S(TZSC_SEC(1u)), 1u, 0u));
    CHECK(s_rd(TZSC_SEC(1u)) == 0x4001u);

    CHECK(s_rd(TZSC_PRIV(1u)) == 0u);
    CHECK(n_wr(TZSC_PRIV(1u), 3u));
    CHECK(s_rd(TZSC_PRIV(1u)) == 2u && n_rd(TZSC_PRIV(1u)) == 2u);
    s_wr(TZSC_PRIV(1u), 3u);
    CHECK(n_wr(TZSC_PRIV(1u), 0u));
    CHECK(s_rd(TZSC_PRIV(1u)) == 1u && no_flag());
    CHECK(secure_only(TZSC_CR, 1u, EV_TZSC));

    for (b = 0u; b < g_part->banks; ++b) {
        mm_u32 ev = g_sram_ev[b] + 1u;
        for (n = 0u; n < g_part->words[b]; ++n) {
            CHECK(s_rd(BB_SEC(b, n)) == ALL && s_rd(BB_PRIV(b, n)) == ALL);
        }
        CHECK(s_rd(BB_SEC(b, n)) == 0u);
        CHECK(seccfgr_rules(BB_SEC(b, 0u), 0xFFFF0000u, ev));
        CHECK(n_wr(BB_PRIV(b, 0u), 0u));
        CHECK(s_rd(BB_PRIV(b, 0u)) == 0xFFFF0000u && n_rd(BB_PRIV(b, 0u)) == 0xFFFF0000u);
        CHECK(no_flag());
        CHECK(secure_only(BB_CR(b), SRWILADIS, ev));
        CHECK(secure_only(BB_LOCK(b), 2u, ev));
    }

    for (n = 1u; n <= 4u; ++n) {
        CHECK(n_rd(TZIC_IER(n)) == 0u && only_flag(4u, EV_TZIC));
        CHECK(n_rd(TZIC_SR(n)) == 0u && only_flag(4u, EV_TZIC));
        CHECK(n_rd(TZIC_FCR(n)) == 0u && only_flag(4u, EV_TZIC));
        CHECK(n_wr(TZIC_IER(n), ALL) && only_flag(4u, EV_TZIC));
        CHECK(n_wr(TZIC_FCR(n), ALL) && only_flag(4u, EV_TZIC));
        CHECK(s_rd(TZIC_IER(n)) == 0u);
    }
    CHECK(no_fault());
    return 0;
}

static int test_register_access(void)
{
    CHECK(setup());
    if (register_access() != 0) {
        return 1;
    }
    CHECK(setup());
    g_who = MM_SECURE;
    if (register_access() != 0) {
        return 1;
    }

    /* With ALLNS = 0 the Non-secure alias is Secure too. */
    CHECK(setup());
    g_scs->sau_ctrl = 0u;
    CHECK(acc_wr(MM_SECURE, TZSC_SEC(1u), 5u) && acc_rd(MM_SECURE, TZSC_SEC(1u)) == 5u);
    CHECK(acc_wr(MM_SECURE, TZIC_IER(4u), 1u) && acc_rd(MM_SECURE, TZIC_IER(4u)) == 1u);
    CHECK(s_rd(TZSC_SEC(1u)) == 5u && s_rd(TZIC_IER(4u)) == 1u && no_flag());
    return 0;
}

static int test_register_masks(void)
{
    const mm_u32 mpcwm5 = TZSC(0x80u);
    const mm_bool has_mpcwm5 = g_part->id == P5F4;
    mm_u8 bytes[4] = { 0u };
    mm_u32 b;

    CHECK(setup());
    s_wr(mpcwm5, 0x101u);
    CHECK(s_rd(mpcwm5) == (has_mpcwm5 ? 0x101u : 0u));
    s_wr(TZSC_CR, ALL);
    CHECK(s_rd(TZSC_CR) == 1u);
    for (b = 0u; b < g_part->banks; ++b) {
        s_wr(BB_LOCK(b), ALL);
        CHECK(s_rd(BB_LOCK(b)) == (1u << g_part->words[b]) - 1u);
        s_wr(BB_CR(b), ALL);
        CHECK(s_rd(BB_CR(b)) == (SRWILADIS | INVSECSTATE | GLOCK));
    }

    /* An access across two registers does nothing, but it is checked. */
    CHECK(n_rd(TZSC(0x02u)) == 0u && only_flag(4u, EV_TZSC));
    CHECK(s_rd(TZSC(0x02u)) == 0u && no_flag());

    CHECK(mmio_bus_peek(&g_st.map.mmio, S(BB_SEC(0u, 0u)), 4u, bytes) == MMIO_PEEK_OK && bytes[0] == 0xFFu);
    CHECK(no_flag());
    return 0;
}

static int test_locks(void)
{
    CHECK(setup());
    s_wr(TZSC_SEC(1u), 3u);
    s_wr(TZSC_PRIV(1u), 5u);
    s_wr(TZSC_CR, 1u);
    s_wr(TZSC_SEC(1u), 0u);
    s_wr(TZSC_SEC(3u), 1u << 14);
    s_wr(TZSC_PRIV(1u), 0u);
    s_wr(TZSC_CR, 0u);
    CHECK(s_rd(TZSC_CR) == 1u && s_rd(TZSC_SEC(1u)) == 3u && s_rd(TZSC_SEC(3u)) == 0u);
    CHECK(s_rd(TZSC_PRIV(1u)) == 5u);

    s_wr(MPCWM1_AR, 0x00010002u);
    s_wr(MPCWM1_ACFGR, 0x103u);
    s_wr(MPCWM1_ACFGR, 0u);
    s_wr(MPCWM1_AR, 0u);
    s_wr(MPCWM1_BCFGR, 0x101u);
    CHECK(s_rd(MPCWM1_ACFGR) == 0x103u && s_rd(MPCWM1_AR) == 0x00010002u);
    CHECK(s_rd(MPCWM1_BCFGR) == 0x101u);

    s_wr(BB_CR(0u), SRWILADIS | GLOCK);
    s_wr(BB_CR(0u), 0u);
    CHECK(s_rd(BB_CR(0u)) == (SRWILADIS | GLOCK));
    s_wr(BB_LOCK(0u), 2u);
    s_wr(BB_SEC(0u, 0u), 0u);
    s_wr(BB_PRIV(0u, 0u), 0u);
    s_wr(BB_SEC(0u, 1u), 0u);
    s_wr(BB_PRIV(0u, 1u), 0u);
    CHECK(s_rd(BB_SEC(0u, 0u)) == 0u && s_rd(BB_PRIV(0u, 0u)) == 0u);
    CHECK(s_rd(BB_SEC(0u, 1u)) == ALL && s_rd(BB_PRIV(0u, 1u)) == ALL);
    s_wr(BB_LOCK(0u), 1u);
    CHECK(s_rd(BB_LOCK(0u)) == 3u);
    s_wr(BB_LOCK(0u), 0u);
    CHECK(s_rd(BB_LOCK(0u)) == 3u);
    s_wr(BB_SEC(0u, 0u), ALL);
    CHECK(s_rd(BB_SEC(0u, 0u)) == 0u);
    s_wr(BB_SEC(1u, 1u), 0u);
    CHECK(s_rd(BB_SEC(1u, 1u)) == 0u);
    CHECK(no_flag());

    CHECK(setup());
    CHECK(s_rd(TZSC_CR) == 0u && s_rd(TZSC_SEC(1u)) == 0u && s_rd(TZSC_PRIV(1u)) == 0u);
    CHECK(s_rd(MPCWM1_ACFGR) == 0u && s_rd(BB_CR(0u)) == 0u && s_rd(BB_LOCK(0u)) == 0u);
    CHECK(s_rd(BB_SEC(0u, 0u)) == ALL && s_rd(BB_PRIV(0u, 0u)) == ALL);
    s_wr(TZSC_SEC(1u), 1u);
    s_wr(MPCWM1_ACFGR, 1u);
    s_wr(BB_CR(0u), SRWILADIS);
    s_wr(BB_SEC(0u, 1u), 0u);
    CHECK(s_rd(TZSC_SEC(1u)) == 1u && s_rd(MPCWM1_ACFGR) == 1u);
    CHECK(s_rd(BB_CR(0u)) == SRWILADIS && s_rd(BB_SEC(0u, 1u)) == 0u);
    return 0;
}

/* GDB and the undo of --record write single bytes. */
static void dbg_wr(mm_u32 addr, mm_u32 v)
{
    enum mm_access_mode prev = mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG);
    mm_u32 i;

    for (i = 0u; i < 4u; ++i) {
        (void)mm_memmap_write(&g_st.map, MM_SECURE, S(addr) + i, 1u, (v >> (8u * i)) & 0xFFu);
    }
    (void)mm_memmap_set_access_mode(prev);
}

static int test_debug_writes(void)
{
    CHECK(setup());
    dbg_wr(BB_SEC(0u, 0u), 0x12345678u);
    dbg_wr(BB_PRIV(0u, 0u), 0x9ABCDEF0u);
    dbg_wr(TZSC_SEC(1u), 0x4001u);
    dbg_wr(TZIC_IER(4u), ALL);
    CHECK(s_rd(BB_SEC(0u, 0u)) == 0x12345678u && s_rd(BB_PRIV(0u, 0u)) == 0x9ABCDEF0u);
    CHECK(s_rd(TZSC_SEC(1u)) == 0x4001u && s_rd(TZIC_IER(4u)) == g_part->events[3]);

    /* Locks can be undone. */
    s_wr(EXTI(0x70u), 1u);
    dbg_wr(EXTI(0x14u), 0x2u);
    CHECK(s_rd(EXTI(0x14u)) == 0x2u);
    dbg_wr(EXTI(0x70u), 0u);
    CHECK(s_rd(EXTI(0x70u)) == 0u);
    s_wr(TZSC_CR, 1u);
    s_wr(BB_LOCK(0u), 1u);
    s_wr(BB_CR(0u), SRWILADIS | GLOCK);
    dbg_wr(BB_CR(0u), 0u);
    dbg_wr(BB_LOCK(0u), 0u);
    dbg_wr(TZSC_CR, 0u);
    CHECK(s_rd(BB_CR(0u)) == 0u && s_rd(BB_LOCK(0u)) == 0u && s_rd(TZSC_CR) == 0u);
    s_wr(BB_SEC(0u, 0u), 0u);
    CHECK(s_rd(BB_SEC(0u, 0u)) == 0u && no_flag() && no_fault());
    return 0;
}

static struct mmio_region *gtzc_region(void)
{
    size_t i;

    for (i = 0u; i < g_st.map.mmio.region_count; ++i) {
        struct mmio_region *r = &g_st.map.mmio.regions[i];
        if (r->magic == MMIO_REGION_MAGIC && r->name != 0 && strcmp(r->name, "GTZC") == 0) {
            return r;
        }
    }
    return 0;
}

static mm_u32 mark_page(struct mm_code_cache *cc, mm_u32 addr);

static int test_snapshot(void)
{
    static mm_u8 buf[4096];
    struct mm_code_cache *cc = &g_st.code_cache;
    mm_u32 page;
    mm_u32 gen;
    mm_bool dropped;
    struct mm_snapshot_writer w;
    struct mm_snapshot_reader r;
    struct mmio_region *g;
    mm_u32 len;

    CHECK(setup());
    g = gtzc_region();
    CHECK(g != 0 && g->save != 0 && g->load != 0);
    s_wr(TZSC_SEC(1u), 1u);
    s_wr(BB_SEC(0u, 0u), 0x55u);
    s_wr(TZIC_IER(4u), 1u << EV_TZIC);
    (void)n_rd(TZIC_SR(1u));
    mm_snapshot_writer_init(&w, buf, sizeof(buf));
    CHECK(g->save(g->opaque, &w));
    len = mm_snapshot_bytes_used(&w);

    CHECK(setup());
    mm_snapshot_reader_init(&r, buf, len - 1u);
    CHECK(!g->load(g->opaque, &r));
    mm_snapshot_reader_init(&r, buf, len + 4u);
    CHECK(!g->load(g->opaque, &r));
    CHECK(s_rd(BB_SEC(0u, 0u)) == ALL);
    mm_snapshot_reader_init(&r, buf, len);
    mm_execution_state_init_code_cache(&g_st);
    page = mark_page(cc, SRAM);
    gen = cc->page_gen[page];
    dropped = g->load(g->opaque, &r) && cc->page_gen[page] != gen;
    mm_memmap_set_code_cache(&g_st.map, 0);
    mm_code_cache_release(cc);
    CHECK(dropped);
    CHECK(s_rd(TZSC_SEC(1u)) == 1u && s_rd(BB_SEC(0u, 0u)) == 0x55u);
    CHECK(s_rd(TZIC_IER(4u)) == 1u << EV_TZIC);
    CHECK(only_flag(4u, EV_TZIC));
    return 0;
}

/* ---- Tests: SRAM ---- */

static int sram_checks(mm_u32 b)
{
    const mm_u32 ev = g_sram_ev[b];
    const mm_u32 ns = split_bank(b);
    const mm_u32 sec = ns + BLOCK;
    const mm_u32 last = ns + g_part->words[b] * WORD_BYTES - 4u;
    mm_u8 byte = 0xFFu;
    mm_u32 v;

    CHECK(rw_allowed(MM_NONSECURE, ns) && rw_allowed(MM_SECURE, ns));
    CHECK(rw_blocked(MM_NONSECURE, sec, ev) && rw_blocked(MM_SECURE, sec, ev));
    CHECK(rw_allowed(MM_SECURE, S(sec)) && rw_blocked(MM_SECURE, S(ns), ev));
    CHECK(fetch_allowed(MM_NONSECURE, ns) && fetch_blocked(MM_NONSECURE, sec, ev));
    CHECK(fetch_allowed(MM_SECURE, S(sec)) && fetch_blocked(MM_SECURE, S(ns), ev));

    /* Two blocks: each side refuses. */
    CHECK(rw_blocked(MM_NONSECURE, sec - 2u, ev) && rw_blocked(MM_SECURE, S(sec) - 2u, ev));
    CHECK(rw_allowed(MM_NONSECURE, sec - 4u) && rw_allowed(MM_SECURE, S(sec) + BLOCK - 2u));

    v = dbg_rd(sec);
    CHECK(mm_memmap_read8(&g_st.map, MM_NONSECURE, sec, &byte) && byte == 0u);
    CHECK(only_flag(4u, ev));
    CHECK(mm_memmap_write8(&g_st.map, MM_NONSECURE, sec, 0x77u) && only_flag(4u, ev));
    CHECK(dbg_rd(sec) == v);
    CHECK(mm_memmap_read8(&g_st.map, MM_SECURE, S(sec), &byte) && byte == (v & 0xFFu));

    /* A Non-secure fetch from an NSC address is a Secure transaction. */
    v = dbg_rd(sec + 4u);
    CHECK(mm_memmap_write_ram_raw(&g_st.map, sec + 4u, 4u, 0xE97FE97Fu));
    CHECK(only_sg_enters(S(sec)) && fetch_blocked(MM_NONSECURE, S(ns), ev));
    CHECK(mm_memmap_write_ram_raw(&g_st.map, sec + 4u, 4u, v));
    CHECK(sau_refuses(S(sec)));

    s_wr(BB_CR(b), SRWILADIS);
    CHECK(rw_allowed(MM_SECURE, S(ns)) && fetch_blocked(MM_SECURE, S(ns), ev));
    CHECK(rw_allowed(MM_SECURE, S(sec) - 2u));
    CHECK(rw_blocked(MM_NONSECURE, sec, ev) && fetch_blocked(MM_NONSECURE, sec, ev));
    s_wr(BB_CR(b), INVSECSTATE);
    CHECK(rw_blocked(MM_SECURE, S(ns), ev) && rw_allowed(MM_SECURE, S(sec)));
    CHECK(rw_allowed(MM_NONSECURE, ns) && rw_blocked(MM_NONSECURE, sec, ev));
    s_wr(BB_CR(b), 0u);

    /* The last block of the bank. */
    CHECK(mm_memmap_write_ram_raw(&g_st.map, last, 4u, 0x12345678u));
    CHECK(mm_memmap_write_ram_raw(&g_st.map, last - BLOCK, 4u, 0x9ABCDEF1u));
    s_wr(BB_SEC(b, g_part->words[b] - 1u), 0x7FFFFFFFu);
    CHECK(rw_allowed(MM_NONSECURE, last) && rw_blocked(MM_SECURE, S(last), ev));
    CHECK(rw_blocked(MM_NONSECURE, last - BLOCK, ev) && rw_allowed(MM_SECURE, S(last) - BLOCK));

    /* ALLNS = 0: Secure transactions through both aliases. */
    g_scs->sau_ctrl = 0u;
    CHECK(rw_allowed(MM_SECURE, sec) && rw_blocked(MM_SECURE, ns, ev));
    CHECK(sau_refuses(ns));

    g_scs->sau_ctrl = SAU_ENABLE;
    sau_region(0u, ns, ns + BLOCK - 1u, 0u);
    CHECK(rw_allowed(MM_NONSECURE, ns) && sau_refuses(sec) && rw_allowed(MM_SECURE, sec));
    CHECK(!mm_memmap_fetch_read16(&g_st.map, MM_NONSECURE, sec, &v));
    CHECK(!mm_memmap_take_bus_error() && g_scs->securefault_pending && no_flag());
    clear_faults();
    g_scs->sau_rlar[0] = 0u;
    g_scs->sau_ctrl = SAU_ALLNS;
    return 0;
}

static int test_sram(void)
{
    mm_u32 b;

    CHECK(setup());
    for (b = 0u; b < g_part->banks; ++b) {
        if (sram_checks(b) != 0) {
            printf("  SRAM%u\n", (unsigned)b + 1u);
            return 1;
        }
    }
    return 0;
}

static int test_sram_dma(void)
{
    mm_u32 ns;
    mm_u32 sec;
    mm_u32 v;

    CHECK(setup());
    ns = split_bank(0u);
    sec = ns + BLOCK;
    v = dbg_rd(sec);
    CHECK(dma_rd(MM_SECURE, sec) == v && dma_rd(MM_SECURE, S(sec)) == v);
    CHECK(dma_rd(MM_NONSECURE, ns) == dbg_rd(ns) && dma_rd(MM_NONSECURE, S(ns)) == dbg_rd(ns));
    CHECK(no_flag());
    CHECK(dma_rd(MM_NONSECURE, sec) == 0u && only_flag(4u, 24u));
    CHECK(dma_rd(MM_NONSECURE, S(sec)) == 0u && only_flag(4u, 24u));
    CHECK(dma_rd(MM_SECURE, S(ns)) == 0u && only_flag(4u, 24u));
    CHECK(mm_memmap_dma_write(&g_st.map, MM_NONSECURE, S(sec), 4u, 0u) && only_flag(4u, 24u));
    CHECK(dbg_rd(sec) == v);
    CHECK(mm_memmap_dma_write(&g_st.map, MM_SECURE, sec, 4u, 1u) && dbg_rd(sec) == 1u);
    CHECK(no_flag() && no_fault());
    return 0;
}

static mm_u32 mark_page(struct mm_code_cache *cc, mm_u32 addr)
{
    mm_u32 page = (addr - cc->page_base) >> M33MU_CODE_PAGE_SHIFT;
    cc->page_has_tb[page / 64u] |= (mm_u64)1u << (page % 64u);
    return page;
}

/* A new permission to execute drops the translated blocks of the bank. */
static int code_cache_checks(struct mm_code_cache *cc)
{
    mm_u32 ns = mark_page(cc, SRAM);
    mm_u32 sec = mark_page(cc, S(SRAM));
    mm_u32 other = mark_page(cc, bank_base(1u));
    mm_u32 gen[2];

    gen[0] = cc->page_gen[ns];
    gen[1] = cc->page_gen[sec];
    s_wr(BB_SEC(0u, 0u), 0u);
    CHECK(cc->page_gen[ns] != gen[0] && cc->page_gen[sec] != gen[1]);
    gen[0] = cc->page_gen[ns];
    gen[1] = cc->page_gen[sec];
    s_wr(BB_CR(0u), SRWILADIS);
    CHECK(cc->page_gen[ns] != gen[0] && cc->page_gen[sec] != gen[1]);
    CHECK(cc->page_gen[other] == 0u);
    return 0;
}

static int test_code_cache(void)
{
    int rc;

    CHECK(setup());
    mm_execution_state_init_code_cache(&g_st);
    rc = code_cache_checks(&g_st.code_cache);
    mm_memmap_set_code_cache(&g_st.map, 0);
    mm_code_cache_release(&g_st.code_cache);
    return rc;
}

/* The block builder reads ahead into the Secure block: no event. */
static int test_look_ahead(void)
{
    static struct mm_cpu cpu;
    const struct mm_tb *tb;
    mm_u32 sec;
    mm_u32 ops;

    CHECK(setup());
    memset(&cpu, 0, sizeof(cpu));
    sec = split_bank(0u) + BLOCK;
    CHECK(mm_memmap_write_ram_raw(&g_st.map, sec - 4u, 4u, 0xBF00BF00u));
    mm_execution_state_init_code_cache(&g_st);
    tb = mm_tb_build(&g_st.code_cache, &cpu, &g_st.map, g_scs, sec - 4u, MM_NONSECURE, MM_FALSE);
    ops = tb != 0 ? tb->op_count : 0u;
    mm_memmap_set_code_cache(&g_st.map, 0);
    mm_code_cache_release(&g_st.code_cache);
    CHECK(ops == 2u && no_flag() && no_fault() && !mm_memmap_take_bus_error());
    return 0;
}

/* A reverse step restores a register that takes only words, and Secure memory. */
static int test_undo(void)
{
    static struct mm_cpu cpu;
    mm_u32 sec;
    mm_u32 v;

    CHECK(setup());
    memset(&cpu, 0, sizeof(cpu));
    cpu.sec_state = MM_SECURE;
    sec = split_bank(0u) + BLOCK;
    v = dbg_rd(sec);
    mm_trace_init();
    mm_trace_reset();
    mm_trace_begin_step(&cpu, FLASH);
    s_wr(BB_SEC(0u, 1u), 0x1234u);
    s_wr(sec, 0x5678u);
    mm_trace_end_step(&cpu);
    CHECK(s_rd(BB_SEC(0u, 1u)) == 0x1234u && dbg_rd(sec) == 0x5678u);
    CHECK(mm_trace_undo_step(&cpu, &g_st.map));
    mm_trace_reset();
    CHECK(s_rd(BB_SEC(0u, 1u)) == ALL && dbg_rd(sec) == v);
    CHECK(no_flag() && no_fault());

    /* The undo of a refused write leaves the Secure block as it was. */
    mm_trace_begin_step(&cpu, FLASH);
    CHECK(n_wr(sec, 0x5678u) && only_flag(4u, 24u));
    mm_trace_end_step(&cpu);
    (void)mm_trace_undo_step(&cpu, &g_st.map);
    mm_trace_reset();
    CHECK(dbg_rd(sec) == v && no_flag());
    return 0;
}

/* ---- Tests: address attribution ---- */

static mm_bool attr_is(mm_u32 addr, enum mm_sau_attr want)
{
    enum mm_sau_attr got = mm_sau_attr_for_addr(g_scs, addr);
    if (got != want) {
        printf("  0x%08lx: attribute %d\n", (unsigned long)addr, (int)got);
    }
    return got == want;
}

static int test_attribution(void)
{
    static const struct {
        mm_u32 addr;
        enum mm_sau_attr allns;
    } map[] = {
        { 0x08000000u, MM_SAU_NONSECURE }, { 0x0BFFFFFFu, MM_SAU_NONSECURE },
        { 0x0C000000u, MM_SAU_NSC },       { 0x0FFFFFFFu, MM_SAU_NSC },
        { 0x10000000u, MM_SAU_NONSECURE }, { 0x1FFFFFFFu, MM_SAU_NONSECURE },
        { 0x20000000u, MM_SAU_NONSECURE }, { 0x2FFFFFFFu, MM_SAU_NONSECURE },
        { 0x30000000u, MM_SAU_NSC },       { 0x3FFFFFFFu, MM_SAU_NSC },
        { 0x40000000u, MM_SAU_NONSECURE }, { 0x4FFFFFFFu, MM_SAU_NONSECURE },
        { 0x50000000u, MM_SAU_NSC },       { 0x5FFFFFFFu, MM_SAU_NSC },
        { 0x60000000u, MM_SAU_NONSECURE }, { 0x70000000u, MM_SAU_NONSECURE },
        { 0x90000000u, MM_SAU_NONSECURE }
    };
    mm_bool (*block_secure)(int bank, mm_u32 block_index) = g_st.target.mpcbb_block_secure;
    enum mm_sau_attr attr;
    mm_u32 region = 0u;
    size_t i;
    mm_bool old_rules;

    CHECK(setup());
    for (i = 0u; i < sizeof(map) / sizeof(map[0]); ++i) {
        g_scs->sau_ctrl = 0u;
        CHECK(attr_is(map[i].addr, MM_SAU_SECURE));
        g_scs->sau_ctrl = SAU_ALLNS;
        CHECK(attr_is(map[i].addr, map[i].allns));
        g_scs->sau_ctrl = SAU_ENABLE;
        CHECK(attr_is(map[i].addr, MM_SAU_SECURE));
        g_scs->sau_ctrl = SAU_ENABLE | SAU_ALLNS;
        CHECK(attr_is(map[i].addr, MM_SAU_SECURE));
    }

    sau_region(1u, 0x20000000u, 0x2000FFFFu, 0u);
    sau_region(2u, 0x30000000u, 0x3000FFFFu, 0u);
    sau_region(3u, 0x0C010000u, 0x0C01FFFFu, 1u);
    sau_region(4u, 0x90000000u, 0x900FFFFFu, 0u);
    CHECK(attr_is(0x2000FFFFu, MM_SAU_NONSECURE) && attr_is(0x20010000u, MM_SAU_SECURE));
    CHECK(attr_is(0x3000FFFFu, MM_SAU_NSC) && attr_is(0x30010000u, MM_SAU_SECURE));
    CHECK(attr_is(0x0C010000u, MM_SAU_NSC) && attr_is(0x90000000u, MM_SAU_NONSECURE));
    CHECK(mm_sau_attr_region_for_addr(g_scs, 0x30000000u, &attr, &region));
    CHECK(attr == MM_SAU_NSC && region == 2u);

    /* TrustZone disabled keeps the old rules. */
    CHECK(setup());
    g_st.target.mpcbb_block_secure = 0;
    g_st.target.idau_nsc = 0;
    old_rules = attr_is(0x20000000u, MM_SAU_SECURE);
    g_scs->sau_ctrl = SAU_ENABLE | SAU_ALLNS;
    old_rules = attr_is(0x20000000u, MM_SAU_NONSECURE) &&
                attr_is(0x30000000u, MM_SAU_NONSECURE) && old_rules;
    g_st.target.mpcbb_block_secure = block_secure;
    g_st.target.idau_nsc = stm32h5_idau_nsc;
    CHECK(old_rules);
    return 0;
}

static void reset_cpu(struct mm_cpu *cpu, enum mm_sec_state sec)
{
    memset(cpu, 0, sizeof(*cpu));
    cpu->sec_state = sec;
    cpu->mode = MM_THREAD;
    cpu->msp_s = S(SRAM) + 0x400u;
    cpu->msp_ns = SRAM + 0x800u;
    cpu->r[13] = mm_cpu_get_active_sp(cpu);
}

static int test_state_changes(void)
{
    static struct mm_cpu cpu;

    CHECK(setup());
    reset_cpu(&cpu, MM_SECURE);
    mm_tz_exec_blxns(&cpu, g_scs, FLASH + 0x1000u, S(FLASH) + 0x101u);
    CHECK(cpu.sec_state == MM_NONSECURE && cpu.r[15] == FLASH + 0x1001u && no_fault());
    reset_cpu(&cpu, MM_SECURE);
    mm_tz_exec_bxns(&cpu, g_scs, FLASH + 0x1000u);
    CHECK(cpu.sec_state == MM_NONSECURE && no_fault());
    reset_cpu(&cpu, MM_SECURE);
    mm_tz_exec_blxns(&cpu, g_scs, 0x0C001000u, 0x0C000101u);
    CHECK(cpu.sec_state == MM_SECURE && g_scs->securefault_pending);
    clear_faults();

    reset_cpu(&cpu, MM_NONSECURE);
    mm_tz_exec_sg(&cpu, g_scs, 0x0C002000u);
    CHECK(cpu.sec_state == MM_SECURE && no_fault());
    reset_cpu(&cpu, MM_NONSECURE);
    mm_tz_exec_sg(&cpu, g_scs, FLASH + 0x2000u);
    CHECK(cpu.sec_state == MM_NONSECURE && g_scs->securefault_pending);
    clear_faults();

    g_scs->sau_ctrl = 0u;
    reset_cpu(&cpu, MM_SECURE);
    mm_tz_exec_blxns(&cpu, g_scs, FLASH + 0x1000u, 0x0C000101u);
    CHECK(cpu.sec_state == MM_SECURE && g_scs->securefault_pending);
    clear_faults();

    /* TT shows the SAU and the IDAU, not the TZSC (USART3) or the MPCBB. */
    g_scs->sau_ctrl = SAU_ALLNS;
    s_wr(TZSC_SEC(1u), 1u << 14);
    reset_cpu(&cpu, MM_SECURE);
    CHECK((mm_tt_resp(&cpu, g_scs, 0x40004800u, MM_FALSE, MM_FALSE) & (1u << 22)) == 0u);
    CHECK((mm_tt_resp(&cpu, g_scs, 0x50004800u, MM_FALSE, MM_FALSE) & (1u << 22)) != 0u);
    CHECK((mm_tt_resp(&cpu, g_scs, SRAM, MM_FALSE, MM_FALSE) & (1u << 22)) == 0u);
    CHECK(no_flag());
    return 0;
}

/* ---- Tests: peripherals ---- */

struct periph {
    const char *name;
    mm_u32 addr;                /* a read/write register */
    mm_u32 value;
    mm_u32 reg;                 /* SECCFGRn and SRn */
    mm_u32 bit;
    mm_u32 parts;
};

static const struct periph g_periph[] = {
    { "TIM2",    0x4000002Cu, 0x1234u, 1u,  0u, PALL },
    { "TIM3",    0x4000042Cu, 0x1234u, 1u,  1u, PALL },
    { "TIM4",    0x4000082Cu, 0x1234u, 1u,  2u, PALL },
    { "TIM5",    0x40000C2Cu, 0x1234u, 1u,  3u, PALL },
    { "USART2",  0x4000440Cu, 0x0055u, 1u, 13u, PALL },
    { "USART3",  0x4000480Cu, 0x0055u, 1u, 14u, PALL },
    { "UART4",   0x40004C0Cu, 0x0055u, 1u, 15u, PALL },
    { "UART5",   0x4000500Cu, 0x0055u, 1u, 16u, PALL },
    { "USART6",  0x4000640Cu, 0x0055u, 1u, 21u, PALL },
    { "USART10", 0x4000680Cu, 0x0055u, 1u, 22u, P563 | P5F4 },
    { "USART11", 0x40006C0Cu, 0x0055u, 1u, 23u, P563 | P5F4 },
    { "UART7",   0x4000780Cu, 0x0055u, 1u, 26u, P563 | P5F4 },
    { "UART8",   0x40007C0Cu, 0x0055u, 1u, 27u, P563 | P5F4 },
    { "UART9",   0x4000800Cu, 0x0055u, 1u, 28u, P563 | P5F4 },
    { "UART12",  0x4000840Cu, 0x0055u, 1u, 29u, P563 | P5F4 },
    { "USART1",  0x4001380Cu, 0x0055u, 2u, 11u, PALL },
    { "LPUART1", 0x4400240Cu, 0x0055u, 2u, 25u, PALL },
    { "ADC3",    0x4202D814u, 0x0005u, 3u,  6u, P5F4 },
    { "ADC1",    0x42028014u, 0x0005u, 3u, 14u, PALL },
    { "AES",     0x420C0020u, 0x5A5Au, 3u, 16u, P533 | P5F4 },
    { "HASH",    0x420C0420u, 0x0003u, 3u, 17u, PALL },
    { "RNG",     0x420C0810u, 0x5A5Au, 3u, 18u, PALL },
    { "SAES",    0x420C0C20u, 0x5A5Au, 3u, 19u, P533 | P5F4 },
    { "PKA",     0x420C2000u, 0x0001u, 3u, 20u, PALL },
    { "WWDG",    0x40002C04u, 0x0055u, 1u,  9u, P563 | P5F4 },
    { "IWDG",    0x40003008u, 0x0055u, 1u, 10u, PALL },
    { "SPI2",    0x40003808u, 0x0007u, 1u, 11u, PALL },
    { "SPI3",    0x40003C08u, 0x0007u, 1u, 12u, PALL },
    { "I2C1",    0x40005410u, 0x1234u, 1u, 17u, PALL },
    { "I2C2",    0x40005810u, 0x1234u, 1u, 18u, PALL },
    { "CRS",     0x40006004u, 0x1234u, 1u, 20u, PALL },
    { "UCPD1",   0x4000DC00u, 0x0055u, 2u,  2u, PALL },
    { "SPI1",    SPI1_CFG1,   0x0007u, 2u,  9u, PALL },
    { "SPI4",    0x40014C08u, 0x0007u, 2u, 15u, PALL },
    { "SPI6",    0x40015008u, 0x0007u, 2u, 16u, P563 | P5F4 },
    { "USB",     0x40016400u, 0x1234u, 2u, 19u, P563 | P533 },
    { "USB end", 0x40016BFCu, 0x1234u, 2u, 19u, P563 | P533 },
    { "SPI5",    0x44002008u, 0x0007u, 2u, 24u, P563 | P5F4 },
    { "I2C3",    0x44002810u, 0x1234u, 2u, 26u, PALL },
    { "I2C4",    0x44002C10u, 0x1234u, 2u, 27u, P563 | P5F4 },
    { "ETH end", 0x400291ECu, 0x1234u, 3u, 11u, P563 | P5F4 },
    { "ETH",     0x40028008u, 0x1234u, 3u, 11u, P563 | P5F4 },
    { "ICACHE",  0x40030400u, 0x0004u, 3u, 12u, PALL },
    { "DCACHE1", 0x40031400u, 0x0001u, 3u, 13u, PALL }
};

static int periph_checks(const struct periph *p)
{
    const mm_u32 reg = p->reg;
    mm_u8 bytes[4];
    int who;

    s_wr(p->addr, p->value);
    CHECK(s_rd(p->addr) == p->value);
    g_who = MM_NONSECURE;
    CHECK(n_rd(p->addr) == p->value && no_flag());

    s_wr(TZSC_SEC(p->reg), 1u << p->bit);
    for (who = 0; who < 2; ++who) {
        g_who = who == 0 ? MM_NONSECURE : MM_SECURE;
        CHECK(n_rd(p->addr) == 0u && only_flag(reg, p->bit));
        CHECK(n_wr(p->addr, 0u) && only_flag(reg, p->bit));
    }
    CHECK(s_rd(p->addr) == p->value && no_flag());
    CHECK(dma_rd(MM_NONSECURE, S(p->addr)) == 0u && only_flag(reg, p->bit));
    CHECK(dma_rd(MM_SECURE, p->addr) == p->value && no_flag());

    mmio_set_active_sec(MM_NONSECURE);
    (void)mmio_bus_peek(&g_st.map.mmio, p->addr, 4u, bytes);
    mmio_set_active_sec(MM_SECURE);
    CHECK(no_flag());
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG);
    CHECK(acc_rd(MM_NONSECURE, p->addr) == p->value);
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_SPECULATIVE);
    CHECK(acc_rd(MM_NONSECURE, p->addr) == 0u);
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
    CHECK(no_flag() && no_fault());
    s_wr(TZSC_SEC(p->reg), 0u);
    return 0;
}

/* The bit of a peripheral that the part does not have protects nothing. */
static int absent_periph_checks(const struct periph *p)
{
    const mm_u32 before = n_rd(p->addr);

    if (((g_part->events[p->reg - 1u] >> p->bit) & 1u) != 0u) {
        return 0;
    }
    s_wr(TZSC_SEC(p->reg), 1u << p->bit);
    CHECK(n_rd(p->addr) == before && no_flag() && no_fault());
    s_wr(TZSC_SEC(p->reg), 0u);
    return 0;
}

static int test_peripherals(void)
{
    static const mm_u32 enr[] = { 0x88u, 0x9Cu, 0xA4u, 0xA8u };
    size_t i;

    CHECK(setup());
    clocks_on();
    for (i = 0u; i < sizeof(enr) / sizeof(enr[0]); ++i) {
        s_wr(RCC(enr[i]), ALL);
        (void)acc_wr(MM_SECURE, RCC(enr[i]), ALL);
    }
    s_wr(0x40003000u, 0x5555u);         /* IWDG write access */
    for (i = 0u; i < sizeof(g_periph) / sizeof(g_periph[0]); ++i) {
        const struct periph *p = &g_periph[i];
        int rc = (p->parts & g_part->id) != 0u ? periph_checks(p) : absent_periph_checks(p);

        if (rc != 0) {
            printf("  %s\n", g_periph[i].name);
            return 1;
        }
    }
    if (((g_part->events[2] >> 11) & 1u) != 0u) {
        s_wr(TZSC_SEC(3u), 1u << 11);
        CHECK(n_rd(0x40028000u - 2u) == 0u && only_flag(3u, 11u));
    }
    return 0;
}

static int test_gpdma(void)
{
    mm_u32 n;

    CHECK(setup());
    for (n = 0u; n < 4u; ++n) {
        const mm_u32 base = GPDMA(n & 1u);
        g_who = n < 2u ? MM_NONSECURE : MM_SECURE;
        s_wr(base, 1u);
        CHECK(n_rd(base + 0x10u) == 0u && only_flag(4u, n & 1u));
        CHECK(n_wr(base + 0x08u, 1u) && only_flag(4u, n & 1u) && s_rd(base + 0x08u) == 0u);
        s_wr(base + GPDMA_SAR(0u), 0x1234u);
        CHECK(n_rd(base + GPDMA_SAR(0u)) == 0u && only_flag(4u, n & 1u));
        CHECK(n_wr(base + GPDMA_SAR(0u), 0u) && only_flag(4u, n & 1u));
        CHECK(s_rd(base + GPDMA_SAR(0u)) == 0x1234u);
        CHECK(n_wr(base, 0u) && only_flag(4u, n & 1u));
        CHECK(n_rd(base) == 1u);
        CHECK(n_wr(base + GPDMA_SAR(1u), 0x5678u) && n_rd(base + GPDMA_SAR(1u)) == 0x5678u);
        CHECK(no_flag());
        (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG);
        CHECK(n_rd(base + GPDMA_SAR(0u)) == 0x1234u);
        (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_SPECULATIVE);
        CHECK(n_rd(base + GPDMA_SAR(0u)) == 0u);
        (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
        CHECK(no_flag());
    }
    return 0;
}

static int backup_checks(void)
{
    /* RTC: SEC protects every register globally, but the calendar stays readable. */
    s_wr(RTC(0x40u), 0x11u);
    s_wr(RTC(0x20u), 1u << 15);
    CHECK(n_rd(RTC(0x40u)) == 0u && only_flag(4u, EV_RTC));
    CHECK(n_wr(RTC(0x40u), 0x22u) && only_flag(4u, EV_RTC));
    CHECK(s_rd(RTC(0x40u)) == 0x11u);
    CHECK(n_wr(RTC(0x20u), 0u) && only_flag(4u, EV_RTC));
    CHECK(n_rd(RTC(0x20u)) == 1u << 15);
    (void)n_rd(RTC(0x04u));
    CHECK(n_wr(RTC(0x24u), 0xCAu));
    CHECK(no_flag());
    /* ALRASEC hides single bits of RTC_CR. */
    s_wr(RTC(0x20u), 1u);
    (void)n_rd(RTC(0x18u));
    CHECK(n_wr(RTC(0x18u), 1u << 8) && no_flag());
    s_wr(RTC(0x20u), 0u);

    /* TAMP: BKP0R to BKP3R are Secure. */
    s_wr(BKP(0u), 6u);
    s_wr(TAMP(0x20u), 4u);
    CHECK(n_rd(BKP(0u)) == 0u && only_flag(4u, EV_TAMP));
    CHECK(n_wr(BKP(0u), 7u) && only_flag(4u, EV_TAMP));
    CHECK(s_rd(BKP(0u)) == 6u && n_rd(TAMP(0x20u)) == 4u);
    CHECK(n_wr(BKP(4u), 8u) && n_rd(BKP(4u)) == 8u && no_flag());
    s_wr(TAMP(0x20u), 0u);

    s_wr(PWR(0x100u), 1u << 14);
    CHECK(n_rd(PWR(0x100u)) == 1u << 14 && no_flag());
    CHECK(n_wr(PWR(0x100u), 0u) && only_flag(4u, EV_PWR));
    CHECK(s_rd(PWR(0x100u)) == 1u << 14);
    CHECK(n_rd(PWR(0x24u)) == 0u && n_wr(PWR(0x24u), 0u) && no_flag());
    CHECK(s_rd(PWR(0x24u)) == 1u);
    s_wr(PWR(0x100u), 0u);

    s_wr(RCC(0x110u), 1u << 3);
    CHECK(n_wr(RCC(0x110u), 0u) && only_flag(4u, EV_RCC));
    CHECK(s_rd(RCC(0x110u)) == 1u << 3);
    s_wr(RCC(0xF0u), 1u << 26);
    CHECK((n_rd(RCC(0xF0u)) & (1u << 26)) == 0u);
    CHECK(n_wr(RCC(0xF0u), 0u) && (s_rd(RCC(0xF0u)) & (1u << 26)) != 0u && no_flag());
    s_wr(RCC(0x110u), 0u);
    g_scs->sau_ctrl = 0u;
    CHECK(acc_wr(MM_SECURE, RCC(0x110u), 1u << 3) && s_rd(RCC(0x110u)) == 1u << 3);
    CHECK(acc_rd(MM_SECURE, RCC(0x110u)) == 1u << 3);
    s_wr(RCC(0x110u), 0u);
    CHECK(acc_rd(MM_SECURE, RCC(0x110u)) == 0u && no_flag());
    g_scs->sau_ctrl = SAU_ALLNS;

    s_wr(MPCWM4_ACFGR, 0u);
    s_wr(BKPSRAM + 0x40u, 0x40404040u);
    CHECK(rw_blocked(g_who, BKPSRAM + 0x40u, EV_BKPSRAM));
    s_wr(MPCWM4_AR, (1u << 16) | 2u);
    s_wr(MPCWM4_ACFGR, 1u);
    CHECK(n_rd(BKPSRAM + 0x40u) == 0x40404040u && no_flag());
    CHECK(n_rd(BKPSRAM + 0x60u) == 0u && only_flag(4u, EV_BKPSRAM));
    CHECK(no_fault());
    return 0;
}

static int test_backup_blocks(void)
{
    CHECK(setup());
    clocks_on();
    if (backup_checks() != 0) {
        return 1;
    }
    g_who = MM_SECURE;
    return backup_checks();
}

/* Secured pins raise no event, and no Non-secure write reaches them. */
static int gpio_checks(void)
{
    CHECK(setup());
    clocks_on();
    s_wr(GPIOA(0x30u), 0u);
    s_wr(GPIOA(0x20u), 0x21u);
    s_wr(GPIOA(0x14u), 1u);
    s_wr(GPIOA(0x2Cu), 1u);
    s_wr(GPIOA(0x30u), 0x0101u);
    CHECK(n_rd(GPIOA(0x20u)) == 0x20u);
    CHECK(n_wr(GPIOA(0x14u), 2u) && s_rd(GPIOA(0x14u)) == 3u && n_rd(GPIOA(0x14u)) == 2u);
    CHECK(mm_memmap_write(&g_st.map, MM_NONSECURE, GPIOA(0x1Au), 2u, 3u));
    CHECK(s_rd(GPIOA(0x14u)) == 1u);
    CHECK(n_wr(GPIOA(0x2Cu), 2u) && s_rd(GPIOA(0x2Cu)) == 3u);
    CHECK(n_wr(GPIOA(0x1Cu), 3u) && s_rd(GPIOA(0x1Cu)) == 2u);
    CHECK(n_wr(GPIOA(0x30u), 0u));
    CHECK(mm_memmap_write(&g_st.map, MM_NONSECURE, GPIOA(0x31u), 1u, 0u));
    CHECK(s_rd(GPIOA(0x30u)) == 0x0101u);
    CHECK(no_flag() && no_fault());
    return 0;
}

static int test_gpio(void)
{
    if (gpio_checks() != 0) {
        return 1;
    }
    /* Secure code makes a Non-secure transaction through the Non-secure alias,
     * and a Secure one while the SAU calls that alias Secure. */
    g_who = MM_SECURE;
    s_wr(GPIOA(0x14u), 0u);
    CHECK(n_wr(GPIOA(0x14u), 3u) && s_rd(GPIOA(0x14u)) == 2u);
    CHECK((n_rd(GPIOA(0x20u)) & 1u) == 0u);
    g_scs->sau_ctrl = 0u;
    CHECK(n_wr(GPIOA(0x14u), 3u) && s_rd(GPIOA(0x14u)) == 3u && n_rd(GPIOA(0x14u)) == 3u);
    CHECK(n_wr(GPIOA(0x30u), 0x0200u) && s_rd(GPIOA(0x30u)) == 0x0200u);
    CHECK(no_flag() && no_fault());
    return 0;
}

/* Sectors 0 and 1 of bank 1 are Secure, see main(). */
static int test_flash(void)
{
    const mm_u32 ns = FLASH + 0x4000u;
    int who;

    CHECK(setup());
    memset(g_st.storage.flash, 0x5A, 0x8000u);
    memset(g_st.storage.flash + 0x104u, 0xE9, 4u);
    g_st.storage.flash[0x104] = 0x7Fu;
    g_st.storage.flash[0x106] = 0x7Fu;
    CHECK(only_sg_enters(0x0C000100u));
    for (who = 0; who < 2; ++who) {
        g_who = who == 0 ? MM_NONSECURE : MM_SECURE;
        CHECK(n_rd(ns) == 0x5A5A5A5Au && no_flag());
        CHECK(n_rd(FLASH) == 0u && only_flag(4u, EV_FLASH));
        CHECK(n_wr(FLASH, 0u) && only_flag(4u, EV_FLASH));
    }
    CHECK(dbg_rd(FLASH) == 0x5A5A5A5Au && no_flag());
    CHECK(acc_rd(MM_SECURE, 0x0C000000u) == 0x5A5A5A5Au && no_flag());
    CHECK(acc_rd(MM_SECURE, 0x0C004000u) == 0u && only_flag(4u, EV_FLASH));
    CHECK(dma_rd(MM_NONSECURE, 0x0C000000u) == 0u && only_flag(4u, EV_FLASH));
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_SPECULATIVE);
    CHECK(n_rd(FLASH) == 0u);
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
    CHECK(no_flag() && no_fault());
    return 0;
}

#define FLASH_KEY1    0x45670123u
#define FLASH_KEY2    0xCDEF89ABu
#define FLASH_NSKEYR  FLASHR(0x04u)
#define FLASH_SECKEYR FLASHR(0x08u)
#define FLASH_NSSR    FLASHR(0x20u)
#define FLASH_SECSR   FLASHR(0x24u)
#define FLASH_NSCR    FLASHR(0x28u)
#define FLASH_SECCR   FLASHR(0x2Cu)
#define FLASH_NSCCR   FLASHR(0x30u)
#define FLASH_SECCCR  FLASHR(0x34u)
#define CR_PG         (1u << 1)
#define CR_ERASE(n)   ((1u << 2) | (1u << 5) | ((n) << 6))
#define CR_BANK_ERASE ((1u << 3) | (1u << 5))
#define SR_WRPERR     (1u << 17)
#define SECTOR        0x2000u

static mm_bool flash_refused(mm_u32 sr, mm_u32 ccr)
{
    mm_bool ok = (s_rd(sr) & SR_WRPERR) != 0u;

    s_wr(ccr, SR_WRPERR);
    return ok && only_flag(4u, EV_FLASH);
}

static mm_bool flash_done(mm_u32 sr)
{
    return (s_rd(sr) & SR_WRPERR) == 0u && no_flag();
}

static mm_bool program(enum mm_sec_state cpu, mm_u32 addr, mm_u32 v)
{
    mm_u32 i;

    for (i = 0u; i < 16u; i += 4u) {
        if (!acc_wr(cpu, addr + i, v)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

/* RM0481 tables 60 and 61: each control register changes only the sectors of its
 * own security. Sectors 0 and 1 of bank 1 are Secure. */
static int test_flash_operations(void)
{
    const mm_u8 *mem = g_st.storage.flash;

    CHECK(setup());
    memset(g_st.storage.flash, 0x5A, 4u * SECTOR);
    s_wr(FLASH_NSKEYR, FLASH_KEY1);
    s_wr(FLASH_NSKEYR, FLASH_KEY2);
    s_wr(FLASH_SECKEYR, FLASH_KEY1);
    s_wr(FLASH_SECKEYR, FLASH_KEY2);

    CHECK(n_wr(FLASH_NSCR, CR_ERASE(1u)) && flash_refused(FLASH_NSSR, FLASH_NSCCR));
    CHECK(n_wr(FLASH_NSCR, CR_BANK_ERASE) && flash_refused(FLASH_NSSR, FLASH_NSCCR));
    CHECK(mem[SECTOR] == 0x5Au && mem[2u * SECTOR] == 0x5Au);
    s_wr(FLASH_SECCR, CR_ERASE(2u));
    CHECK(flash_refused(FLASH_SECSR, FLASH_SECCCR) && mem[2u * SECTOR] == 0x5Au);
    CHECK(n_wr(FLASH_NSCR, CR_ERASE(2u)) && flash_done(FLASH_NSSR));
    CHECK(mem[2u * SECTOR] == 0xFFu && mem[2u * SECTOR - 1u] == 0x5Au);
    s_wr(FLASH_SECCR, CR_ERASE(1u));
    CHECK(flash_done(FLASH_SECSR) && mem[SECTOR] == 0xFFu && mem[SECTOR - 1u] == 0x5Au);

    s_wr(FLASH_NSCR, CR_PG);
    s_wr(FLASH_SECCR, CR_PG);
    CHECK(n_wr(FLASH + SECTOR, 0u) && flash_refused(FLASH_NSSR, FLASH_NSCCR));
    s_wr(FLASH_SECCR, CR_PG);
    CHECK(acc_wr(MM_SECURE, 0x0C000000u + 2u * SECTOR, 0u));
    CHECK(flash_refused(FLASH_SECSR, FLASH_SECCCR));
    CHECK(mem[SECTOR] == 0xFFu && mem[2u * SECTOR] == 0xFFu);

    /* A refused write also empties the write buffer. */
    CHECK(n_wr(FLASH + 2u * SECTOR, 0x11111111u) && (s_rd(FLASH_NSSR) & 2u) != 0u);
    CHECK(n_wr(FLASH + SECTOR, 0u) && (s_rd(FLASH_NSSR) & 2u) == 0u);
    CHECK(flash_refused(FLASH_NSSR, FLASH_NSCCR));
    CHECK(program(MM_NONSECURE, FLASH + 2u * SECTOR, 0x22222222u) && flash_done(FLASH_NSSR));
    CHECK(program(MM_SECURE, 0x0C000000u + SECTOR, 0x33333333u) && flash_done(FLASH_SECSR));
    CHECK(mem[2u * SECTOR] == 0x22u && mem[SECTOR] == 0x33u && no_fault());

    /* A read across the watermark: each side refuses. */
    CHECK(n_rd(FLASH + 2u * SECTOR - 2u) == 0u && only_flag(4u, EV_FLASH));
    CHECK(acc_rd(MM_SECURE, 0x0C000000u + 2u * SECTOR - 2u) == 0u && only_flag(4u, EV_FLASH));
    CHECK(n_rd(FLASH + 2u * SECTOR) == 0x22222222u && no_flag());

    s_wr(FLASH_SECCR, CR_PG);
    CHECK(acc_wr(MM_SECURE, 0x0C000000u + 2u * SECTOR - 2u, 0u));
    CHECK(flash_refused(FLASH_SECSR, FLASH_SECCCR));

    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG);
    CHECK(program(MM_NONSECURE, FLASH + SECTOR + 0x10u, 0x44444444u));
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
    CHECK(mem[SECTOR + 0x10u] == 0x44u && flash_done(FLASH_NSSR));
    return 0;
}

/* A Non-secure read gives 0, and both accesses report. */
static mm_bool hidden(mm_u32 addr, mm_u32 ev)
{
    return n_rd(addr) == 0u && only_flag(4u, ev) && n_wr(addr, ALL) && only_flag(4u, ev) && no_fault();
}

static int test_flash_registers(void)
{
    static const mm_u32 secure[] = {
        0x08u, 0x14u, 0x24u, 0x2Cu, 0x34u, 0x44u, 0x88u, 0x8Cu, 0xE4u, 0x1E4u, 0xA0u, 0x1A0u
    };
    static const mm_u32 nonsecure[] = {
        0x00u, 0x04u, 0x18u, 0x1Cu, 0x20u, 0x28u, 0x3Cu, 0x40u, 0x50u, 0x68u, 0x9Cu, 0xE0u, 0xE8u,
        0xF8u, 0x100u, 0x1E0u
    };
    mm_u32 v = FAULT;
    size_t i;

    CHECK(setup());
    for (i = 0u; i < sizeof(secure) / sizeof(secure[0]); ++i) {
        CHECK(hidden(FLASHR(secure[i]), EV_FLASH_REG));
    }
    for (i = 0u; i < sizeof(nonsecure) / sizeof(nonsecure[0]); ++i) {
        CHECK(n_rd(FLASHR(nonsecure[i])) == s_rd(FLASHR(nonsecure[i])) && no_flag());
    }
    CHECK(secure_only(FLASHR(0xA0u), 0x5u, EV_FLASH_REG));
    if (g_part->id != P533) {
        CHECK(secure_only(FLASHR(0xACu), 0x5u, EV_FLASH_REG));
    }
    CHECK(mm_memmap_read(&g_st.map, MM_NONSECURE, FLASHR(0x2Eu), 1u, &v) && (v & 0xFFu) == 0u);
    CHECK(only_flag(4u, EV_FLASH_REG));
    CHECK(dbg_rd(FLASHR(0xA0u)) == 5u && no_flag());
    CHECK(n_rd(FLASHR(0x22u)) == 0u && only_flag(4u, EV_FLASH_REG));
    CHECK(n_wr(FLASHR(0x9Eu), 0u) && only_flag(4u, EV_FLASH_REG) && s_rd(FLASHR(0xA0u)) == 5u);
    CHECK(n_wr(FLASHR(0xA2u), 0u) && only_flag(4u, EV_FLASH_REG));

    /* Only a Secure transaction unlocks SECCR. */
    CHECK((s_rd(FLASHR(0x2Cu)) & 1u) != 0u);
    (void)n_wr(FLASHR(0x08u), 0x45670123u);
    (void)n_wr(FLASHR(0x08u), 0xCDEF89ABu);
    CHECK((s_rd(FLASHR(0x2Cu)) & 1u) != 0u && only_flag(4u, EV_FLASH_REG));
    s_wr(FLASHR(0x08u), 0x45670123u);
    s_wr(FLASHR(0x08u), 0xCDEF89ABu);
    CHECK((s_rd(FLASHR(0x2Cu)) & 1u) == 0u && no_flag());
    return 0;
}

static int test_exti(void)
{
    mm_u32 v = FAULT;

    CHECK(setup());
    CHECK(n_wr(EXTI(0x00u), 0x3u) && s_rd(EXTI(0x00u)) == 0x3u && no_flag());
    CHECK(seccfgr_rules(EXTI(0x14u), 0x2u, EV_EXTI));
    CHECK(seccfgr_rules(EXTI(0x34u), 0x1u, EV_EXTI));
    CHECK(hidden(EXTI(0x70u), EV_EXTI) && s_rd(EXTI(0x70u)) == 0u);

    /* Input 1 is Secure: its bits are hidden, without an event. */
    CHECK(n_rd(EXTI(0x00u)) == 0x1u);
    CHECK(n_wr(EXTI(0x00u), 0x4u) && s_rd(EXTI(0x00u)) == 0x6u);
    CHECK(n_wr(EXTI(0x18u), 0xFu) && s_rd(EXTI(0x18u)) == 0xDu && n_rd(EXTI(0x18u)) == 0xDu);
    s_wr(EXTI(0x60u), 0x04030201u);
    CHECK(n_rd(EXTI(0x60u)) == 0x04030001u);
    CHECK(n_wr(EXTI(0x60u), 0u) && s_rd(EXTI(0x60u)) == 0x0200u);
    CHECK(mm_memmap_write(&g_st.map, MM_NONSECURE, EXTI(0x61u), 1u, 7u));
    CHECK(mm_memmap_read(&g_st.map, MM_NONSECURE, EXTI(0x61u), 1u, &v) && (v & 0xFFu) == 0u);
    CHECK(s_rd(EXTI(0x60u)) == 0x0200u);
    s_wr(EXTI(0x64u), 0x1111u);
    CHECK(n_rd(EXTI(0x64u)) == 0x1111u);
    s_wr(EXTI(0x80u), 0x3u);
    CHECK(n_rd(EXTI(0x80u)) == 0x1u && n_wr(EXTI(0x80u), 0u) && s_rd(EXTI(0x80u)) == 0x2u);
    s_wr(EXTI(0x90u), 0x3u);
    CHECK(n_rd(EXTI(0x90u)) == 0x2u);
    CHECK(n_wr(EXTI(0x08u), 0x3u) && s_rd(EXTI(0x0Cu)) == 0x1u);
    s_wr(EXTI(0x08u), 0x2u);
    CHECK(s_rd(EXTI(0x0Cu)) == 0x3u && n_rd(EXTI(0x0Cu)) == 0x1u);
    CHECK(n_wr(EXTI(0x0Cu), 0x3u) && s_rd(EXTI(0x0Cu)) == 0x2u);
    CHECK(n_rd(EXTI(0x7Eu)) == 0u && n_rd(EXTI(0x12u)) == 0u);
    v = s_rd(EXTI(0x00u));
    CHECK(n_wr(EXTI(0x02u), ALL) && s_rd(EXTI(0x00u)) == v && s_rd(EXTI(0x04u)) == 0u);

    /* Bank 2: input 32 is Secure. The PRIVCFGR reads as it is. */
    s_wr(EXTI(0x20u), 0x3u);
    CHECK(n_rd(EXTI(0x20u)) == 0x2u && n_wr(EXTI(0x20u), 0u) && s_rd(EXTI(0x20u)) == 0x1u);
    s_wr(EXTI(0x18u), 0xFu);
    CHECK(n_rd(EXTI(0x18u)) == 0xFu);
    s_wr(EXTI(0x18u), 0xDu);
    CHECK(no_flag() && no_fault());

    s_wr(EXTI(0x70u), 1u);
    s_wr(EXTI(0x70u), 0u);
    s_wr(EXTI(0x14u), 0u);
    s_wr(EXTI(0x18u), 0u);
    CHECK(s_rd(EXTI(0x70u)) == 1u && s_rd(EXTI(0x14u)) == 0x2u && s_rd(EXTI(0x18u)) == 0xDu);
    CHECK(no_flag() && hidden(EXTI(0x70u), EV_EXTI));
    CHECK(setup());
    CHECK(s_rd(EXTI(0x70u)) == 0u && s_rd(EXTI(0x14u)) == 0u);
    return 0;
}

static int test_sbs(void)
{
    static const mm_u32 always[] = { 0x34u, 0xA0u, 0x148u, 0x14Cu };
    static const mm_u32 selected[][2] = {   /* register, its SECCFGR bit */
        { 0x108u, 0u }, { 0x110u, 0u }, { 0x114u, 0u }, { 0x118u, 0u }, { 0x120u, 1u }, { 0x104u, 3u }
    };
    mm_u32 v = FAULT;
    size_t i;

    CHECK(setup());
    clocks_on();
    s_wr(RCC(0x8Cu), s_rd(RCC(0x8Cu)) | 2u);
    for (i = 0u; i < sizeof(always) / sizeof(always[0]); ++i) {
        CHECK(secure_only(SBS(always[i]), 0x5u, EV_SBS));
    }
    for (i = 0u; i < sizeof(selected) / sizeof(selected[0]); ++i) {
        mm_u32 addr = SBS(selected[i][0]);

        CHECK(secure_only(SBS(0xC0u), 0xBu & ~(1u << selected[i][1]), EV_SBS));
        CHECK(n_wr(addr, 0x6u) && s_rd(addr) == 0x6u && n_rd(addr) == 0x6u && no_flag());
        s_wr(SBS(0xC0u), 1u << selected[i][1]);
        CHECK(secure_only(addr, 0x5u, EV_SBS));
    }
    CHECK(n_wr(SBS(0x10u), 0x5u) && n_rd(SBS(0x10u)) == 0x5u);

    /* An access across the edge of a Secure register. */
    s_wr(SBS(0x34u), 0x55u);
    CHECK(n_rd(SBS(0x32u)) == 0u && only_flag(4u, EV_SBS));
    CHECK(n_wr(SBS(0x32u), ALL) && only_flag(4u, EV_SBS) && s_rd(SBS(0x34u)) == 0x55u);
    CHECK(n_rd(SBS(0x36u)) == 0u && only_flag(4u, EV_SBS));

    /* PMCR follows the ports and the Ethernet MAC, bit by bit. */
    CHECK(n_wr(SBS(0x100u), 0x008F0000u) && s_rd(SBS(0x100u)) == 0x008F0000u);
    s_wr(GPIOB_SECCFGR, 1u << 7);
    CHECK(n_rd(SBS(0x100u)) == 0x008D0000u);
    s_wr(TZSC_SEC(3u), 1u << 11);
    CHECK(n_rd(SBS(0x100u)) == 0x000D0000u);
    CHECK(mm_memmap_read(&g_st.map, MM_NONSECURE, SBS(0x102u), 1u, &v) && (v & 0xFFu) == 0x0Du);
    CHECK(n_rd(SBS(0xFEu)) == 0u && no_flag());
    CHECK(n_rd(SBS(0x102u)) == 0u && only_flag(4u, EV_SBS));
    CHECK(n_wr(SBS(0xFEu), ALL) && s_rd(SBS(0x100u)) == 0x008F0000u);
    CHECK(n_wr(SBS(0x100u), 0u) && s_rd(SBS(0x100u)) == 0x00820000u);
    CHECK(no_flag() && no_fault());
    return 0;
}

static int test_otfdec(void)
{
    /* The H563 has no OTFDEC, so its flag cannot be set. */
    const mm_u32 reg = ((g_part->events[3] >> EV_OTFDEC1) & 1u) != 0u ? 4u : 0u;

    CHECK(setup());
    s_wr(OTFDEC_R1START, 0x90000000u);
    CHECK(n_rd(OTFDEC_R1START) == 0x90000000u && no_flag());
    CHECK(n_wr(OTFDEC_R1START, 0u) && only_flag(reg, EV_OTFDEC1));
    CHECK(s_rd(OTFDEC_R1START) == 0x90000000u && no_fault());
    return 0;
}

/* ---- Tests: accesses that raise no event ---- */

static int test_access_modes(void)
{
    mm_u32 sec;
    mm_u32 v = 0u;

    CHECK(setup());
    sec = split_bank(0u) + BLOCK;
    CHECK(mm_memmap_access_mode() == MM_ACCESS_MODE_CPU && mm_memmap_events_enabled());
    mmio_set_peek_mode(MM_TRUE);
    CHECK(!mm_memmap_events_enabled());
    mmio_set_peek_mode(MM_FALSE);

    CHECK(mm_memmap_set_access_mode(MM_ACCESS_MODE_SPECULATIVE) == MM_ACCESS_MODE_CPU);
    CHECK(!mm_memmap_events_enabled());
    CHECK(n_rd(sec) == 0u);
    CHECK(!mm_memmap_fetch_read16(&g_st.map, MM_NONSECURE, sec, &v));
    CHECK(!mm_memmap_take_bus_error());
    (void)n_rd(TZIC_SR(1u));
    /* A look-ahead that the SAU refuses leaves no fault status. */
    CHECK(n_rd(S(sec)) == FAULT && no_fault());

    CHECK(mm_memmap_set_access_mode(MM_ACCESS_MODE_DEBUG) == MM_ACCESS_MODE_SPECULATIVE);
    CHECK(!mm_memmap_events_enabled());
    CHECK(n_rd(sec) == acc_rd(MM_SECURE, S(sec)) && n_rd(sec) != 0u);
    CHECK(mm_memmap_fetch_read16(&g_st.map, MM_NONSECURE, sec, &v));
    CHECK(mm_memmap_fetch_read16(&g_st.map, MM_NONSECURE, S(sec), &v));
    CHECK(n_rd(S(sec)) == FAULT && no_fault());
    CHECK(mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU) == MM_ACCESS_MODE_DEBUG);
    CHECK(no_flag());

    /* A bus master of unknown security passes the filter, but not the locks. */
    CHECK(mm_memmap_set_access_mode(MM_ACCESS_MODE_MASTER) == MM_ACCESS_MODE_CPU);
    CHECK(!mm_memmap_events_enabled() && mm_memmap_unfiltered());
    CHECK(n_rd(sec) != 0u && n_wr(sec, 0x5555u) && n_rd(sec) == 0x5555u);
    s_wr(BB_LOCK(0u), 2u);
    s_wr(BB_SEC(0u, 1u), 0u);
    CHECK(s_rd(BB_SEC(0u, 1u)) == ALL);
    (void)mm_memmap_set_access_mode(MM_ACCESS_MODE_CPU);
    CHECK(no_flag() && no_fault());

    /* The refetch in CPU mode reports. */
    CHECK(fetch_blocked(MM_NONSECURE, sec, 24u));
    return 0;
}

static int trustzone_off_checks(void)
{
    mm_u32 sec = SRAM + BLOCK;
    mm_u32 v = 0u;
    mm_u32 n;

    CHECK(n_wr(sec, 0x1234u) && n_rd(sec) == 0x1234u);
    CHECK(mm_memmap_fetch_read16(&g_st.map, MM_NONSECURE, sec, &v) && v == 0x1234u);
    for (n = 1u; n <= 3u; ++n) {
        CHECK(n_wr(TZSC_SEC(n), ALL) && n_rd(TZSC_SEC(n)) == 0u);
        CHECK(n_rd(TZSC_PRIV(n)) == 0u);
        CHECK(n_wr(TZSC_PRIV(n), 0x101u) && n_rd(TZSC_PRIV(n)) == 0x101u);
    }
    CHECK(n_rd(BB_SEC(0u, 0u)) == 0u);
    CHECK(n_wr(BB_SEC(0u, 0u), 0x55u) && n_rd(BB_SEC(0u, 0u)) == 0u);
    CHECK(n_rd(BB_PRIV(0u, 0u)) == 0u);
    CHECK(n_wr(BB_PRIV(0u, 0u), ALL) && n_rd(BB_PRIV(0u, 0u)) == ALL);
    CHECK(n_wr(TZIC_IER(4u), ALL) && n_rd(TZIC_IER(4u)) == 0u && n_rd(TZIC_SR(4u)) == 0u);
    CHECK(n_wr(TZIC_FCR(4u), ALL));
    CHECK(n_wr(TIM2_ARR, 0x77u) && n_rd(TIM2_ARR) == 0x77u);
    CHECK(n_wr(RCC(0x110u), ALL) && n_rd(RCC(0x110u)) == 0u);
    CHECK(n_wr(PWR(0x100u), ALL) && n_rd(PWR(0x100u)) == 0u);
    CHECK(n_wr(FLASHR(0xA0u), ALL) && n_rd(FLASHR(0xA0u)) == 0u && n_rd(FLASHR(0x2Cu)) == 0u);
    CHECK((n_rd(FLASHR(0x28u)) & 1u) != 0u);
    CHECK(n_wr(SBS(0xC0u), ALL) && n_rd(SBS(0xC0u)) == 0u);
    CHECK(n_wr(SBS(0x148u), ALL) && n_rd(SBS(0x148u)) == 0u);
    CHECK(n_wr(SBS(0x14Cu), 1u) && n_rd(SBS(0x14Cu)) == 1u);
    CHECK(n_wr(SBS(0x34u), 0x5u) && n_rd(SBS(0x34u)) == 0u);
    CHECK(n_wr(OTFDEC_R1START, 0x90000000u) && n_rd(OTFDEC_R1START) == 0x90000000u);
    CHECK(n_wr(SPI1_CFG1, 7u) && n_rd(SPI1_CFG1) == 7u);
    CHECK(no_fault());
    return 0;
}

static int test_trustzone_off(void)
{
    mm_bool (*block_secure)(int bank, mm_u32 block_index) = g_st.target.mpcbb_block_secure;
    int rc;

    CHECK(setup());
    g_scs->sau_ctrl = SAU_ENABLE | SAU_ALLNS;
    g_st.target.mpcbb_block_secure = 0;
    g_st.target.idau_nsc = 0;
    rc = trustzone_off_checks();
    g_st.target.mpcbb_block_secure = block_secure;
    g_st.target.idau_nsc = stm32h5_idau_nsc;
    g_scs->sau_ctrl = SAU_ALLNS;
    CHECK(rc == 0);
    CHECK(no_flag());
    CHECK(s_rd(TZSC_SEC(1u)) == 0u && s_rd(BB_SEC(0u, 0u)) == ALL && s_rd(TZIC_IER(4u)) == 0u);
    CHECK(!mm_nvic_is_pending(g_nvic, GTZC_IRQ));
    return 0;
}

struct test_case {
    const char *name;
    int (*fn)(void);
};

int main(void)
{
    static const struct test_case tests[] = {
        { "tzic_registers", test_tzic_registers },
        { "interrupt", test_interrupt },
        { "register_access", test_register_access },
        { "register_masks", test_register_masks },
        { "locks", test_locks },
        { "debug_writes", test_debug_writes },
        { "snapshot", test_snapshot },
        { "sram", test_sram },
        { "sram_dma", test_sram_dma },
        { "code_cache", test_code_cache },
        { "look_ahead", test_look_ahead },
        { "undo", test_undo },
        { "attribution", test_attribution },
        { "state_changes", test_state_changes },
        { "peripherals", test_peripherals },
        { "gpdma", test_gpdma },
        { "backup_blocks", test_backup_blocks },
        { "gpio", test_gpio },
        { "flash_registers", test_flash_registers },
        { "exti", test_exti },
        { "sbs", test_sbs },
        { "otfdec", test_otfdec },
        { "access_modes", test_access_modes },
        { "trustzone_off", test_trustzone_off },
        { "flash", test_flash },
        { "flash_operations", test_flash_operations }
    };
    int failures = 0;
    size_t p;
    size_t i;

    /* Option bytes: only the first reset takes them. */
    stm32h5_flash_set_secwm(0, 0u, 1u);
    stm32h5_flash_set_secwm(1, 1u, 0u);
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
        printf("stm32h5_gtzc_test: %d failures\n", failures);
        return 1;
    }
    printf("stm32h5_gtzc_test: ok\n");
    return 0;
}
