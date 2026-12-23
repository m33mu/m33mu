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

#include <string.h>
#include "stm32h5_gtzc.h"
#include "stm32h5_mmio.h"
#include "m33mu/memmap.h"

#define ALIAS_S_OFFSET    0x10000000u
#define TZSC_BASE         0x40032400u
#define TZIC_BASE         0x40032800u
#define MPCBB1_BASE       0x40032C00u
#define BLOCK_SIZE        0x400u

#define TZSC_CR           0x000u
#define TZSC_SECCFGR1     0x010u
#define TZSC_PRIVCFGR1    0x020u
#define TZSC_CFGR_COUNT   3u
#define TZSC_MPCWM1       0x040u
#define TZSC_MPCWM_STRIDE 0x010u
#define TZSC_END          0x090u
#define TZSC_LCK          (1u << 0)
#define MPCWM_SRLOCK      (1u << 1)
#define OCTOSPI2_MEM      (1u << 21)

#define TZIC_REGS         4u
#define TZIC_SR1          0x010u
#define TZIC_FCR1         0x020u

#define MPCBB_CR          0x000u
#define MPCBB_CFGLOCK1    0x010u
#define MPCBB_SECCFGR0    0x100u
#define MPCBB_PRIVCFGR0   0x200u
#define MPCBB_WORDS_MAX   32u
#define MPCBB_GLOCK       (1u << 0)
#define MPCBB_SRWILADIS   (1u << 31)
#define MPCBB_CR_MASK     0xC0000001u
#define MPCBB_BLOCK_SIZE  512u

struct mpcbb_state {
    mm_u32 cr;
    mm_u32 cfglock;
    mm_u32 seccfgr[MPCBB_WORDS_MAX];
    mm_u32 privcfgr_diff[MPCBB_WORDS_MAX];  /* PRIVCFGR ^ its reset value */
};

struct gtzc_state {
    mm_u32 tzsc[TZSC_END / 4u];
    mm_u32 ier[TZIC_REGS];
    mm_u32 sr[TZIC_REGS];
    mm_u32 irq_level;
    struct mpcbb_state mpcbb[STM32H5_MPCBB_MAX];
};

static struct gtzc_state g;
static const struct stm32h5_mmio_variant *g_part;
static struct mm_nvic *g_nvic;

/* MPCBBx_REG is the next bit. */
static const mm_u32 g_sram_event[STM32H5_MPCBB_MAX] = {
    STM32H5_GTZC_EVENT_SRAM1, STM32H5_GTZC_EVENT_SRAM2, STM32H5_GTZC_EVENT_SRAM3,
    STM32H5_GTZC_EVENT_SRAM4, STM32H5_GTZC_EVENT_SRAM5
};

/* ---- Events and interrupt ---- */

/* The line is high while an enabled flag is set. Its rise pends the interrupt;
 * the tick pends it again if it is still high after the handler or an ICPR write. */
static void irq_eval(void)
{
    mm_u32 active = 0u;
    mm_u32 i;

    for (i = 0u; i < TZIC_REGS; ++i) {
        active |= g.sr[i] & g.ier[i];
    }
    if (active != 0u && g.irq_level == 0u && g_nvic != 0) {
        mm_nvic_set_pending(g_nvic, STM32H5_GTZC_IRQ, MM_TRUE);
    }
    g.irq_level = active != 0u ? 1u : 0u;
}

void stm32h5_gtzc_illegal_access(mm_u32 event)
{
    mm_u32 word = event / 32u;
    mm_u32 bit = 1u << (event % 32u);

    if (g_part == 0 || word >= TZIC_REGS || (g_part->gtzc_events[word] & bit) == 0u ||
        !mm_memmap_events_enabled() || !stm32h5_trustzone_enabled()) {
        return;
    }
    g.sr[word] |= bit;
    irq_eval();
}

void stm32h5_gtzc_set_nvic(struct mm_nvic *nvic)
{
    g_nvic = nvic;
}

mm_bool stm32h5_gtzc_irq_due(void)
{
    return (g.irq_level != 0u && g_nvic != 0 &&
            !mm_nvic_is_active(g_nvic, STM32H5_GTZC_IRQ) &&
            !mm_nvic_is_pending(g_nvic, STM32H5_GTZC_IRQ)) ? MM_TRUE : MM_FALSE;
}

void stm32h5_gtzc_tick(void)
{
    if (stm32h5_gtzc_irq_due()) {
        mm_nvic_set_pending(g_nvic, STM32H5_GTZC_IRQ, MM_TRUE);
    }
}

mm_bool stm32h5_nonsecure_access(void)
{
    return (stm32h5_trustzone_enabled() &&
            stm32h5_access_sec(mmio_active_addr()) == MM_NONSECURE) ? MM_TRUE : MM_FALSE;
}

mm_bool stm32h5_gtzc_refuses(mm_u32 event)
{
    if (!stm32h5_nonsecure_access()) {
        return MM_FALSE;
    }
    stm32h5_gtzc_illegal_access(event);
    return MM_TRUE;
}

/* ---- TZSC and MPCBB registers ---- */

enum reg_kind {
    REG_RESERVED = 0,
    REG_SECURE_ONLY,
    REG_SECCFGR,
    REG_PRIVCFGR
};

struct reg_desc {
    enum reg_kind kind;
    mm_u32 *word;
    mm_u32 mask;
    mm_u32 set_only;
    mm_u32 flip;            /* value = *word ^ flip */
    mm_u32 secure_bits;     /* PRIVCFGR bits that Non-secure cannot write */
    mm_bool locked;
};

static mm_u32 size_mask(mm_u32 size_bytes)
{
    return size_bytes == 4u ? 0xFFFFFFFFu : (1u << (8u * size_bytes)) - 1u;
}

static mm_u32 extract(mm_u32 word, mm_u32 offset, mm_u32 size_bytes)
{
    mm_u32 lane = offset & 3u;

    if (lane + size_bytes > 4u) {
        return 0u;
    }
    return (word >> (8u * lane)) & size_mask(size_bytes);
}

static mm_bool debug_access(void)
{
    return mm_memmap_access_mode() == MM_ACCESS_MODE_DEBUG ? MM_TRUE : MM_FALSE;
}

/* Moves the value to its byte lanes. MM_FALSE for a narrow write, except from a
 * debugger or an undo, which write bytes. */
static mm_bool write_lanes(mm_u32 offset, mm_u32 size_bytes, mm_u32 *value, mm_u32 *lanes)
{
    mm_u32 lane = offset & 3u;

    if (lane + size_bytes > 4u || (size_bytes != 4u && !debug_access())) {
        return MM_FALSE;
    }
    *lanes = size_mask(size_bytes) << (8u * lane);
    *value = (*value << (8u * lane)) & *lanes;
    return MM_TRUE;
}

static mm_bool size_valid(mm_u32 offset, mm_u32 size_bytes)
{
    return (size_bytes != 0u && size_bytes <= 4u && offset + size_bytes <= BLOCK_SIZE) ?
           MM_TRUE : MM_FALSE;
}

static mm_u32 reg_read(const struct reg_desc *r, mm_u32 event)
{
    if (r->kind == REG_RESERVED || (r->kind == REG_SECURE_ONLY && stm32h5_gtzc_refuses(event)) ||
        (r->kind == REG_SECCFGR && !stm32h5_trustzone_enabled())) {
        return 0u;
    }
    return *r->word ^ r->flip;
}

/* MM_TRUE if the register changed. A debugger or an undo passes the locks. */
static mm_bool reg_write(const struct reg_desc *r, mm_u32 event, mm_u32 offset,
                         mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 set_only = debug_access() ? 0u : r->set_only;
    mm_u32 lanes = 0u;
    mm_u32 keep;
    mm_u32 old;

    if (r->kind == REG_RESERVED || (r->kind != REG_PRIVCFGR && stm32h5_gtzc_refuses(event)) ||
        (r->kind == REG_SECCFGR && !stm32h5_trustzone_enabled()) ||
        !write_lanes(offset, size_bytes, &value, &lanes) || (r->locked && !debug_access())) {
        return MM_FALSE;
    }
    keep = ~(r->mask & lanes);
    if (r->kind == REG_PRIVCFGR && stm32h5_nonsecure_access()) {
        keep |= r->secure_bits;
    }
    old = *r->word ^ r->flip;
    value = (old & (keep | set_only)) | (value & ~keep);
    *r->word = value ^ r->flip;
    return value != old ? MM_TRUE : MM_FALSE;
}

/* MPCWM5 comes with OCTOSPI2. */
static mm_u32 mpcwm_end(void)
{
    mm_u32 count = (g_part->gtzc_events[3] & OCTOSPI2_MEM) != 0u ? 5u : 4u;
    return TZSC_MPCWM1 + count * TZSC_MPCWM_STRIDE;
}

static struct reg_desc tzsc_reg(mm_u32 offset)
{
    struct reg_desc r;

    memset(&r, 0, sizeof(r));
    r.mask = 0xFFFFFFFFu;
    if (offset >= TZSC_END) {
        return r;
    }
    r.word = &g.tzsc[offset / 4u];
    r.locked = (g.tzsc[TZSC_CR / 4u] & TZSC_LCK) != 0u ? MM_TRUE : MM_FALSE;
    if (offset == TZSC_CR) {
        r.kind = REG_SECURE_ONLY;
        r.mask = TZSC_LCK;
        r.set_only = TZSC_LCK;
        r.locked = MM_FALSE;
    } else if (offset >= TZSC_SECCFGR1 && offset < TZSC_SECCFGR1 + 4u * TZSC_CFGR_COUNT) {
        r.kind = REG_SECCFGR;
    } else if (offset >= TZSC_PRIVCFGR1 && offset < TZSC_PRIVCFGR1 + 4u * TZSC_CFGR_COUNT) {
        r.kind = REG_PRIVCFGR;
        r.secure_bits = g.tzsc[(offset - TZSC_PRIVCFGR1 + TZSC_SECCFGR1) / 4u];
    } else if (offset >= TZSC_MPCWM1 && offset < mpcwm_end()) {
        r.kind = REG_SECURE_ONLY;
        r.locked = (g.tzsc[(offset & ~7u) / 4u] & MPCWM_SRLOCK) != 0u ? MM_TRUE : MM_FALSE;
    }
    return r;
}

static struct reg_desc mpcbb_reg(mm_u32 bank, mm_u32 offset)
{
    struct mpcbb_state *b = &g.mpcbb[bank];
    mm_u32 words = g_part->mpcbb_words[bank];
    mm_u32 idx = (offset % 0x100u) / 4u;
    struct reg_desc r;

    memset(&r, 0, sizeof(r));
    r.mask = 0xFFFFFFFFu;
    if (offset == MPCBB_CR) {
        r.kind = REG_SECURE_ONLY;
        r.word = &b->cr;
        r.mask = MPCBB_CR_MASK;
        r.set_only = MPCBB_GLOCK;
        r.locked = (b->cr & MPCBB_GLOCK) != 0u ? MM_TRUE : MM_FALSE;
    } else if (offset == MPCBB_CFGLOCK1) {
        r.kind = REG_SECURE_ONLY;
        r.word = &b->cfglock;
        r.mask = (1u << words) - 1u;
        r.set_only = 0xFFFFFFFFu;
    } else if (offset >= MPCBB_SECCFGR0 && offset < MPCBB_SECCFGR0 + 4u * words) {
        r.kind = REG_SECCFGR;
        r.word = &b->seccfgr[idx];
        r.locked = ((b->cfglock >> idx) & 1u) != 0u ? MM_TRUE : MM_FALSE;
    } else if (offset >= MPCBB_PRIVCFGR0 && offset < MPCBB_PRIVCFGR0 + 4u * words) {
        r.kind = REG_PRIVCFGR;
        r.word = &b->privcfgr_diff[idx];
        r.flip = stm32h5_trustzone_enabled() ? 0xFFFFFFFFu : 0u;
        r.secure_bits = b->seccfgr[idx];
        r.locked = ((b->cfglock >> idx) & 1u) != 0u ? MM_TRUE : MM_FALSE;
    }
    return r;
}

static mm_bool tzsc_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    struct reg_desc r;

    (void)opaque;
    if (value_out == 0 || !size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    r = tzsc_reg(offset & ~3u);
    *value_out = extract(reg_read(&r, STM32H5_GTZC_EVENT_TZSC), offset, size_bytes);
    return MM_TRUE;
}

static mm_bool tzsc_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    struct reg_desc r;

    (void)opaque;
    if (!size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    r = tzsc_reg(offset & ~3u);
    (void)reg_write(&r, STM32H5_GTZC_EVENT_TZSC, offset, size_bytes, value);
    return MM_TRUE;
}

/* Translated blocks hold the permission to execute. */
static void sram_code_changed(mm_u32 bank)
{
    struct mm_memmap *map = mm_memmap_current();
    mm_u32 i;

    for (i = 0u; map != 0 && i < map->ram_region_count; ++i) {
        const struct mm_ram_region *r = &map->ram_regions[i];
        if (r->mpcbb_index == (int)bank) {
            mm_memmap_code_changed(map, r->base_ns, r->size);
            mm_memmap_code_changed(map, r->base_s, r->size);
        }
    }
}

static mm_u32 mpcbb_bank(const void *opaque)
{
    return (mm_u32)((const struct mpcbb_state *)opaque - g.mpcbb);
}

static mm_bool mpcbb_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    mm_u32 bank = mpcbb_bank(opaque);
    struct reg_desc r;

    if (value_out == 0 || !size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    r = mpcbb_reg(bank, offset & ~3u);
    *value_out = extract(reg_read(&r, g_sram_event[bank] + 1u), offset, size_bytes);
    return MM_TRUE;
}

static mm_bool mpcbb_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 bank = mpcbb_bank(opaque);
    struct reg_desc r;
    mm_bool changed;

    if (!size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    r = mpcbb_reg(bank, offset & ~3u);
    changed = reg_write(&r, g_sram_event[bank] + 1u, offset, size_bytes, value);
    if (changed && (r.kind == REG_SECCFGR || r.word == &g.mpcbb[bank].cr)) {
        sram_code_changed(bank);
    }
    return MM_TRUE;
}

mm_u32 *stm32h5_tzsc_regs(void)
{
    return g.tzsc;
}

/* ---- TZIC registers ---- */

static mm_bool tzic_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    mm_u32 idx = (offset % 0x10u) / 4u;
    mm_u32 v = 0u;

    (void)opaque;
    if (value_out == 0 || !size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    if (stm32h5_trustzone_enabled() && !stm32h5_gtzc_refuses(STM32H5_GTZC_EVENT_TZIC)) {
        if (offset < TZIC_SR1) {
            v = g.ier[idx];
        } else if (offset < TZIC_FCR1) {
            v = g.sr[idx];
        }
    }
    *value_out = extract(v, offset, size_bytes);
    return MM_TRUE;
}

static mm_bool tzic_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 idx = (offset % 0x10u) / 4u;
    mm_u32 lanes = 0u;

    (void)opaque;
    if (!size_valid(offset, size_bytes)) {
        return MM_FALSE;
    }
    if (!stm32h5_trustzone_enabled() || stm32h5_gtzc_refuses(STM32H5_GTZC_EVENT_TZIC) ||
        !write_lanes(offset, size_bytes, &value, &lanes)) {
        return MM_TRUE;
    }
    if (offset < TZIC_SR1) {
        g.ier[idx] = ((g.ier[idx] & ~lanes) | value) & g_part->gtzc_events[idx];
        irq_eval();
    } else if (offset >= TZIC_FCR1 && offset < TZIC_FCR1 + 4u * TZIC_REGS) {
        g.sr[idx] &= ~value;
        irq_eval();
    }
    return MM_TRUE;
}

/* ---- Bus filter ---- */

mm_bool stm32h5_mpcbb_block_secure(int bank, mm_u32 block_index)
{
    mm_u32 word = block_index / 32u;

    if (g_part == 0 || bank < 0 || bank >= (int)g_part->mpcbb_count ||
        word >= g_part->mpcbb_words[bank]) {
        return MM_FALSE;
    }
    return ((g.mpcbb[bank].seccfgr[word] >> (block_index % 32u)) & 1u) != 0u ? MM_TRUE : MM_FALSE;
}

/* The bank and block of an SRAM address in the Non-secure alias. */
static mm_bool sram_find(const struct mm_memmap *map, mm_u32 addr, int *bank_out, mm_u32 *block_out)
{
    mm_u32 i;

    for (i = 0u; i < map->ram_region_count; ++i) {
        const struct mm_ram_region *r = &map->ram_regions[i];
        if (r->mpcbb_index >= 0 && r->mpcbb_index < STM32H5_MPCBB_MAX &&
            addr >= r->base_ns && addr - r->base_ns < r->size) {
            *bank_out = r->mpcbb_index;
            *block_out = (addr - r->base_ns) / MPCBB_BLOCK_SIZE;
            return MM_TRUE;
        }
    }
    return MM_FALSE;
}

static mm_bool sram_allows(const struct mm_memmap *map, enum mm_access_type type,
                           enum mm_sec_state sec, mm_u32 addr)
{
    enum mm_sec_state bus_sec;
    mm_bool secure;
    mm_u32 block;
    int bank;

    if (!sram_find(map, addr & ~ALIAS_S_OFFSET, &bank, &block)) {
        return MM_TRUE;
    }
    bus_sec = mm_memmap_transaction_sec(map, sec, addr);
    secure = stm32h5_mpcbb_block_secure(bank, block);
    if (secure == (bus_sec == MM_SECURE ? MM_TRUE : MM_FALSE) ||
        (!secure && type != MM_ACCESS_EXEC && (g.mpcbb[bank].cr & MPCBB_SRWILADIS) != 0u)) {
        return MM_TRUE;
    }
    stm32h5_gtzc_illegal_access(g_sram_event[bank]);
    return MM_FALSE;
}

struct tzsc_block {
    mm_u32 base;
    mm_u32 size;
    mm_u32 event;
};

/* The peripherals behind TZSC. Their models do not check the access. */
static const struct tzsc_block g_tzsc_blocks[] = {
    { 0x40000000u, 0x400u, STM32H5_GTZC_EVENT(1, 0) },      /* TIM2 */
    { 0x40000400u, 0x400u, STM32H5_GTZC_EVENT(1, 1) },      /* TIM3 */
    { 0x40000800u, 0x400u, STM32H5_GTZC_EVENT(1, 2) },      /* TIM4 */
    { 0x40000C00u, 0x400u, STM32H5_GTZC_EVENT(1, 3) },      /* TIM5 */
    { 0x40002C00u, 0x400u, STM32H5_GTZC_EVENT(1, 9) },      /* WWDG */
    { 0x40003000u, 0x400u, STM32H5_GTZC_EVENT(1, 10) },     /* IWDG */
    { 0x40003800u, 0x400u, STM32H5_GTZC_EVENT(1, 11) },     /* SPI2 */
    { 0x40003C00u, 0x400u, STM32H5_GTZC_EVENT(1, 12) },     /* SPI3 */
    { 0x40004400u, 0x400u, STM32H5_GTZC_EVENT(1, 13) },     /* USART2 */
    { 0x40004800u, 0x400u, STM32H5_GTZC_EVENT(1, 14) },     /* USART3 */
    { 0x40004C00u, 0x400u, STM32H5_GTZC_EVENT(1, 15) },     /* UART4 */
    { 0x40005000u, 0x400u, STM32H5_GTZC_EVENT(1, 16) },     /* UART5 */
    { 0x40005400u, 0x400u, STM32H5_GTZC_EVENT(1, 17) },     /* I2C1 */
    { 0x40005800u, 0x400u, STM32H5_GTZC_EVENT(1, 18) },     /* I2C2 */
    { 0x40006000u, 0x400u, STM32H5_GTZC_EVENT(1, 20) },     /* CRS */
    { 0x40006400u, 0x400u, STM32H5_GTZC_EVENT(1, 21) },     /* USART6 */
    { 0x40006800u, 0x400u, STM32H5_GTZC_EVENT(1, 22) },     /* USART10 */
    { 0x40006C00u, 0x400u, STM32H5_GTZC_EVENT(1, 23) },     /* USART11 */
    { 0x40007800u, 0x400u, STM32H5_GTZC_EVENT(1, 26) },     /* UART7 */
    { 0x40007C00u, 0x400u, STM32H5_GTZC_EVENT(1, 27) },     /* UART8 */
    { 0x40008000u, 0x400u, STM32H5_GTZC_EVENT(1, 28) },     /* UART9 */
    { 0x40008400u, 0x400u, STM32H5_GTZC_EVENT(1, 29) },     /* UART12 */
    { 0x4000DC00u, 0x400u, STM32H5_GTZC_EVENT(2, 2) },      /* UCPD1 */
    { 0x40013000u, 0x400u, STM32H5_GTZC_EVENT(2, 9) },      /* SPI1 */
    { 0x40013800u, 0x400u, STM32H5_GTZC_EVENT(2, 11) },     /* USART1 */
    { 0x40014C00u, 0x400u, STM32H5_GTZC_EVENT(2, 15) },     /* SPI4 */
    { 0x40015000u, 0x400u, STM32H5_GTZC_EVENT(2, 16) },     /* SPI6 */
    { 0x40016000u, 0xC00u, STM32H5_GTZC_EVENT(2, 19) },     /* USB and its packet memory */
    { 0x44002000u, 0x400u, STM32H5_GTZC_EVENT(2, 24) },     /* SPI5 */
    { 0x44002400u, 0x400u, STM32H5_GTZC_EVENT(2, 25) },     /* LPUART1 */
    { 0x44002800u, 0x400u, STM32H5_GTZC_EVENT(2, 26) },     /* I2C3 */
    { 0x44002C00u, 0x400u, STM32H5_GTZC_EVENT(2, 27) },     /* I2C4 */
    { 0x40028000u, 0x1400u, STM32H5_GTZC_EVENT(3, 11) },    /* Ethernet */
    { 0x40030400u, 0x400u, STM32H5_GTZC_EVENT(3, 12) },     /* ICACHE */
    { 0x40031400u, 0x400u, STM32H5_GTZC_EVENT(3, 13) },     /* DCACHE1 */
    { 0x42028000u, 0x400u, STM32H5_GTZC_EVENT(3, 14) },     /* ADC1 and ADC2 */
    { 0x4202D800u, 0x400u, STM32H5_GTZC_EVENT(3, 6) },      /* ADC3 */
    { 0x420C0000u, 0x400u, STM32H5_GTZC_EVENT(3, 16) },     /* AES */
    { 0x420C0400u, 0x400u, STM32H5_GTZC_EVENT(3, 17) },     /* HASH */
    { 0x420C0800u, 0x400u, STM32H5_GTZC_EVENT(3, 18) },     /* RNG */
    { 0x420C0C00u, 0x400u, STM32H5_GTZC_EVENT(3, 19) },     /* SAES */
    { 0x420C2000u, 0x2000u, STM32H5_GTZC_EVENT(3, 20) }     /* PKA */
};

static mm_bool tzsc_block_allows(const struct mm_memmap *map, enum mm_sec_state sec,
                                 mm_u32 addr, mm_u32 size)
{
    const mm_u32 *seccfgr = &g.tzsc[TZSC_SECCFGR1 / 4u];
    mm_u32 first = addr & ~ALIAS_S_OFFSET;
    size_t i;

    if ((seccfgr[0] | seccfgr[1] | seccfgr[2]) == 0u) {
        return MM_TRUE;
    }
    for (i = 0u; i < sizeof(g_tzsc_blocks) / sizeof(g_tzsc_blocks[0]); ++i) {
        const struct tzsc_block *b = &g_tzsc_blocks[i];
        mm_u32 word = b->event / 32u;

        if (first + size > b->base && first < b->base + b->size &&
            ((seccfgr[word] & g_part->gtzc_events[word]) >> (b->event % 32u) & 1u) != 0u &&
            mm_memmap_transaction_sec(map, sec, addr) == MM_NONSECURE) {
            stm32h5_gtzc_illegal_access(b->event);
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

/* Rejects by address first: most accesses are to flash or the core registers. */
static enum mm_bus_verdict bus_filter(void *opaque, enum mm_access_type type,
                                      enum mm_sec_state sec, mm_u32 addr, mm_u32 size)
{
    const struct mm_memmap *map = (const struct mm_memmap *)opaque;
    mm_u32 area = (addr & ~ALIAS_S_OFFSET) >> 28;
    mm_u32 last = addr + (size != 0u ? size - 1u : 0u);
    mm_bool ok;

    if ((area != 2u && area != 4u) || g_part == 0 || !stm32h5_trustzone_enabled()) {
        return MM_BUS_OK;
    }
    if (area == 2u) {
        ok = sram_allows(map, type, sec, addr);
        if (addr / MPCBB_BLOCK_SIZE != last / MPCBB_BLOCK_SIZE && !sram_allows(map, type, sec, last)) {
            ok = MM_FALSE;
        }
    } else {
        ok = tzsc_block_allows(map, sec, addr, size);
    }
    if (ok) {
        return MM_BUS_OK;
    }
    return type == MM_ACCESS_EXEC ? MM_BUS_ERROR : MM_BUS_RAZWI;
}

/* ---- Snapshot, reset, registration ---- */

static mm_bool gtzc_save(void *opaque, struct mm_snapshot_writer *w)
{
    (void)opaque;
    return mm_snapshot_write(w, &g, (mm_u32)sizeof(g));
}

static mm_bool gtzc_load(void *opaque, struct mm_snapshot_reader *r)
{
    struct gtzc_state next;
    mm_u32 i;

    (void)opaque;
    if (g_part == 0 || r == 0 || r->size - r->offset != (mm_u32)sizeof(next) ||
        !mm_snapshot_read(r, &next, (mm_u32)sizeof(next))) {
        return MM_FALSE;
    }
    for (i = 0u; i < TZIC_REGS; ++i) {
        next.ier[i] &= g_part->gtzc_events[i];
        next.sr[i] &= g_part->gtzc_events[i];
    }
    g = next;
    for (i = 0u; i < g_part->mpcbb_count; ++i) {
        sram_code_changed(i);
    }
    return MM_TRUE;
}

void stm32h5_gtzc_reset(const struct stm32h5_mmio_variant *v)
{
    mm_u32 bank;

    g_part = v;
    memset(&g, 0, sizeof(g));
    for (bank = 0u; bank < v->mpcbb_count; ++bank) {
        memset(g.mpcbb[bank].seccfgr, 0xFF, 4u * v->mpcbb_words[bank]);
    }
}

static mm_bool register_block(struct mmio_bus *bus, struct mmio_region *r, mm_u32 base)
{
    r->magic = MMIO_REGION_MAGIC;
    r->flags = MMIO_REGION_F_EXT;
    r->version = 1u;
    r->size = BLOCK_SIZE;
    r->base = base;
    if (!mmio_bus_register_region(bus, r)) {
        return MM_FALSE;
    }
    r->base = base + ALIAS_S_OFFSET;
    r->name = 0;
    r->save = 0;
    r->load = 0;
    return mmio_bus_register_region(bus, r);
}

mm_bool stm32h5_gtzc_register_mmio(struct mmio_bus *bus)
{
    struct mm_memmap *map = mm_memmap_current();
    struct mmio_region r;
    mm_u32 n;

    if (map != 0 && bus == &map->mmio) {
        mm_memmap_set_bus_filter(map, bus_filter, map);
    }
    memset(&r, 0, sizeof(r));
    r.read = tzsc_read;
    r.write = tzsc_write;
    r.name = "GTZC";
    r.save = gtzc_save;
    r.load = gtzc_load;
    if (!register_block(bus, &r, TZSC_BASE)) {
        return MM_FALSE;
    }
    r.read = tzic_read;
    r.write = tzic_write;
    if (!register_block(bus, &r, TZIC_BASE)) {
        return MM_FALSE;
    }
    r.read = mpcbb_read;
    r.write = mpcbb_write;
    for (n = 0u; n < g_part->mpcbb_count; ++n) {
        r.opaque = &g.mpcbb[n];
        if (!register_block(bus, &r, MPCBB1_BASE + n * BLOCK_SIZE)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}
