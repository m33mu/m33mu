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
#include "stm32_tamp.h"

#define TAMP_CR1      0x00u
#define TAMP_CR2      0x04u
#define TAMP_CR3      0x08u
#define TAMP_FLTCR    0x0Cu
#define TAMP_ATCR1    0x10u
#define TAMP_ATCR2    0x1Cu
#define TAMP_SECCFGR  0x20u
#define TAMP_PRIVCFGR 0x24u
#define TAMP_IER      0x2Cu
#define TAMP_MISR     0x34u
#define TAMP_COUNT1R  0x40u
#define TAMP_OR       0x50u
#define TAMP_RPCFGR   0x54u
#define TAMP_BKP0R    0x100u

#define TAMP_REG_COUNT   (0x58u / 4u)
#define TAMP_REGION_SIZE 0x400u
#define TAMP_SAVE_SIZE   ((TAMP_REG_COUNT + STM32_TAMP_BKP_COUNT) * 4u)

#define CR2_BKERASE (1u << 23)
#define CR2_BKBLOCK (1u << 22)

#define ATCR1_RESET 0x00070000u

#define SECCFGR_TAMPSEC  (1u << 31)
#define SECCFGR_BHKLOCK  (1u << 30)
#define SECCFGR_CNT1SEC  (1u << 15)
#define SECCFGR_BKPWSEC  (0xFFu << 16)
#define SECCFGR_BKPRWSEC 0xFFu
#define SECCFGR_MASK     0xC0FF80FFu
#define SECCFGR_MASK_NO_TZ (SECCFGR_BHKLOCK | SECCFGR_BKPWSEC | SECCFGR_BKPRWSEC)

#define PRIVCFGR_TAMPPRIV  (1u << 31)
#define PRIVCFGR_BKPWPRIV  (1u << 30)
#define PRIVCFGR_BKPRWPRIV (1u << 29)
#define PRIVCFGR_CNT1PRIV  (1u << 15)
#define PRIVCFGR_MASK      0xE0008000u

#define RPCFGR_RPCFG0 (1u << 0)

#define BHK_COUNT 8u

#define WARN_CLOCK  (1u << 0)
#define WARN_NARROW (1u << 1)

static void tamp_warn(struct stm32_tamp_state *s, mm_u32 bit, const char *msg)
{
    if ((s->warned & bit) != 0u) {
        return;
    }
    s->warned |= bit;
    fprintf(stderr, "[%s] warning: %s\n", s->soc->name, msg);
}

static void tamp_report_refused(const struct stm32_tamp_state *s)
{
    if (s->illegal_access != 0) {
        s->illegal_access();
    }
}

/* Bits that can be 1 in storage. */
static mm_u32 tamp_reg_mask(mm_u32 off)
{
    switch (off) {
    case TAMP_CR1:
    case TAMP_IER:
        return 0x5DFF00FFu;
    case TAMP_CR2:
        return 0xFFC700FFu & ~CR2_BKERASE;
    case TAMP_CR3:
        return 0x5DFFu;
    case TAMP_FLTCR:
        return 0xFFu;
    case TAMP_ATCR1:
        return 0xC70FFFFFu;
    case TAMP_ATCR2:
        return 0xFFFFFF00u;
    case TAMP_SECCFGR:
        return SECCFGR_MASK;
    case TAMP_PRIVCFGR:
        return PRIVCFGR_MASK;
    case TAMP_COUNT1R:
        return 0xFFFFFFFFu;
    case TAMP_OR:
        return 0x70Eu;
    case TAMP_RPCFGR:
        return RPCFGR_RPCFG0;
    default:
        return 0u;
    }
}

static mm_u32 tamp_seccfgr(const struct stm32_tamp_state *s)
{
    return s->regs[TAMP_SECCFGR / 4u];
}

static mm_bool tamp_is_nonsecure(const struct stm32_tamp_alias *a, mm_u32 offset)
{
    const struct stm32_tamp_soc *soc = a->s->soc;
    if (!soc->trustzone()) {
        return MM_FALSE;
    }
    return soc->access_sec(a->base + offset) == MM_NONSECURE ? MM_TRUE : MM_FALSE;
}

static mm_bool tamp_is_bkp(mm_u32 off)
{
    return (off >= TAMP_BKP0R && off < TAMP_BKP0R + STM32_TAMP_BKP_COUNT * 4u) ? MM_TRUE : MM_FALSE;
}

static mm_bool tamp_bkp_locked(const struct stm32_tamp_state *s, mm_u32 n)
{
    if ((s->regs[TAMP_CR2 / 4u] & CR2_BKBLOCK) != 0u) {
        return MM_TRUE;
    }
    return (n < BHK_COUNT && (tamp_seccfgr(s) & SECCFGR_BHKLOCK) != 0u) ? MM_TRUE : MM_FALSE;
}

static mm_bool tamp_ns_can_read(const struct stm32_tamp_state *s, mm_u32 off)
{
    mm_u32 sec = tamp_seccfgr(s);
    if (tamp_is_bkp(off)) {
        return (off - TAMP_BKP0R) / 4u >= (sec & SECCFGR_BKPRWSEC) ? MM_TRUE : MM_FALSE;
    }
    if (off == TAMP_COUNT1R) {
        return (sec & SECCFGR_CNT1SEC) == 0u ? MM_TRUE : MM_FALSE;
    }
    if (off == TAMP_SECCFGR || off == TAMP_PRIVCFGR || off == TAMP_MISR) {
        return MM_TRUE;
    }
    return (sec & SECCFGR_TAMPSEC) == 0u ? MM_TRUE : MM_FALSE;
}

static mm_bool tamp_ns_can_write(const struct stm32_tamp_state *s, mm_u32 off)
{
    mm_u32 sec = tamp_seccfgr(s);
    if (tamp_is_bkp(off)) {
        mm_u32 n = (off - TAMP_BKP0R) / 4u;
        return (n >= (sec & SECCFGR_BKPRWSEC) &&
                n >= ((sec & SECCFGR_BKPWSEC) >> 16)) ? MM_TRUE : MM_FALSE;
    }
    if (off == TAMP_COUNT1R) {
        return (sec & SECCFGR_CNT1SEC) == 0u ? MM_TRUE : MM_FALSE;
    }
    if (off == TAMP_SECCFGR) {
        return MM_FALSE;
    }
    return (sec & SECCFGR_TAMPSEC) == 0u ? MM_TRUE : MM_FALSE;
}

static mm_u32 tamp_privcfgr_ns_mask(const struct stm32_tamp_state *s)
{
    mm_u32 sec = tamp_seccfgr(s);
    mm_u32 mask = PRIVCFGR_MASK;
    if ((sec & SECCFGR_TAMPSEC) != 0u) {
        mask &= ~PRIVCFGR_TAMPPRIV;
    }
    if ((sec & SECCFGR_CNT1SEC) != 0u) {
        mask &= ~PRIVCFGR_CNT1PRIV;
    }
    if (s->soc->bkp_priv_secure_only || (sec & SECCFGR_BKPWSEC) != 0u) {
        mask &= ~(PRIVCFGR_BKPWPRIV | PRIVCFGR_BKPRWPRIV);
    }
    if ((sec & SECCFGR_BKPRWSEC) != 0u) {
        mask &= ~PRIVCFGR_BKPRWPRIV;
    }
    return mask;
}

static void tamp_erase(struct stm32_tamp_state *s)
{
    memset(s->bkp, 0, sizeof(s->bkp));
    s->regs[TAMP_SECCFGR / 4u] &= ~SECCFGR_BHKLOCK;
    if ((s->regs[TAMP_RPCFGR / 4u] & RPCFGR_RPCFG0) != 0u) {
        s->soc->erase_sram();
    }
}

static mm_u32 tamp_read_word(const struct stm32_tamp_state *s, mm_u32 off)
{
    if (off < TAMP_REG_COUNT * 4u) {
        return s->regs[off / 4u];
    }
    if (tamp_is_bkp(off)) {
        mm_u32 n = (off - TAMP_BKP0R) / 4u;
        return tamp_bkp_locked(s, n) ? 0u : s->bkp[n];
    }
    return 0u;
}

static void tamp_write_word(struct stm32_tamp_state *s, mm_u32 off, mm_u32 value, mm_bool ns)
{
    mm_u32 *r;
    if (tamp_is_bkp(off)) {
        mm_u32 n = (off - TAMP_BKP0R) / 4u;
        if (!tamp_bkp_locked(s, n)) {
            s->bkp[n] = value;
        }
        return;
    }
    if (off >= TAMP_REG_COUNT * 4u) {
        return;
    }
    r = &s->regs[off / 4u];
    switch (off) {
    case TAMP_CR2:
        *r = value & tamp_reg_mask(off);
        if ((value & CR2_BKERASE) != 0u) {
            tamp_erase(s);
        }
        break;
    case TAMP_SECCFGR: {
        mm_u32 mask = s->soc->trustzone() ? SECCFGR_MASK : SECCFGR_MASK_NO_TZ;
        *r = (*r & ~mask) | (value & mask) | (*r & SECCFGR_BHKLOCK);
        break;
    }
    case TAMP_PRIVCFGR: {
        mm_u32 mask = ns ? tamp_privcfgr_ns_mask(s) : PRIVCFGR_MASK;
        *r = (*r & ~mask) | (value & mask);
        break;
    }
    case TAMP_COUNT1R:
        if (*r != 0xFFFFFFFFu) {
            *r += 1u;
        }
        break;
    default:
        *r = value & tamp_reg_mask(off);
        break;
    }
}

static mm_bool tamp_read_impl(const struct stm32_tamp_alias *a, mm_u32 offset, mm_u32 size_bytes,
                              mm_u32 *value_out, mm_bool peek)
{
    struct stm32_tamp_state *s = a->s;
    mm_u32 off = offset & ~3u;
    mm_u32 byte = offset & 3u;
    mm_u32 v;

    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u || offset >= TAMP_REGION_SIZE) {
        return MM_FALSE;
    }
    *value_out = 0u;
    if (byte + size_bytes > 4u) {
        return MM_TRUE;
    }
    if (!s->soc->clock_enabled()) {
        if (!peek) {
            tamp_warn(s, WARN_CLOCK, "access with the bus clock off");
        }
        return MM_TRUE;
    }
    if (!peek && tamp_is_nonsecure(a, offset) && !tamp_ns_can_read(s, off)) {
        tamp_report_refused(s);
        return MM_TRUE;
    }
    v = tamp_read_word(s, off) >> (byte * 8u);
    if (size_bytes < 4u) {
        v &= (1u << (size_bytes * 8u)) - 1u;
    }
    *value_out = v;
    return MM_TRUE;
}

static mm_bool tamp_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    return tamp_read_impl((const struct stm32_tamp_alias *)opaque, offset, size_bytes, value_out,
                          mmio_peek_mode());
}

static mm_bool tamp_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    const struct stm32_tamp_alias *a = (const struct stm32_tamp_alias *)opaque;
    struct stm32_tamp_state *s = a->s;
    mm_bool ns;

    if (size_bytes == 0u || size_bytes > 4u || offset >= TAMP_REGION_SIZE) {
        return MM_FALSE;
    }
    if (!s->soc->clock_enabled()) {
        tamp_warn(s, WARN_CLOCK, "access with the bus clock off");
        return MM_TRUE;
    }
    if (size_bytes != 4u || (offset & 3u) != 0u) {
        tamp_warn(s, WARN_NARROW, "write narrower than 32 bits ignored");
        return MM_TRUE;
    }
    ns = tamp_is_nonsecure(a, offset);
    if (!s->soc->write_enabled()) {
        return MM_TRUE;
    }
    if (ns && !tamp_ns_can_write(s, offset)) {
        tamp_report_refused(s);
        return MM_TRUE;
    }
    tamp_write_word(s, offset, value, ns);
    return MM_TRUE;
}

static mmio_peek_result_t tamp_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    mm_u8 *d = (mm_u8 *)dst;
    mm_u32 v = 0u;
    mm_u32 i;
    if (dst == 0 || !tamp_read_impl((const struct stm32_tamp_alias *)opaque, offset, size_bytes,
                                    &v, MM_TRUE)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    for (i = 0; i < size_bytes; ++i) {
        d[i] = (mm_u8)(v >> (8u * i));
    }
    return MMIO_PEEK_OK;
}

static mm_bool tamp_region_save(void *opaque, struct mm_snapshot_writer *w)
{
    return stm32_tamp_save(((struct stm32_tamp_alias *)opaque)->s, w);
}

static mm_bool tamp_region_load(void *opaque, struct mm_snapshot_reader *r)
{
    if (r == 0 || r->size - r->offset != TAMP_SAVE_SIZE) {
        return MM_FALSE;
    }
    return stm32_tamp_load(((struct stm32_tamp_alias *)opaque)->s, r);
}

mm_bool stm32_tamp_init(struct stm32_tamp_state *s, const struct stm32_tamp_soc *soc,
                        struct mmio_bus *bus)
{
    struct mmio_region r;

    s->soc = soc;
    s->alias[0].s = s;
    s->alias[0].base = soc->base;
    s->alias[1].s = s;
    s->alias[1].base = soc->base + 0x10000000u;

    memset(&r, 0, sizeof(r));
    r.magic = MMIO_REGION_MAGIC;
    r.flags = MMIO_REGION_F_EXT;
    r.base = s->alias[0].base;
    r.size = TAMP_REGION_SIZE;
    r.opaque = &s->alias[0];
    r.read = tamp_read;
    r.write = tamp_write;
    r.peek = tamp_peek;
    r.name = soc->name;
    r.version = 1u;
    r.save = tamp_region_save;
    r.load = tamp_region_load;
    if (!mmio_bus_register_region(bus, &r)) {
        return MM_FALSE;
    }
    r.base = s->alias[1].base;
    r.opaque = &s->alias[1];
    r.name = 0;
    r.save = 0;
    r.load = 0;
    return mmio_bus_register_region(bus, &r);
}

void stm32_tamp_backup_reset(struct stm32_tamp_state *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->bkp, 0, sizeof(s->bkp));
    s->regs[TAMP_ATCR1 / 4u] = ATCR1_RESET;
}

mm_bool stm32_tamp_any_secure(const struct stm32_tamp_state *s)
{
    return (tamp_seccfgr(s) & (SECCFGR_MASK & ~SECCFGR_BHKLOCK)) != 0u ? MM_TRUE : MM_FALSE;
}

mm_bool stm32_tamp_sram_blocked(const struct stm32_tamp_state *s)
{
    return ((s->regs[TAMP_CR2 / 4u] & CR2_BKBLOCK) != 0u &&
            (s->regs[TAMP_RPCFGR / 4u] & RPCFGR_RPCFG0) != 0u) ? MM_TRUE : MM_FALSE;
}

static mm_bool tamp_put_u32(struct mm_snapshot_writer *w, mm_u32 v)
{
    mm_u8 b[4];
    b[0] = (mm_u8)v;
    b[1] = (mm_u8)(v >> 8);
    b[2] = (mm_u8)(v >> 16);
    b[3] = (mm_u8)(v >> 24);
    return mm_snapshot_write(w, b, 4u);
}

static mm_bool tamp_get_u32(struct mm_snapshot_reader *r, mm_u32 *v)
{
    mm_u8 b[4];
    if (!mm_snapshot_read(r, b, 4u)) {
        return MM_FALSE;
    }
    *v = (mm_u32)b[0] | ((mm_u32)b[1] << 8) | ((mm_u32)b[2] << 16) | ((mm_u32)b[3] << 24);
    return MM_TRUE;
}

mm_bool stm32_tamp_save(struct stm32_tamp_state *s, struct mm_snapshot_writer *w)
{
    mm_u32 i;
    if (s == 0 || w == 0) {
        return MM_FALSE;
    }
    for (i = 0; i < TAMP_REG_COUNT; ++i) {
        if (!tamp_put_u32(w, s->regs[i])) {
            return MM_FALSE;
        }
    }
    for (i = 0; i < STM32_TAMP_BKP_COUNT; ++i) {
        if (!tamp_put_u32(w, s->bkp[i])) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

mm_bool stm32_tamp_load(struct stm32_tamp_state *s, struct mm_snapshot_reader *r)
{
    mm_u32 regs[TAMP_REG_COUNT];
    mm_u32 bkp[STM32_TAMP_BKP_COUNT];
    mm_u32 i;
    if (s == 0 || r == 0) {
        return MM_FALSE;
    }
    for (i = 0; i < TAMP_REG_COUNT; ++i) {
        if (!tamp_get_u32(r, &regs[i]) || (regs[i] & ~tamp_reg_mask(i * 4u)) != 0u) {
            return MM_FALSE;
        }
    }
    for (i = 0; i < STM32_TAMP_BKP_COUNT; ++i) {
        if (!tamp_get_u32(r, &bkp[i])) {
            return MM_FALSE;
        }
    }
    memcpy(s->regs, regs, sizeof(regs));
    memcpy(s->bkp, bkp, sizeof(bkp));
    return MM_TRUE;
}
