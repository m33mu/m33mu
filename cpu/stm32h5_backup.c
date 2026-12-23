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
#include "stm32h5_backup.h"
#include "stm32h5_gtzc.h"
#include "stm32h5_mmio.h"
#include "stm32_rtc.h"
#include "stm32_tamp.h"
#include "stm32h533/stm32h533_timers.h"
#include "stm32h563/stm32h563_timers.h"
#include "stm32h5f4/stm32h5f4_timers.h"
#include "m33mu/memmap.h"

#define ALIAS_S_OFFSET   0x10000000u
#define RTC_BASE         0x44007800u
#define TAMP_BASE        0x44007C00u
#define SRAM_BASE        0x40036400u
#define SRAM_MAX         0x1000u

#define RCC_CR           0x00u
#define RCC_CFGR1        0x1Cu
#define RCC_AHB1ENR      0x88u
#define RCC_APB3ENR      0xA8u
#define RCC_APB3LPENR    0xD0u
#define RCC_BDCR         0xF0u
#define RCC_SECCFGR      0x110u
#define CR_HSEON         (1u << 16)
#define CFGR1_RTCPRE     (0x3Fu << 8)
#define AHB1ENR_BKPRAMEN (1u << 28)
#define APB3_RTCAPB      (1u << 21)
#define SECCFGR_LSISEC   (1u << 3)
#define SECCFGR_LSESEC   (1u << 4)

#define BDCR_LSEON       (1u << 0)
#define BDCR_LSERDY      (1u << 1)
#define BDCR_LSEBYP      (1u << 2)
#define BDCR_LSEDRV      (3u << 3)
#define BDCR_LSECSSON    (1u << 5)
#define BDCR_LSEEXT      (1u << 7)
#define BDCR_RTCSEL      (3u << 8)
#define BDCR_SEL_LSE     (1u << 8)
#define BDCR_SEL_LSI     (2u << 8)
#define BDCR_SEL_HSE     (3u << 8)
#define BDCR_RTCEN       (1u << 15)
#define BDCR_VSWRST      (1u << 16)
#define BDCR_LSION       (1u << 26)
#define BDCR_LSIRDY      (1u << 27)
#define BDCR_LSI_BITS    0x0F000000u
#define BDCR_LSE_BITS    0x030000FFu
#define BDCR_KEPT        0x07000000u    /* not reset by VSWRST */
#define BDCR_STORED      0x070183BDu
#define BDCR_RTC_ON_LSE  (BDCR_LSEON | BDCR_SEL_LSE | BDCR_RTCEN)

#define PWR_BDCR         0x20u
#define PWR_DBPCR        0x24u
#define PWR_BDSR         0x28u
#define PWR_SECCFGR      0x100u
#define PWR_BREN         (1u << 0)
#define PWR_MONEN        (1u << 1)
#define PWR_VBE          (1u << 8)
#define PWR_VBRS         (1u << 9)
#define PWR_BDCR_MASK    (PWR_BREN | PWR_MONEN | PWR_VBE | PWR_VBRS)
#define PWR_DBP          (1u << 0)
#define PWR_BRRDY        (1u << 16)
#define PWR_VBSEC        (1u << 14)

#define TZSC_MPCWM4ACFGR 0x70u
#define TZSC_MPCWM4AR    0x74u
#define MPCWM_SREN       (1u << 0)
#define MPCWM_SEC        (1u << 8)
#define MPCWM_GRANULE    32u

#define LSE_HZ           32768u
#define LSI_HZ           32000u
#define HSE_HZ           8000000u

#define WARN_SRAM_CLOCK  (1u << 0)
#define WARN_LSE_MODE    (1u << 1)
#define WARN_MPCWM_NS    (1u << 2)
#define WARN_MPCWM_S     (1u << 3)
#define WARN_SRAM2       (1u << 4)

struct backup_part {
    mm_u32 bdcr_reset;
    mm_u32 bdcr_free;           /* writable with DBP = 0 */
    mm_u32 sram_size;
    mm_bool digital_bypass;     /* LSE bypass for the RTC: digital only, else analog only */
    mm_bool erases_sram2;       /* VSWRST erratum: ES0565 2.2.14, ES0621 2.2.6 */
    const struct stm32_tamp_soc *tamp;
    mm_u64 (*timers_until_event)(void);
};

struct backup_state {
    const struct backup_part *part;     /* 0 until power-on */
    mm_u32 bdcr;                        /* without the ready bits */
    mm_u32 pwr_bdcr;
    mm_bool dbp;
    struct stm32_rtc_state rtc;
    struct stm32_tamp_state tamp;
    mm_u8 sram[SRAM_MAX];
    mm_u32 warned;
};

static struct backup_state g_bkp;
static mm_u8 g_sram_next[SRAM_MAX];

static void backup_warn(mm_u32 bit, const char *msg)
{
    if ((g_bkp.warned & bit) != 0u) {
        return;
    }
    g_bkp.warned |= bit;
    fprintf(stderr, "[BACKUP] warning: %s\n", msg);
}

static mm_bool is_nonsecure(mm_u32 addr)
{
    return (stm32h5_trustzone_enabled() && stm32h5_access_sec(addr) == MM_NONSECURE) ?
           MM_TRUE : MM_FALSE;
}

/* ---- Clocks and gates ---- */

/* The two RCC aliases are separate banks on some parts; either one enables a clock. */
static mm_u32 rcc_either(mm_u32 offset)
{
    return stm32h5_rcc_regs()[offset / 4u] | stm32h5_rcc_secure_regs()[offset / 4u];
}

static mm_bool rtc_bus_clock(void)
{
    return (rcc_either(RCC_APB3ENR) & APB3_RTCAPB) != 0u ? MM_TRUE : MM_FALSE;
}

static mm_bool domain_writable(void)
{
    return (g_bkp.dbp && (g_bkp.bdcr & BDCR_VSWRST) == 0u) ? MM_TRUE : MM_FALSE;
}

static mm_u32 hse_rtc_hz(void)
{
    mm_u32 pre = stm32h5_rcc_secure_regs()[RCC_CFGR1 / 4u] & CFGR1_RTCPRE;

    if (pre == 0u) {
        pre = stm32h5_rcc_regs()[RCC_CFGR1 / 4u] & CFGR1_RTCPRE;
    }
    pre >>= 8;
    if ((rcc_either(RCC_CR) & CR_HSEON) == 0u || pre < 2u) {
        return 0u;
    }
    return HSE_HZ / pre;
}

static mm_u32 rtcclk_hz(void)
{
    if ((g_bkp.bdcr & BDCR_RTCEN) == 0u) {
        return 0u;
    }
    switch (g_bkp.bdcr & BDCR_RTCSEL) {
    case BDCR_SEL_LSE:
        return (g_bkp.bdcr & BDCR_LSEON) != 0u ? LSE_HZ : 0u;
    case BDCR_SEL_LSI:
        return LSI_HZ;
    case BDCR_SEL_HSE:
        return hse_rtc_hz();
    default:
        return 0u;
    }
}

void stm32h5_backup_clock_changed(void)
{
    if (g_bkp.part != 0) {
        stm32_rtc_set_clock(&g_bkp.rtc, rtcclk_hz());
    }
}

/* ---- Backup SRAM ---- */

/* No byte is 0: firmware must not take lost data for cleared data. */
static void sram_scramble(void)
{
    mm_u32 x = 0x5A17BACCu;
    mm_u32 i;

    for (i = 0u; i < SRAM_MAX; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        g_bkp.sram[i] = (mm_u8)((x & 0xFFu) != 0u ? x & 0xFFu : 0xA5u);
    }
}

static void sram_erase(void)
{
    memset(g_bkp.sram, 0, sizeof(g_bkp.sram));
}

static mm_bool sram_clock(void)
{
    return (rcc_either(RCC_AHB1ENR) & AHB1ENR_BKPRAMEN) != 0u ? MM_TRUE : MM_FALSE;
}

/* GTZC watermark 4, subregion A. */
static mm_bool sram_watermark_allows(mm_u32 addr, mm_u32 size_bytes)
{
    const mm_u32 *tz = stm32h5_tzsc_regs();
    mm_u32 offset = (addr - SRAM_BASE) & (ALIAS_S_OFFSET - 1u);
    mm_u32 start = (tz[TZSC_MPCWM4AR / 4u] & 0x7FFu) * MPCWM_GRANULE;
    mm_u32 end = start + ((tz[TZSC_MPCWM4AR / 4u] >> 16) & 0xFFFu) * MPCWM_GRANULE;
    mm_bool open = (tz[TZSC_MPCWM4ACFGR / 4u] & (MPCWM_SREN | MPCWM_SEC)) == MPCWM_SREN &&
                   end > start;

    if (!stm32h5_trustzone_enabled() || mm_memmap_unfiltered()) {
        return MM_TRUE;
    }
    if (stm32h5_access_sec(addr) == MM_NONSECURE) {
        if (open && offset >= start && offset + size_bytes <= end) {
            return MM_TRUE;
        }
        backup_warn(WARN_MPCWM_NS, "GTZC MPCWM4 does not open the backup SRAM: "
                                   "non-secure access blocked");
        stm32h5_gtzc_illegal_access(STM32H5_GTZC_EVENT_BKPSRAM);
        return MM_FALSE;
    }
    if (open && offset < end && offset + size_bytes > start) {
        backup_warn(WARN_MPCWM_S, "secure access to backup SRAM that GTZC MPCWM4 made "
                                  "non-secure is illegal on hardware");
    }
    return MM_TRUE;
}

static mm_bool sram_accessible(mm_u32 addr, mm_u32 size_bytes)
{
    if (!sram_clock()) {
        backup_warn(WARN_SRAM_CLOCK, "backup SRAM access with BKPRAMEN = 0");
        return MM_FALSE;
    }
    return (sram_watermark_allows(addr, size_bytes) && !stm32_tamp_sram_blocked(&g_bkp.tamp)) ?
           MM_TRUE : MM_FALSE;
}

static mm_bool sram_in_range(mm_u32 offset, mm_u32 size_bytes)
{
    return (size_bytes != 0u && size_bytes <= 4u && offset < g_bkp.part->sram_size &&
            size_bytes <= g_bkp.part->sram_size - offset) ? MM_TRUE : MM_FALSE;
}

static mm_bool sram_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    mm_u32 base = *(const mm_u32 *)opaque;
    mm_bool ok;
    mm_u32 i;

    if (value_out == 0 || !sram_in_range(offset, size_bytes)) {
        return MM_FALSE;
    }
    *value_out = 0u;
    ok = mmio_peek_mode() ? sram_clock() : sram_accessible(base + offset, size_bytes);
    for (i = 0u; ok && i < size_bytes; ++i) {
        *value_out |= (mm_u32)g_bkp.sram[offset + i] << (8u * i);
    }
    return MM_TRUE;
}

static mm_bool sram_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 base = *(const mm_u32 *)opaque;
    mm_u32 i;

    if (!sram_in_range(offset, size_bytes)) {
        return MM_FALSE;
    }
    if (sram_accessible(base + offset, size_bytes) && domain_writable()) {
        for (i = 0u; i < size_bytes; ++i) {
            g_bkp.sram[offset + i] = (mm_u8)(value >> (8u * i));
        }
    }
    return MM_TRUE;
}

static mmio_peek_result_t sram_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    mm_u8 *d = (mm_u8 *)dst;
    mm_bool on = sram_clock();
    mm_u32 i;

    (void)opaque;
    if (dst == 0 || !sram_in_range(offset, size_bytes)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    for (i = 0u; i < size_bytes; ++i) {
        d[i] = (mm_u8)(on ? g_bkp.sram[offset + i] : 0u);
    }
    return MMIO_PEEK_OK;
}

/* ---- RCC and PWR words ---- */

mm_u32 stm32h5_backup_rcc_secure_bits(mm_u32 offset)
{
    if (g_bkp.part == 0 || !stm32h5_trustzone_enabled() ||
        (!stm32_rtc_any_secure(&g_bkp.rtc) && !stm32_tamp_any_secure(&g_bkp.tamp))) {
        return 0u;
    }
    switch (offset) {
    case RCC_CFGR1:
        return CFGR1_RTCPRE;
    case RCC_APB3ENR:
    case RCC_APB3LPENR:
        return APB3_RTCAPB;
    case RCC_BDCR:
        return BDCR_RTCEN | BDCR_RTCSEL | BDCR_VSWRST;
    default:
        return 0u;
    }
}

static mm_u32 bdcr_hidden_bits(mm_u32 addr)
{
    mm_u32 sec = stm32h5_rcc_secure_regs()[RCC_SECCFGR / 4u];
    mm_u32 hidden;

    if (!is_nonsecure(addr)) {
        return 0u;
    }
    hidden = stm32h5_backup_rcc_secure_bits(RCC_BDCR);
    if ((sec & SECCFGR_LSISEC) != 0u) {
        hidden |= BDCR_LSI_BITS;
    }
    if ((sec & SECCFGR_LSESEC) != 0u) {
        hidden |= BDCR_LSE_BITS;
    }
    return hidden;
}

mm_u32 stm32h5_backup_bdcr_read(mm_u32 addr)
{
    mm_u32 v = g_bkp.bdcr;

    if ((v & BDCR_LSEON) != 0u) {
        v |= BDCR_LSERDY;
    }
    if ((v & BDCR_LSION) != 0u || stm32h5_iwdg_running() ||
        (v & (BDCR_RTCEN | BDCR_RTCSEL)) == (BDCR_RTCEN | BDCR_SEL_LSI)) {
        v |= BDCR_LSIRDY;
    }
    return v & ~bdcr_hidden_bits(addr);
}

static void domain_reset(void)
{
    stm32_rtc_backup_reset(&g_bkp.rtc);
    stm32_tamp_backup_reset(&g_bkp.tamp);
    sram_erase();
    g_bkp.pwr_bdcr &= PWR_VBE;
    if (g_bkp.part->erases_sram2) {
        backup_warn(WARN_SRAM2, "VSWRST also erases SRAM2 on this part (errata ES0565, ES0621)");
        stm32h5_sram2_erase();
    }
}

static void check_lse_bypass(void)
{
    const mm_u32 mode = BDCR_LSEON | BDCR_LSEBYP | BDCR_LSEEXT;

    if (g_bkp.part->digital_bypass) {
        if ((g_bkp.bdcr & mode) == (BDCR_LSEON | BDCR_LSEBYP)) {
            backup_warn(WARN_LSE_MODE, "LSEBYP = 1 needs LSEEXT = 1 on this part");
        }
    } else if ((g_bkp.bdcr & mode) == mode &&
               (g_bkp.bdcr & (BDCR_RTCEN | BDCR_RTCSEL)) == (BDCR_RTCEN | BDCR_SEL_LSE)) {
        backup_warn(WARN_LSE_MODE, "digital LSE bypass for the RTC: "
                    "RM0481 asks for the analog mode, errata ES0565 and ES0621 for the digital one");
    }
}

void stm32h5_backup_bdcr_write(mm_u32 addr, mm_u32 value, mm_u32 lanes)
{
    mm_u32 cur = g_bkp.bdcr;
    mm_u32 next;

    if (g_bkp.part == 0) {
        return;
    }
    lanes &= BDCR_STORED & ~bdcr_hidden_bits(addr);
    if (!g_bkp.dbp) {
        lanes &= g_bkp.part->bdcr_free;
    }
    next = (cur & ~lanes) | (value & lanes);
    if ((next & BDCR_VSWRST) != 0u) {
        if ((cur & BDCR_VSWRST) == 0u) {
            domain_reset();
        }
        next = g_bkp.part->bdcr_reset | BDCR_VSWRST | (next & BDCR_KEPT);
    } else {
        mm_u32 locked = (cur & BDCR_LSEON) != 0u ? BDCR_LSEBYP | BDCR_LSEEXT | BDCR_LSEDRV : 0u;
        if ((cur & BDCR_RTCSEL) != 0u) {
            locked |= BDCR_RTCSEL;
        }
        next = (next & ~locked) | (cur & (locked | BDCR_LSECSSON));
    }
    g_bkp.bdcr = next;
    check_lse_bypass();
    stm32h5_backup_clock_changed();
}

static mm_bool pwr_hidden(mm_u32 addr)
{
    return ((stm32h5_pwr_regs()[PWR_SECCFGR / 4u] & PWR_VBSEC) != 0u && is_nonsecure(addr)) ?
           MM_TRUE : MM_FALSE;
}

mm_u32 stm32h5_backup_pwr_read(mm_u32 addr, mm_u32 offset)
{
    if (offset == PWR_BDSR) {
        return (g_bkp.pwr_bdcr & PWR_BREN) != 0u ? PWR_BRRDY : 0u;
    }
    if (pwr_hidden(addr)) {
        return 0u;
    }
    if (offset == PWR_BDCR) {
        return g_bkp.pwr_bdcr;
    }
    return (offset == PWR_DBPCR && g_bkp.dbp) ? PWR_DBP : 0u;
}

void stm32h5_backup_pwr_write(mm_u32 addr, mm_u32 offset, mm_u32 value, mm_u32 lanes)
{
    if (g_bkp.part == 0 || pwr_hidden(addr)) {
        return;
    }
    if (offset == PWR_BDCR) {
        lanes &= PWR_BDCR_MASK;
        if (!g_bkp.dbp) {
            lanes &= ~(PWR_BREN | PWR_MONEN);
        }
        g_bkp.pwr_bdcr = (g_bkp.pwr_bdcr & ~lanes) | (value & lanes);
    } else if (offset == PWR_DBPCR && (lanes & PWR_DBP) != 0u) {
        g_bkp.dbp = (value & PWR_DBP) != 0u ? MM_TRUE : MM_FALSE;
    }
}

/* ---- Payload ---- */

static mm_bool put_u32(struct mm_snapshot_writer *w, mm_u32 v)
{
    mm_u8 b[4];

    b[0] = (mm_u8)v;
    b[1] = (mm_u8)(v >> 8);
    b[2] = (mm_u8)(v >> 16);
    b[3] = (mm_u8)(v >> 24);
    return mm_snapshot_write(w, b, 4u);
}

static mm_bool get_u32(struct mm_snapshot_reader *r, mm_u32 *v)
{
    mm_u8 b[4];

    if (!mm_snapshot_read(r, b, 4u)) {
        return MM_FALSE;
    }
    *v = (mm_u32)b[0] | ((mm_u32)b[1] << 8) | ((mm_u32)b[2] << 16) | ((mm_u32)b[3] << 24);
    return MM_TRUE;
}

static mm_bool regs_save(struct mm_snapshot_writer *w)
{
    return (put_u32(w, g_bkp.bdcr) && put_u32(w, g_bkp.pwr_bdcr)) ? MM_TRUE : MM_FALSE;
}

static mm_bool regs_load(struct mm_snapshot_reader *r, mm_u32 *bdcr, mm_u32 *pwr_bdcr)
{
    return (get_u32(r, bdcr) && get_u32(r, pwr_bdcr) && (*bdcr & ~BDCR_STORED) == 0u &&
            (*pwr_bdcr & ~PWR_BDCR_MASK) == 0u) ? MM_TRUE : MM_FALSE;
}

/* The SRAM is the last item: nothing may follow it. */
static mm_bool sram_load_next(struct mm_snapshot_reader *r)
{
    return (mm_snapshot_read(r, g_sram_next, g_bkp.part->sram_size) && r->offset == r->size) ?
           MM_TRUE : MM_FALSE;
}

static void commit_load(mm_u32 bdcr, mm_u32 pwr_bdcr)
{
    g_bkp.bdcr = bdcr;
    g_bkp.pwr_bdcr = pwr_bdcr;
    memcpy(g_bkp.sram, g_sram_next, g_bkp.part->sram_size);
    stm32h5_backup_clock_changed();
}

static mm_bool region_save(void *opaque, struct mm_snapshot_writer *w)
{
    (void)opaque;
    return (regs_save(w) && mm_snapshot_write(w, g_bkp.sram, g_bkp.part->sram_size)) ?
           MM_TRUE : MM_FALSE;
}

static mm_bool region_load(void *opaque, struct mm_snapshot_reader *r)
{
    mm_u32 bdcr;
    mm_u32 pwr_bdcr;

    (void)opaque;
    if (r == 0 || !regs_load(r, &bdcr, &pwr_bdcr) || !sram_load_next(r)) {
        return MM_FALSE;
    }
    commit_load(bdcr, pwr_bdcr);
    return MM_TRUE;
}

static mm_bool backup_save(struct mm_snapshot_writer *w)
{
    if (g_bkp.part == 0 || w == 0) {
        return MM_FALSE;
    }
    return (regs_save(w) && stm32_rtc_save(&g_bkp.rtc, w) && stm32_tamp_save(&g_bkp.tamp, w) &&
            put_u32(w, g_bkp.part->sram_size) &&
            mm_snapshot_write(w, g_bkp.sram, g_bkp.part->sram_size)) ? MM_TRUE : MM_FALSE;
}

static mm_bool backup_load(struct mm_snapshot_reader *r)
{
    struct stm32_rtc_state rtc = g_bkp.rtc;
    struct stm32_tamp_state tamp = g_bkp.tamp;
    mm_u32 bdcr;
    mm_u32 pwr_bdcr;
    mm_u32 size;

    if (g_bkp.part == 0 || r == 0 || !regs_load(r, &bdcr, &pwr_bdcr) ||
        !stm32_rtc_load(&rtc, r) || !stm32_tamp_load(&tamp, r) || !get_u32(r, &size) ||
        size != g_bkp.part->sram_size || !sram_load_next(r)) {
        return MM_FALSE;
    }
    g_bkp.rtc = rtc;
    g_bkp.tamp = tamp;
    commit_load(bdcr, pwr_bdcr);
    return MM_TRUE;
}

/* ---- Ops ---- */

static const struct stm32_rtc_soc g_rtc_soc = {
    "RTC", RTC_BASE, 2, 3, stm32h5_cpu_hz, rtc_bus_clock, domain_writable, stm32h5_access_sec
};

static const struct stm32_tamp_soc g_tamp_soc = {
    "TAMP", TAMP_BASE, rtc_bus_clock, domain_writable, stm32h5_access_sec,
    stm32h5_trustzone_enabled, sram_erase, MM_TRUE
};

static const struct stm32_tamp_soc g_tamp_soc_h5f4 = {
    "TAMP", TAMP_BASE, rtc_bus_clock, domain_writable, stm32h5_access_sec,
    stm32h5_trustzone_enabled, sram_erase, MM_FALSE
};

static const struct backup_part g_h563 = {
    0u, 0x0F000000u, 0x1000u, MM_FALSE, MM_TRUE, &g_tamp_soc, mm_stm32h563_timers_cycles_until_event
};

static const struct backup_part g_h533 = {
    0u, 0x0F000000u, 0x800u, MM_FALSE, MM_TRUE, &g_tamp_soc, mm_stm32h533_timers_cycles_until_event
};

static const struct backup_part g_h5f4 = {
    0x88u, 0x0C000000u, 0x1000u, MM_TRUE, MM_FALSE, &g_tamp_soc_h5f4, mm_stm32h5f4_timers_cycles_until_event
};

static void backup_power_on(const struct backup_part *part)
{
    memset(&g_bkp, 0, sizeof(g_bkp));
    g_bkp.part = part;
    g_bkp.bdcr = part->bdcr_reset;
    stm32_rtc_power_on(&g_bkp.rtc, &g_rtc_soc);
    g_bkp.tamp.soc = part->tamp;
    stm32_tamp_backup_reset(&g_bkp.tamp);
    sram_scramble();
}

static void backup_power_cycle(mm_u64 off_seconds)
{
    mm_bool lse;

    if (g_bkp.part == 0) {
        return;
    }
    stm32_rtc_system_reset(&g_bkp.rtc);
    g_bkp.bdcr &= ~(BDCR_KEPT | BDCR_VSWRST);
    g_bkp.dbp = MM_FALSE;
    lse = (g_bkp.bdcr & (BDCR_LSEON | BDCR_RTCSEL | BDCR_RTCEN)) == BDCR_RTC_ON_LSE;
    stm32_rtc_set_clock(&g_bkp.rtc, lse ? LSE_HZ : 0u);
    stm32_rtc_advance_seconds(&g_bkp.rtc, off_seconds);
    if (!lse && off_seconds != 0u) {
        fprintf(stderr, "[BACKUP] warning: the RTC stood still while the power was off: "
                        "it does not run on LSE\n");
    }
    if ((g_bkp.pwr_bdcr & PWR_BREN) == 0u) {
        sram_scramble();
        fprintf(stderr, "[BACKUP] backup SRAM lost: PWR_BDCR.BREN was 0\n");
    }
    stm32h5_backup_clock_changed();
}

static void backup_set_time(const struct mm_rtc_time *t)
{
    if (g_bkp.part != 0) {
        stm32_rtc_set_time(&g_bkp.rtc, t);
    }
}

static void backup_reset(void)
{
    if (g_bkp.part == 0) {
        return;
    }
    stm32_rtc_system_reset(&g_bkp.rtc);
    g_bkp.bdcr &= ~BDCR_VSWRST;
    g_bkp.dbp = MM_FALSE;
    g_bkp.warned &= ~(WARN_MPCWM_NS | WARN_MPCWM_S);
    stm32h5_backup_clock_changed();
}

static mm_bool sram_register(struct mmio_bus *bus)
{
    static mm_u32 bases[2] = { SRAM_BASE, SRAM_BASE + ALIAS_S_OFFSET };
    struct mmio_region r;
    mm_u32 i;

    memset(&r, 0, sizeof(r));
    r.magic = MMIO_REGION_MAGIC;
    r.flags = MMIO_REGION_F_EXT;
    r.size = g_bkp.part->sram_size;
    r.read = sram_read;
    r.write = sram_write;
    r.peek = sram_peek;
    r.version = 1u;
    for (i = 0u; i < 2u; ++i) {
        r.base = bases[i];
        r.opaque = &bases[i];
        r.name = i == 0u ? "BKPSRAM" : 0;
        r.save = i == 0u ? region_save : 0;
        r.load = i == 0u ? region_load : 0;
        if (!mmio_bus_register_region(bus, &r)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

static void rtc_illegal_access(void)
{
    stm32h5_gtzc_illegal_access(STM32H5_GTZC_EVENT_RTC);
}

static void tamp_illegal_access(void)
{
    stm32h5_gtzc_illegal_access(STM32H5_GTZC_EVENT_TAMP);
}

static void backup_init(const struct backup_part *part, struct mmio_bus *bus, struct mm_nvic *nvic)
{
    if (g_bkp.part != part) {
        backup_power_on(part);
    }
    g_bkp.rtc.illegal_access = rtc_illegal_access;
    g_bkp.tamp.illegal_access = tamp_illegal_access;
    if (!stm32_rtc_init(&g_bkp.rtc, &g_rtc_soc, bus, nvic) ||
        !stm32_tamp_init(&g_bkp.tamp, part->tamp, bus) || !sram_register(bus)) {
        fprintf(stderr, "[BACKUP] error: cannot register RTC, TAMP and backup SRAM\n");
    }
    stm32h5_backup_clock_changed();
}

static void backup_tick(mm_u64 cycles)
{
    if (g_bkp.part != 0) {
        stm32_rtc_tick(&g_bkp.rtc, cycles);
    }
}

/* A far RTC event must not let a WFI jump over the timers and watchdogs, which give
 * no bound of their own. */
static mm_u64 backup_cycles_until_event(void)
{
    mm_u64 best = STM32_RTC_NO_EVENT;
    mm_u64 t;

    if (g_bkp.part != 0) {
        best = stm32_rtc_cycles_until_event(&g_bkp.rtc);
    }
    if (best == STM32_RTC_NO_EVENT) {
        return best;
    }
    t = g_bkp.part->timers_until_event();
    best = t < best ? t : best;
    t = stm32h5_watchdog_cycles_until_event();
    return t < best ? t : best;
}

static void h563_power_on(void)
{
    backup_power_on(&g_h563);
}

static void h563_init(struct mmio_bus *bus, struct mm_nvic *nvic)
{
    backup_init(&g_h563, bus, nvic);
}

static void h533_power_on(void)
{
    backup_power_on(&g_h533);
}

static void h533_init(struct mmio_bus *bus, struct mm_nvic *nvic)
{
    backup_init(&g_h533, bus, nvic);
}

static void h5f4_power_on(void)
{
    backup_power_on(&g_h5f4);
}

static void h5f4_init(struct mmio_bus *bus, struct mm_nvic *nvic)
{
    backup_init(&g_h5f4, bus, nvic);
}

const struct mm_target_backup_ops stm32h5_backup_h563 = {
    h563_power_on, backup_power_cycle, backup_set_time, backup_reset, h563_init,
    backup_tick, backup_cycles_until_event, backup_save, backup_load
};

const struct mm_target_backup_ops stm32h5_backup_h533 = {
    h533_power_on, backup_power_cycle, backup_set_time, backup_reset, h533_init,
    backup_tick, backup_cycles_until_event, backup_save, backup_load
};

const struct mm_target_backup_ops stm32h5_backup_h5f4 = {
    h5f4_power_on, backup_power_cycle, backup_set_time, backup_reset, h5f4_init,
    backup_tick, backup_cycles_until_event, backup_save, backup_load
};
