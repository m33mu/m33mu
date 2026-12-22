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

#define NS 0x44007C00u
#define S  0x54007C00u

#define CR1      0x00u
#define CR2      0x04u
#define CR3      0x08u
#define FLTCR    0x0Cu
#define ATCR1    0x10u
#define ATSEEDR  0x14u
#define ATOR     0x18u
#define ATCR2    0x1Cu
#define SECCFGR  0x20u
#define PRIVCFGR 0x24u
#define IER      0x2Cu
#define SR       0x30u
#define MISR     0x34u
#define SMISR    0x38u
#define SCR      0x3Cu
#define COUNT1R  0x40u
#define OR       0x50u
#define RPCFGR   0x54u
#define BKP(n)   (0x100u + 4u * (mm_u32)(n))

#define BKERASE  (1u << 23)
#define BKBLOCK  (1u << 22)
#define TAMPSEC  (1u << 31)
#define BHKLOCK  (1u << 30)
#define CNT1SEC  (1u << 15)
#define ZONES(rw, w) ((mm_u32)(rw) | ((mm_u32)(w) << 16))
#define SAVE_SIZE ((0x58u / 4u + STM32_TAMP_BKP_COUNT) * 4u)

static struct mmio_region g_regions[4];
static struct mmio_bus g_bus;
static struct stm32_tamp_state g_tamp;
static struct stm32_tamp_soc g_soc;
static mm_bool g_clk;
static mm_bool g_dbp;
static mm_bool g_tz;
static int g_erased;

static mm_bool fake_clock(void)
{
    return g_clk;
}

static mm_bool fake_write_enabled(void)
{
    return g_dbp;
}

static mm_bool fake_trustzone(void)
{
    return g_tz;
}

static enum mm_sec_state fake_access_sec(mm_u32 addr)
{
    return addr >= S ? MM_SECURE : MM_NONSECURE;
}

static void fake_erase_sram(void)
{
    g_erased++;
}

static int setup(void)
{
    memset(&g_tamp, 0, sizeof(g_tamp));
    memset(&g_soc, 0, sizeof(g_soc));
    g_soc.name = "TAMP";
    g_soc.base = NS;
    g_soc.clock_enabled = fake_clock;
    g_soc.write_enabled = fake_write_enabled;
    g_soc.access_sec = fake_access_sec;
    g_soc.trustzone = fake_trustzone;
    g_soc.erase_sram = fake_erase_sram;
    g_soc.bkp_priv_secure_only = MM_TRUE;
    g_clk = MM_TRUE;
    g_dbp = MM_TRUE;
    g_tz = MM_TRUE;
    g_erased = 0;
    mmio_bus_init(&g_bus, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    mmio_bus_enable_step_hooks(&g_bus);
    stm32_tamp_backup_reset(&g_tamp);
    return stm32_tamp_init(&g_tamp, &g_soc, &g_bus) ? 0 : 1;
}

static mm_u32 rd(mm_u32 base, mm_u32 off)
{
    mm_u32 v = 0xDEADBEEFu;
    (void)mmio_bus_read(&g_bus, base + off, 4u, &v);
    return v;
}

static void wr(mm_u32 base, mm_u32 off, mm_u32 v)
{
    (void)mmio_bus_write(&g_bus, base + off, 4u, v);
}

static int test_reset_and_masks(void)
{
    static const struct {
        mm_u32 off;
        mm_u32 mask;
    } regs[] = {
        { CR1, 0x5DFF00FFu }, { CR3, 0x5DFFu }, { FLTCR, 0xFFu }, { ATCR1, 0xC70FFFFFu },
        { ATSEEDR, 0u }, { ATOR, 0u }, { ATCR2, 0xFFFFFF00u }, { 0x28u, 0u },
        { IER, 0x5DFF00FFu }, { SR, 0u }, { MISR, 0u }, { SMISR, 0u }, { SCR, 0u },
        { 0x44u, 0u }, { 0x4Cu, 0u }, { OR, 0x70Eu }, { RPCFGR, 1u }, { 0x58u, 0u },
        { 0xFCu, 0u }, { 0x180u, 0u }, { 0x3FCu, 0u }
    };
    size_t i;
    mm_u32 off;

    if (setup()) return 1;
    for (off = 0; off < 0x400u; off += 4u) {
        if (rd(S, off) != (off == ATCR1 ? 0x00070000u : 0u)) return 1;
    }
    for (i = 0; i < sizeof(regs) / sizeof(regs[0]); ++i) {
        wr(S, regs[i].off, 0xFFFFFFFFu);
        if (rd(S, regs[i].off) != regs[i].mask) return 1;
        wr(S, regs[i].off, 0u);
        if (rd(S, regs[i].off) != 0u) return 1;
    }
    wr(S, CR2, 0xFFFFFFFFu);
    if (rd(S, CR2) != 0xFF4700FFu) return 1;
    wr(S, CR2, 0u);
    wr(S, PRIVCFGR, 0xFFFFFFFFu);
    if (rd(S, PRIVCFGR) != 0xE0008000u) return 1;
    wr(S, SECCFGR, 0xFFFFFFFFu);
    if (rd(S, SECCFGR) != 0xC0FF80FFu) return 1;

    stm32_tamp_backup_reset(&g_tamp);
    if (rd(NS, ATCR1) != 0x00070000u || rd(NS, SECCFGR) != 0u || rd(NS, PRIVCFGR) != 0u) return 1;
    return 0;
}

static int test_access_sizes_and_gates(void)
{
    mm_u32 v = 0u;

    if (setup()) return 1;
    wr(NS, BKP(3), 0x11223344u);
    if (rd(S, BKP(3)) != 0x11223344u) return 1;
    if (!mmio_bus_read(&g_bus, NS + BKP(3) + 1u, 1u, &v) || v != 0x33u) return 1;
    if (!mmio_bus_read(&g_bus, NS + BKP(3) + 2u, 2u, &v) || v != 0x1122u) return 1;
    if (!mmio_bus_write(&g_bus, NS + BKP(3), 1u, 0xAAu)) return 1;
    if (!mmio_bus_write(&g_bus, NS + BKP(3) + 2u, 2u, 0xAAAAu)) return 1;
    if (rd(NS, BKP(3)) != 0x11223344u) return 1;

    g_dbp = MM_FALSE;
    wr(NS, BKP(3), 0u);
    wr(S, SECCFGR, TAMPSEC);
    wr(NS, COUNT1R, 0u);
    if (rd(NS, BKP(3)) != 0x11223344u || rd(S, SECCFGR) != 0u || rd(NS, COUNT1R) != 0u) return 1;

    g_dbp = MM_TRUE;
    g_clk = MM_FALSE;
    wr(NS, BKP(3), 0u);
    if (rd(NS, BKP(3)) != 0u || rd(S, ATCR1) != 0u) return 1;
    g_clk = MM_TRUE;
    if (rd(NS, BKP(3)) != 0x11223344u) return 1;
    return 0;
}

/* Registers below rw are zone 1, below w zone 2, the rest zone 3. */
static int check_zones(mm_u32 fields, mm_u32 rw, mm_u32 w)
{
    mm_u32 n;

    wr(S, SECCFGR, fields);
    if (rd(NS, SECCFGR) != fields) return 1;
    for (n = 0; n < STM32_TAMP_BKP_COUNT; ++n) {
        mm_u32 kept = 0x1000u + n;
        mm_u32 expect = (n >= rw && n >= w) ? 0x2000u + n : kept;
        wr(S, BKP(n), kept);
        if (rd(S, BKP(n)) != kept) return 1;
        if (rd(NS, BKP(n)) != (n < rw ? 0u : kept)) return 1;
        wr(NS, BKP(n), 0x2000u + n);
        if (rd(S, BKP(n)) != expect) return 1;
    }
    return 0;
}

static int test_zones(void)
{
    if (setup()) return 1;
    if (check_zones(ZONES(0, 0), 0u, 0u)) return 1;
    if (check_zones(ZONES(4, 10), 4u, 10u)) return 1;
    if (check_zones(ZONES(10, 4), 10u, 4u)) return 1;
    if (check_zones(ZONES(8, 8), 8u, 8u)) return 1;
    if (check_zones(ZONES(0, 32), 0u, 32u)) return 1;
    if (check_zones(ZONES(32, 0), 32u, 0u)) return 1;
    if (check_zones(ZONES(5, 200), 5u, 32u)) return 1;
    if (check_zones(ZONES(255, 0), 32u, 0u)) return 1;

    g_tz = MM_FALSE;
    wr(NS, BKP(0), 0x55u);
    if (rd(NS, BKP(0)) != 0x55u) return 1;
    return 0;
}

static int test_tampsec(void)
{
    if (setup()) return 1;
    wr(S, CR1, 0x1u);
    wr(S, BKP(0), 0x77u);
    wr(NS, FLTCR, 0x5u);
    if (rd(NS, CR1) != 1u || rd(S, FLTCR) != 5u) return 1;

    wr(S, PRIVCFGR, CNT1SEC);
    wr(S, SECCFGR, TAMPSEC);
    if (rd(NS, SECCFGR) != TAMPSEC || rd(NS, PRIVCFGR) != CNT1SEC || rd(NS, MISR) != 0u) return 1;
    if (rd(NS, CR1) != 0u || rd(NS, FLTCR) != 0u || rd(NS, ATCR1) != 0u) return 1;
    wr(NS, CR1, 0u);
    wr(NS, CR2, BKERASE);
    wr(NS, RPCFGR, 1u);
    if (rd(S, CR1) != 1u || rd(S, RPCFGR) != 0u || rd(S, BKP(0)) != 0x77u) return 1;
    wr(NS, BKP(0), 0x78u);
    wr(NS, COUNT1R, 0u);
    if (rd(NS, BKP(0)) != 0x78u || rd(NS, COUNT1R) != 1u) return 1;

    wr(S, SECCFGR, CNT1SEC);
    wr(NS, COUNT1R, 0u);
    if (rd(NS, COUNT1R) != 0u || rd(S, COUNT1R) != 1u || rd(NS, CR1) != 1u) return 1;
    return 0;
}

static int test_seccfgr_write_rules(void)
{
    if (setup()) return 1;
    wr(NS, SECCFGR, 0xFFFFFFFFu);
    if (rd(S, SECCFGR) != 0u) return 1;

    g_tz = MM_FALSE;
    wr(NS, SECCFGR, 0xFFFFFFFFu);
    if (rd(NS, SECCFGR) != 0x40FF00FFu) return 1;
    wr(NS, SECCFGR, 0u);
    if (rd(NS, SECCFGR) != BHKLOCK) return 1;

    if (setup()) return 1;
    wr(S, SECCFGR, TAMPSEC | CNT1SEC | ZONES(1, 2));
    g_tz = MM_FALSE;
    wr(NS, SECCFGR, 0u);
    if (rd(NS, SECCFGR) != (TAMPSEC | CNT1SEC)) return 1;
    wr(NS, CR1, 1u);
    wr(NS, COUNT1R, 0u);
    if (rd(NS, CR1) != 1u || rd(NS, COUNT1R) != 1u) return 1;
    return 0;
}

static mm_u32 ns_priv_bits(mm_u32 seccfgr)
{
    wr(S, SECCFGR, seccfgr);
    wr(S, PRIVCFGR, 0u);
    wr(NS, PRIVCFGR, 0xFFFFFFFFu);
    return rd(S, PRIVCFGR);
}

static int test_privcfgr_write_rules(void)
{
    if (setup()) return 1;
    if (ns_priv_bits(0u) != 0x80008000u) return 1;
    if (ns_priv_bits(CNT1SEC) != 0x80000000u) return 1;
    if (ns_priv_bits(TAMPSEC) != 0u) return 1;
    g_tz = MM_FALSE;
    wr(NS, PRIVCFGR, 0xFFFFFFFFu);
    if (rd(NS, PRIVCFGR) != 0xE0008000u) return 1;

    if (setup()) return 1;
    g_soc.bkp_priv_secure_only = MM_FALSE;
    if (ns_priv_bits(0u) != 0xE0008000u) return 1;
    if (ns_priv_bits(ZONES(1, 0)) != 0xC0008000u) return 1;
    if (ns_priv_bits(ZONES(0, 1)) != 0x80008000u) return 1;
    if (ns_priv_bits(ZONES(1, 1) | CNT1SEC) != 0x80000000u) return 1;

    wr(S, SECCFGR, CNT1SEC);
    wr(S, PRIVCFGR, 0xE0008000u);
    wr(NS, PRIVCFGR, 0u);
    if (rd(S, PRIVCFGR) != 0x00008000u) return 1;
    return 0;
}

static int test_counter(void)
{
    if (setup()) return 1;
    wr(NS, COUNT1R, 0x1234u);
    wr(S, COUNT1R, 0u);
    if (rd(NS, COUNT1R) != 2u) return 1;
    g_tamp.regs[COUNT1R / 4u] = 0xFFFFFFFEu;
    wr(NS, COUNT1R, 0u);
    if (rd(NS, COUNT1R) != 0xFFFFFFFFu) return 1;
    wr(NS, COUNT1R, 0u);
    if (rd(NS, COUNT1R) != 0xFFFFFFFFu) return 1;
    return 0;
}

static int test_bhklock(void)
{
    mm_u32 n;

    if (setup()) return 1;
    for (n = 0; n < STM32_TAMP_BKP_COUNT; ++n) wr(S, BKP(n), 0x100u + n);
    wr(S, SECCFGR, BHKLOCK | ZONES(8, 8));
    wr(S, SECCFGR, ZONES(8, 8));
    if (rd(S, SECCFGR) != (BHKLOCK | ZONES(8, 8))) return 1;
    for (n = 0; n < STM32_TAMP_BKP_COUNT; ++n) {
        wr(S, BKP(n), 0x200u + n);
        if (rd(S, BKP(n)) != (n < 8u ? 0u : 0x200u + n)) return 1;
        if (n < 8u && g_tamp.bkp[n] != 0x100u + n) return 1;
    }
    wr(S, CR2, BKERASE);
    if (rd(S, SECCFGR) != ZONES(8, 8)) return 1;
    wr(S, BKP(0), 0x5u);
    if (rd(S, BKP(0)) != 5u) return 1;
    return 0;
}

static int test_block_and_erase(void)
{
    if (setup()) return 1;
    wr(NS, BKP(0), 0x11u);
    wr(NS, BKP(31), 0x22u);
    wr(NS, CR2, BKBLOCK);
    if (rd(NS, BKP(0)) != 0u || rd(S, BKP(31)) != 0u) return 1;
    wr(NS, BKP(0), 0x33u);
    if (stm32_tamp_sram_blocked(&g_tamp)) return 1;
    wr(NS, RPCFGR, 1u);
    if (!stm32_tamp_sram_blocked(&g_tamp)) return 1;
    wr(NS, CR2, 0u);
    if (stm32_tamp_sram_blocked(&g_tamp)) return 1;
    if (rd(NS, BKP(0)) != 0x11u || rd(NS, BKP(31)) != 0x22u) return 1;

    wr(NS, RPCFGR, 0u);
    wr(NS, CR2, BKERASE);
    if (rd(NS, CR2) != 0u || g_erased != 0) return 1;
    if (rd(NS, BKP(0)) != 0u || rd(NS, BKP(31)) != 0u) return 1;

    wr(NS, BKP(0), 0x44u);
    wr(NS, RPCFGR, 1u);
    if (g_erased != 0) return 1;
    wr(NS, CR2, BKERASE);
    if (g_erased != 1 || rd(NS, BKP(0)) != 0u) return 1;
    return 0;
}

static int test_any_secure(void)
{
    if (setup()) return 1;
    if (stm32_tamp_any_secure(&g_tamp)) return 1;
    wr(S, SECCFGR, TAMPSEC);
    if (!stm32_tamp_any_secure(&g_tamp)) return 1;
    wr(S, SECCFGR, CNT1SEC);
    if (!stm32_tamp_any_secure(&g_tamp)) return 1;
    wr(S, SECCFGR, ZONES(1, 0));
    if (!stm32_tamp_any_secure(&g_tamp)) return 1;
    wr(S, SECCFGR, ZONES(0, 1));
    if (!stm32_tamp_any_secure(&g_tamp)) return 1;
    wr(S, SECCFGR, BHKLOCK);
    if (stm32_tamp_any_secure(&g_tamp)) return 1;
    return 0;
}

static int test_peek(void)
{
    mm_u8 b[4];

    if (setup()) return 1;
    wr(S, BKP(0), 0x11223344u);
    wr(S, SECCFGR, ZONES(1, 1));
    if (rd(NS, BKP(0)) != 0u) return 1;
    if (mmio_bus_peek(&g_bus, NS + BKP(0), 4u, b) != MMIO_PEEK_OK) return 1;
    if (b[0] != 0x44u || b[1] != 0x33u || b[2] != 0x22u || b[3] != 0x11u) return 1;
    if (mmio_bus_peek(&g_bus, NS + BKP(0) + 2u, 1u, b) != MMIO_PEEK_OK || b[0] != 0x22u) return 1;
    g_clk = MM_FALSE;
    if (mmio_bus_peek(&g_bus, S + BKP(0), 4u, b) != MMIO_PEEK_OK || b[0] != 0u) return 1;
    if (g_tamp.warned != 0u) return 1;
    return 0;
}

static int test_save_load(void)
{
    static mm_u8 buf[1024];
    static mm_u8 bad[SAVE_SIZE];
    static const mm_u32 reserved[] = { ATSEEDR, ATOR, 0x28u, SR, MISR, SMISR, SCR, 0x44u, 0x4Cu };
    struct stm32_tamp_state ref;
    struct mm_snapshot_writer w;
    struct mm_snapshot_reader r;
    mm_u32 n;
    size_t i;

    if (setup()) return 1;
    wr(S, CR1, 0x5DFF00FFu);
    wr(S, RPCFGR, 1u);
    wr(S, COUNT1R, 0u);
    for (n = 0; n < STM32_TAMP_BKP_COUNT; ++n) wr(S, BKP(n), 0xA5000000u + n);
    wr(S, SECCFGR, BHKLOCK | ZONES(8, 9));
    ref = g_tamp;

    mm_snapshot_writer_init(&w, bad, SAVE_SIZE);
    if (!stm32_tamp_save(&g_tamp, &w) || mm_snapshot_bytes_used(&w) != SAVE_SIZE) return 1;
    if (stm32_tamp_save(&g_tamp, &w)) return 1;

    mm_snapshot_writer_init(&w, buf, (mm_u32)sizeof(buf));
    if (!mmio_bus_save(&g_bus, &w)) return 1;
    stm32_tamp_backup_reset(&g_tamp);
    mm_snapshot_reader_init(&r, buf, mm_snapshot_bytes_used(&w));
    if (!mmio_bus_load(&g_bus, &r)) return 1;
    if (memcmp(g_tamp.regs, ref.regs, sizeof(ref.regs)) != 0) return 1;
    if (memcmp(g_tamp.bkp, ref.bkp, sizeof(ref.bkp)) != 0) return 1;

    stm32_tamp_backup_reset(&g_tamp);
    ref = g_tamp;
    mm_snapshot_reader_init(&r, bad, SAVE_SIZE - 1u);
    if (stm32_tamp_load(&g_tamp, &r)) return 1;
    for (i = 0; i < sizeof(reserved) / sizeof(reserved[0]); ++i) {
        bad[reserved[i]] ^= 1u;
        mm_snapshot_reader_init(&r, bad, SAVE_SIZE);
        if (stm32_tamp_load(&g_tamp, &r)) return 1;
        bad[reserved[i]] ^= 1u;
    }
    bad[CR2 + 2u] ^= 0x80u;
    mm_snapshot_reader_init(&r, bad, SAVE_SIZE);
    if (stm32_tamp_load(&g_tamp, &r)) return 1;
    bad[CR2 + 2u] ^= 0x80u;
    if (memcmp(g_tamp.regs, ref.regs, sizeof(ref.regs)) != 0) return 1;
    if (memcmp(g_tamp.bkp, ref.bkp, sizeof(ref.bkp)) != 0) return 1;
    mm_snapshot_reader_init(&r, bad, SAVE_SIZE);
    if (!stm32_tamp_load(&g_tamp, &r) || g_tamp.bkp[31] != 0xA500001Fu) return 1;
    return 0;
}

int main(void)
{
    static const struct {
        const char *name;
        int (*fn)(void);
    } tests[] = {
        { "reset_and_masks", test_reset_and_masks },
        { "access_sizes_and_gates", test_access_sizes_and_gates },
        { "zones", test_zones },
        { "tampsec", test_tampsec },
        { "seccfgr_write_rules", test_seccfgr_write_rules },
        { "privcfgr_write_rules", test_privcfgr_write_rules },
        { "counter", test_counter },
        { "bhklock", test_bhklock },
        { "block_and_erase", test_block_and_erase },
        { "any_secure", test_any_secure },
        { "peek", test_peek },
        { "save_load", test_save_load },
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
