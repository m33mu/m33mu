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

/* OCTOSPI, OCTOSPIM, DLYB and the external devices on the H5 memory map. */

#include <stdio.h>
#include <string.h>
#include "m33mu/cpu_db.h"
#include "m33mu/mem_prot.h"
#include "m33mu/memmap.h"
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/octospi_dev.h"
#include "m33mu/scs.h"
#include "m33mu/target.h"
#include "m33mu/timer.h"
#include "stm32_gpdma.h"
#include "stm32h5_mmio.h"
#include "stm32h563/stm32h563_mmio.h"
#include "stm32h533/stm32h533_mmio.h"
#include "stm32h5f4/stm32h5f4_mmio.h"

#define O1       0x47001400u
#define O2       0x47002400u
#define OSPIM    0x47003400u
#define DLYB1    0x4600F000u
#define DLYB2    0x4600F400u
#define SEC      0x10000000u
#define WIN1     0x90000000u
#define WIN2     0x70000000u

#define CR       0x000u
#define DCR1     0x008u
#define DCR2     0x00Cu
#define SR       0x020u
#define FCR      0x024u
#define DLR      0x040u
#define AR       0x048u
#define DR       0x050u
#define PSMKR    0x080u
#define PSMAR    0x088u
#define PIR      0x090u
#define CCR      0x100u
#define TCR      0x108u
#define IR       0x110u
#define WCCR     0x180u
#define WTCR     0x188u
#define WIR      0x190u

#define CR_EN       (1u << 0)
#define CR_ABORT    (1u << 1)
#define CR_DMAEN    (1u << 2)
#define CR_FTHRES4  (3u << 8)
#define CR_TCIE     (1u << 17)
#define CR_SMIE     (1u << 19)
#define CR_APMS     (1u << 22)
#define CR_FMODE(m) ((mm_u32)(m) << 28)
#define SR_TCF      (1u << 1)
#define SR_SMF      (1u << 3)
#define SR_BUSY     (1u << 5)
#define DQSE        (1u << 29)
#define DEVSIZE(n)  ((mm_u32)(n) << 16)

/* Line codes 0..3 = 0, 1, 2, 4 lines; as_bytes = address bytes. */
#define PHASES(im, am, as_bytes, dm) \
    ((mm_u32)(im) | ((mm_u32)(am) << 8) | \
     ((am) != 0 ? ((mm_u32)(as_bytes) - 1u) << 12 : 0u) | ((mm_u32)(dm) << 24))

#define RCC_AHB4RSTR   0x44020C6Cu
#define RCC_AHB4ENR    0x44020C94u
#define OCTOSPI1_BIT   (1u << 20)
#define OCTOSPI2_BIT   (1u << 21)
#define OSPIM_BIT      (1u << 22)
#define TZSC_SECCFGR3  0x50032418u
#define TZSC_MPCWM1    0x50032440u
#define TZSC_MPCWM5    0x50032480u
#define WM_ALL         0x08000000u
#define MPCBB1_SECCFGR 0x50032D00u

#define MUXEN    (1u << 0)
#define MODE     (1u << 1)
#define OVR_EN   (1u << 4)
#define OVR_O1   (1u << 5)

#define GP1      0x40020000u
#define CH(c, r) (STM32_GPDMA_CH_BASE + STM32_GPDMA_CH_STRIDE * (c) + (r))
#define SDW_WORD (2u << 0)
#define SINC     (1u << 3)
#define DDW_WORD (2u << 16)
#define DINC     (1u << 19)
#define SWREQ    (1u << 9)
#define DREQ     (1u << 10)

#define RAM_SIZE  0x10000u
#define NOR       "nor:size=16M"
#define PSRAM     "psram:size=8M"
#define ID_NOR    0x1840EFu
#define ID_PSRAM  0x5D0Du
#define NO_EVENT  ((mm_u64)-1)
#define POLL_PIR  0x10u
#define POLL_STEP (POLL_PIR + 16u)

#define CHECK(c) do { if (!(c)) { printf("  line %d: %s\n", __LINE__, #c); goto out; } } while (0)

struct part {
    const char *name;
    void (*mmio_reset)(void);
    mm_bool (*register_mmio)(struct mmio_bus *bus);
    void (*gpdma_set_nvic)(struct mm_nvic *nvic);
    mm_u32 ports;
    mm_u32 msel;
};

static const struct part g_parts[] = {
    { "stm32h5f4", mm_stm32h5f4_mmio_reset, mm_stm32h5f4_register_mmio,
      mm_stm32h5f4_gpdma_set_nvic, 2u, 1u << 30 },
    { "stm32h563", mm_stm32h563_mmio_reset, mm_stm32h563_register_mmio,
      mm_stm32h563_gpdma_set_nvic, 1u, 1u << 7 },
    { "stm32h533", mm_stm32h533_mmio_reset, mm_stm32h533_register_mmio,
      mm_stm32h533_gpdma_set_nvic, 1u, 1u << 7 },
};

static const char *g_log_path = "/tmp/stm32h5_octospi_test_stderr.txt";

static struct mm_target_cfg g_cfg;
static struct mm_memmap g_map;
static struct mmio_region g_regions[512];
static mm_u8 g_ram[RAM_SIZE];
static struct mm_nvic g_nvic;
static mm_u32 g_base;

static void wr(mm_u32 addr, mm_u32 v)
{
    (void)mmio_bus_write(&g_map.mmio, addr, 4, v);
}

static mm_u32 rd(mm_u32 addr)
{
    mm_u32 v = 0u;
    if (!mmio_bus_read(&g_map.mmio, addr, 4, &v)) return 0xDEADBEEFu;
    return v;
}

static mm_bool win_wr(mm_u32 addr, mm_u32 size, mm_u32 v)
{
    return mm_memmap_write(&g_map, MM_SECURE, addr, size, v);
}

static mm_u32 win_rd(mm_u32 addr, mm_u32 size)
{
    mm_u32 v = 0u;
    if (!mm_memmap_read(&g_map, MM_SECURE, addr, size, &v)) return 0xDEADBEEFu;
    return v;
}

static mm_bool win_ok(mm_u32 addr)
{
    mm_u32 v = 0u;
    return mm_memmap_read(&g_map, MM_SECURE, addr, 4, &v);
}

static void tk(mm_u64 cycles)
{
    mm_timer_tick(&g_cfg, cycles);
}

static mm_bool attach(int port, const char *spec)
{
    struct mm_octospi_cfg cfg;
    const char *err = 0;
    char text[64];

    if (spec == 0) return MM_TRUE;
    snprintf(text, sizeof(text), "%d:%s", port, spec);
    if (!mm_octospi_dev_parse_spec(text, &cfg, &err)) return MM_FALSE;
    return mm_octospi_dev_register_cfg(&cfg);
}

static void enable_port(mm_u32 o, mm_u32 devsize)
{
    wr(o + DCR1, DEVSIZE(devsize));
    wr(o + DCR2, 0u);
    wr(o + CR, CR_EN | CR_FTHRES4);
}

static void clocks_on(void)
{
    wr(RCC_AHB4ENR, OCTOSPI1_BIT | OCTOSPI2_BIT | OSPIM_BIT);
}

static mm_bool bring_up(const struct part *p)
{
    struct mm_target_cfg ram = g_cfg;

    mm_memmap_init(&g_map, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    ram.ram_regions = 0;
    ram.ram_region_count = 0u;
    ram.ram_size_s = RAM_SIZE;
    ram.ram_size_ns = RAM_SIZE;
    if (!mm_memmap_configure_ram(&g_map, &ram, g_ram, MM_TRUE)) return MM_FALSE;
    g_base = ram.ram_base_ns;
    p->mmio_reset();
    mm_timer_reset(&g_cfg);
    if (!p->register_mmio(&g_map.mmio)) return MM_FALSE;
    mm_nvic_init(&g_nvic);
    mm_nvic_set_lines(&g_nvic, g_cfg.irq_lines);
    p->gpdma_set_nvic(&g_nvic);
    mm_timer_init(&g_cfg, &g_map.mmio, &g_nvic);
    clocks_on();
    return MM_TRUE;
}

static int setup(const struct part *p, const char *dev1, const char *dev2)
{
    if (!mm_cpu_lookup(p->name, &g_cfg)) return 1;
    mmio_set_active_sec(MM_SECURE);
    memset(g_ram, 0, sizeof(g_ram));
    mm_octospi_dev_shutdown_all();
    if (!attach(1, dev1) || !attach(2, dev2)) return 1;
    return bring_up(p) ? 0 : 1;
}

static void teardown(void)
{
    mm_octospi_dev_shutdown_all();
    mmio_set_active_sec(MM_SECURE);
}

static void set_fmode(mm_u32 o, mm_u32 fmode)
{
    wr(o + CR, (rd(o + CR) & ~CR_FMODE(3u)) | CR_FMODE(fmode));
}

/* HAL_XSPI_Command order; without data the command runs here. */
static void command(mm_u32 o, mm_u32 phases, mm_u32 dummy, mm_u32 op, mm_u32 addr, mm_u32 len)
{
    set_fmode(o, 0u);
    wr(o + CCR, phases);
    wr(o + TCR, dummy);
    if (len != 0u) {
        wr(o + DLR, len - 1u);
    }
    wr(o + IR, op);
    if (((phases >> 8) & 7u) != 0u) {
        wr(o + AR, addr);
    }
}

/* HAL_XSPI_Receive: FMODE = 01, then IR or AR again to start. */
static void start_read(mm_u32 o)
{
    set_fmode(o, 1u);
    if (((rd(o + CCR) >> 8) & 7u) != 0u) {
        wr(o + AR, rd(o + AR));
    } else {
        wr(o + IR, rd(o + IR));
    }
}

static mm_bool end_transfer(mm_u32 o)
{
    mm_bool done = (rd(o + SR) & (SR_TCF | SR_BUSY)) == SR_TCF ? MM_TRUE : MM_FALSE;
    wr(o + FCR, SR_TCF);
    return done;
}

static mm_bool simple(mm_u32 o, mm_u32 op)
{
    command(o, PHASES(1, 0, 0, 0), 0u, op, 0u, 0u);
    return end_transfer(o);
}

static mm_u32 read_bytes(mm_u32 o, mm_u32 phases, mm_u32 op, mm_u32 len)
{
    mm_u32 out = 0u;
    mm_u32 v;
    mm_u32 i;

    command(o, phases, 0u, op, 0u, len);
    start_read(o);
    for (i = 0; i < len; ++i) {
        v = 0u;
        (void)mmio_bus_read(&g_map.mmio, o + DR, 1, &v);
        out |= (v & 0xFFu) << (8u * i);
    }
    return end_transfer(o) ? out : 0xBAD0BAD0u;
}

static mm_u32 nor_id(mm_u32 o)
{
    return read_bytes(o, PHASES(1, 0, 0, 1), 0x9Fu, 3u);
}

static mm_u32 psram_id(mm_u32 o)
{
    return read_bytes(o, PHASES(1, 1, 3, 1), 0x9Fu, 2u);
}

/* HAL_XSPI_AutoPolling_IT on SR1. */
static void poll_start(mm_u32 o, mm_u32 mask, mm_u32 match)
{
    command(o, PHASES(1, 0, 0, 1), 0u, 0x05u, 0u, 1u);
    wr(o + PSMAR, match);
    wr(o + PSMKR, mask);
    wr(o + PIR, POLL_PIR);
    wr(o + CR, (rd(o + CR) & ~CR_FMODE(3u)) | CR_FMODE(2u) | CR_APMS | CR_SMIE);
    wr(o + IR, rd(o + IR));
}

static mm_bool poll_matched(mm_u32 o)
{
    mm_bool ok = (rd(o + SR) & (SR_SMF | SR_BUSY)) == SR_SMF ? MM_TRUE : MM_FALSE;
    wr(o + FCR, SR_SMF);
    wr(o + CR, rd(o + CR) & ~CR_SMIE);
    return ok;
}

static mm_bool nor_wren(mm_u32 o)
{
    if (!simple(o, 0x06u)) return MM_FALSE;
    poll_start(o, 2u, 2u);
    return poll_matched(o);
}

static mm_bool nor_wait_ready(mm_u32 o)
{
    mm_u64 t;
    poll_start(o, 1u, 0u);
    if ((rd(o + SR) & SR_SMF) == 0u) {
        t = mm_timer_adc_cycles_until_event(&g_cfg);
        if (t == NO_EVENT) return MM_FALSE;
        tk(t);
    }
    return poll_matched(o);
}

static mm_bool nor_program(mm_u32 o, mm_u32 addr, const mm_u8 *data, mm_u32 len)
{
    mm_u32 i;
    if (!nor_wren(o)) return MM_FALSE;
    command(o, PHASES(1, 1, 3, 3), 0u, 0x32u, addr, len);
    for (i = 0; i < len; ++i) {
        (void)mmio_bus_write(&g_map.mmio, o + DR, 1, data[i]);
    }
    return end_transfer(o) && nor_wait_ready(o);
}

/* EBh reads, 38h writes. */
static void memory_mapped(mm_u32 o)
{
    set_fmode(o, 0u);
    wr(o + CCR, PHASES(1, 3, 3, 3));
    wr(o + TCR, 6u);
    wr(o + IR, 0xEBu);
    wr(o + WCCR, PHASES(1, 3, 3, 3) | DQSE);
    wr(o + WTCR, 0u);
    wr(o + WIR, 0x38u);
    set_fmode(o, 3u);
}

static mm_bool abort_ok(mm_u32 o)
{
    if ((rd(o + SR) & SR_BUSY) == 0u) return MM_FALSE;
    wr(o + CR, rd(o + CR) | CR_ABORT);
    return end_transfer(o);
}

static void fill(mm_u8 *buf, mm_u32 len, mm_u32 seed)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        buf[i] = (mm_u8)((i * 7u + seed) & 0xFFu);
    }
}

static mm_bool win_equals(mm_u32 addr, const mm_u8 *data, mm_u32 len)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        if (win_rd(addr + i, 1) != data[i]) return MM_FALSE;
    }
    return MM_TRUE;
}

static void dma_start(mm_u32 tr1, mm_u32 tr2, mm_u32 sar, mm_u32 dar, mm_u32 bytes)
{
    wr(GP1 + CH(0, STM32_GPDMA_CxFCR), 0x7F00u);
    wr(GP1 + CH(0, STM32_GPDMA_CxTR1), SDW_WORD | DDW_WORD | tr1);
    wr(GP1 + CH(0, STM32_GPDMA_CxTR2), tr2);
    wr(GP1 + CH(0, STM32_GPDMA_CxBR1), bytes);
    wr(GP1 + CH(0, STM32_GPDMA_CxSAR), sar);
    wr(GP1 + CH(0, STM32_GPDMA_CxDAR), dar);
    wr(GP1 + CH(0, STM32_GPDMA_CxLLR), 0u);
    wr(GP1 + CH(0, STM32_GPDMA_CxCR), STM32_GPDMA_CxCR_EN);
}

static mm_u32 dma_flags(void)
{
    return rd(GP1 + CH(0, STM32_GPDMA_CxSR)) & (STM32_GPDMA_CxSR_TCF | STM32_GPDMA_CxSR_DTEF);
}

/* HAL_XSPI_Transmit_DMA of a quad write. */
static mm_bool dma_transmit(mm_u32 o, mm_u32 line, mm_u32 addr, mm_u32 src, mm_u32 bytes)
{
    command(o, PHASES(1, 3, 3, 3), 0u, 0x38u, addr, bytes);
    dma_start(SINC, line | DREQ, src, o + DR, bytes);
    wr(o + CR, rd(o + CR) | CR_DMAEN);
    if (dma_flags() != STM32_GPDMA_CxSR_TCF || !end_transfer(o)) return MM_FALSE;
    wr(o + CR, rd(o + CR) & ~CR_DMAEN);
    return MM_TRUE;
}

/* HAL_XSPI_Receive_DMA: channel on, AR written, then DMAEN. */
static mm_bool dma_receive(mm_u32 o, mm_u32 line, mm_u32 addr, mm_u32 dst, mm_u32 bytes)
{
    command(o, PHASES(1, 3, 3, 3), 6u, 0xEBu, addr, bytes);
    set_fmode(o, 1u);
    dma_start(DINC, line, o + DR, dst, bytes);
    wr(o + AR, addr);
    wr(o + CR, rd(o + CR) | CR_DMAEN);
    if (dma_flags() != STM32_GPDMA_CxSR_TCF || !end_transfer(o)) return MM_FALSE;
    wr(o + CR, rd(o + CR) & ~CR_DMAEN);
    return MM_TRUE;
}

static int test_map(const struct part *p)
{
    mm_bool two = p->ports == 2u ? MM_TRUE : MM_FALSE;
    int rc = 1;

    if (setup(p, 0, 0)) goto out;
    CHECK(g_cfg.octospi != 0 && g_cfg.octospi->ports == p->ports);
    CHECK(g_cfg.octospi->window[0] == WIN1);
    CHECK(!two || g_cfg.octospi->window[1] == WIN2);
    CHECK(!mmio_bus_maps(&g_map.mmio, WIN1) && !mmio_bus_maps(&g_map.mmio, WIN2));
    CHECK(!win_ok(WIN1));
    CHECK(mmio_bus_maps(&g_map.mmio, O1) && mmio_bus_maps(&g_map.mmio, O1 + SEC));
    CHECK(mmio_bus_maps(&g_map.mmio, DLYB1) && mmio_bus_maps(&g_map.mmio, DLYB1 + SEC));
    CHECK(mmio_bus_maps(&g_map.mmio, O2) == two && mmio_bus_maps(&g_map.mmio, O2 + SEC) == two);
    CHECK(mmio_bus_maps(&g_map.mmio, OSPIM) == two);
    CHECK(mmio_bus_maps(&g_map.mmio, OSPIM + SEC) == two);
    CHECK(mmio_bus_maps(&g_map.mmio, DLYB2) == two);

    wr(O1 + CR, (1u << 7) | (1u << 30));
    CHECK(rd(O1 + CR) == p->msel);
    CHECK(rd(O1 + SEC + CR) == p->msel);
    wr(O1 + CR, 0u);
    enable_port(O1, 23u);
    CHECK(nor_id(O1) == 0xFFFFFFu);
    wr(O1 + CR, CR_EN | CR_TCIE);
    CHECK(!mm_nvic_is_pending(&g_nvic, 78u));
    command(O1, PHASES(1, 0, 0, 0), 0u, 0x06u, 0u, 0u);
    CHECK(mm_nvic_is_pending(&g_nvic, 78u));
    if (two) {
        enable_port(O2, 23u);
        wr(O2 + CR, CR_EN | CR_TCIE);
        CHECK(!mm_nvic_is_pending(&g_nvic, 150u));
        command(O2, PHASES(1, 0, 0, 0), 0u, 0x06u, 0u, 0u);
        CHECK(mm_nvic_is_pending(&g_nvic, 150u));
    }
    if (setup(p, NOR, 0)) goto out;
    CHECK(mmio_bus_maps(&g_map.mmio, WIN1));
    CHECK(mmio_bus_maps(&g_map.mmio, WIN2) == two);
    CHECK(!win_ok(WIN1));
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_nor(const struct part *p)
{
    mm_u8 page[48];
    mm_u64 busy;
    mm_u64 bound;
    int rc = 1;

    if (setup(p, NOR, 0)) goto out;
    enable_port(O1, 23u);
    fill(page, sizeof(page), 0x31u);
    CHECK(nor_id(O1) == ID_NOR);
    CHECK(nor_program(O1, 0x10000u, page, sizeof(page)));

    CHECK(nor_wren(O1));
    mm_nvic_set_pending(&g_nvic, 78u, MM_FALSE);
    command(O1, PHASES(1, 1, 3, 0), 0u, 0x20u, 0x10000u, 0u);
    CHECK(end_transfer(O1));
    poll_start(O1, 1u, 0u);
    CHECK((rd(O1 + SR) & (SR_SMF | SR_BUSY)) == SR_BUSY);
    busy = 45000u * (stm32h5_cpu_hz() / 1000000u);
    bound = (busy + POLL_STEP - 1u) / POLL_STEP * POLL_STEP;
    CHECK(mm_timer_adc_cycles_until_event(&g_cfg) == bound);
    tk(busy - 1u);
    CHECK((rd(O1 + SR) & (SR_SMF | SR_BUSY)) == SR_BUSY);
    CHECK(!mm_nvic_is_pending(&g_nvic, 78u));
    tk(bound - busy + 1u);
    CHECK(mm_nvic_is_pending(&g_nvic, 78u));
    CHECK(poll_matched(O1));
    CHECK(mm_timer_adc_cycles_until_event(&g_cfg) == NO_EVENT);

    memory_mapped(O1);
    CHECK((rd(O1 + SR) & SR_BUSY) == 0u);
    CHECK(win_rd(WIN1 + 0x10000u, 4) == 0xFFFFFFFFu);
    CHECK(abort_ok(O1));
    CHECK(nor_program(O1, 0x10000u, page, sizeof(page)));
    memory_mapped(O1);
    CHECK(win_equals(WIN1 + 0x10000u, page, sizeof(page)));
    CHECK(win_rd(WIN1 + 0x10030u, 4) == 0xFFFFFFFFu);
    CHECK(!win_ok(WIN1 + 0x01000000u));
    CHECK(abort_ok(O1));
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_psram_window(const struct part *p)
{
    static const mm_u32 sizes[3] = { 1u, 2u, 4u };
    mm_u32 mask;
    mm_u32 addr;
    mm_u32 v;
    mm_u32 i;
    mm_u32 a;
    int rc = 1;

    if (setup(p, PSRAM, 0)) goto out;
    enable_port(O1, 22u);
    CHECK(psram_id(O1) == ID_PSRAM);
    memory_mapped(O1);
    for (i = 0; i < 3u; ++i) {
        mask = sizes[i] == 4u ? 0xFFFFFFFFu : (1u << (8u * sizes[i])) - 1u;
        for (a = 0; a < 4u; ++a) {
            addr = WIN1 + 0x1000u * (i + 1u) + 0x20u * a + a;
            v = 0xA5C3960Fu + i * 0x01010101u + a;
            CHECK(win_wr(addr, sizes[i], v & mask));
            CHECK(win_rd(addr, sizes[i]) == (v & mask));
            CHECK(win_rd(addr, 1) == (v & 0xFFu));
            CHECK(win_rd(addr + sizes[i], 1) == 0u);
        }
    }
    CHECK(win_wr(WIN1 + 0x7FFFFCu, 4, 0x12345678u));
    CHECK(win_rd(WIN1 + 0x7FFFFEu, 2) == 0x1234u);
    CHECK(!win_ok(WIN1 + 0x800000u));
    CHECK(abort_ok(O1));
    CHECK(!win_ok(WIN1 + 0x800000u));
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_dma(const struct part *p)
{
    int rc = 1;

    if (setup(p, PSRAM, 0)) goto out;
    enable_port(O1, 22u);
    fill(g_ram, 256u, 0x11u);
    CHECK(dma_transmit(O1, 57u, 0x2000u, g_base, 256u));
    CHECK(dma_receive(O1, 57u, 0x2000u, g_base + 0x1000u, 256u));
    CHECK(memcmp(g_ram, g_ram + 0x1000u, 256u) == 0);

    memory_mapped(O1);
    dma_start(SINC | DINC, SWREQ, g_base, WIN1 + 0x3000u, 256u);
    CHECK(dma_flags() == STM32_GPDMA_CxSR_TCF);
    CHECK(win_equals(WIN1 + 0x3000u, g_ram, 256u));
    CHECK(win_equals(WIN1 + 0x2000u, g_ram, 256u));
    CHECK(abort_ok(O1));
    set_fmode(O1, 0u);
    dma_start(SINC | DINC, SWREQ, g_base, WIN1 + 0x4000u, 16u);
    CHECK(dma_flags() == STM32_GPDMA_CxSR_DTEF);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_two_ports(const struct part *p)
{
    mm_u8 page[64];
    mm_u32 i;
    int rc = 1;

    if (p->ports < 2u) return 0;
    if (setup(p, PSRAM, NOR)) goto out;
    enable_port(O1, 22u);
    enable_port(O2, 23u);
    CHECK(psram_id(O1) == ID_PSRAM && nor_id(O2) == ID_NOR);
    fill(page, sizeof(page), 0x5Au);
    CHECK(nor_program(O2, 0x200u, page, sizeof(page)));
    CHECK(dma_receive(O2, 143u, 0x200u, g_base + 0x100u, sizeof(page)));
    CHECK(memcmp(g_ram + 0x100u, page, sizeof(page)) == 0);
    CHECK(dma_transmit(O1, 57u, 0x400u, g_base + 0x100u, sizeof(page)));

    memory_mapped(O1);
    memory_mapped(O2);
    CHECK(win_equals(WIN1 + 0x400u, page, sizeof(page)));
    for (i = 0; i < sizeof(page); i += 4u) {
        CHECK(win_wr(WIN1 + 0x800u + i, 4, win_rd(WIN2 + 0x200u + i, 4)));
    }
    CHECK(win_equals(WIN1 + 0x800u, page, sizeof(page)));
    CHECK(abort_ok(O1) && abort_ok(O2));
    rc = 0;
out:
    teardown();
    return rc;
}

/* The register sequence of HAL_XSPIM_Config; both instances are left disabled. */
static void ospim_config(mm_u32 route)
{
    wr(O1 + CR, rd(O1 + CR) & ~CR_EN);
    wr(O2 + CR, rd(O2 + CR) & ~CR_EN);
    wr(OSPIM, 0u);
    wr(OSPIM, 1u << 16);
    if ((route & MUXEN) != 0u) wr(OSPIM, rd(OSPIM) | MUXEN);
    if ((route & MODE) != 0u) wr(OSPIM, rd(OSPIM) | MODE);
}

static int test_ospim(const struct part *p)
{
    mm_u32 i;
    int rc = 1;

    if (p->ports < 2u) return 0;
    if (setup(p, PSRAM, NOR)) goto out;
    wr(OSPIM, 0xFFFFFFFFu);
    CHECK(rd(OSPIM) == 0x00FF0073u);

    ospim_config(MUXEN | MODE);
    enable_port(O1, 23u);
    CHECK(rd(OSPIM) == (0x10000u | MUXEN | MODE));
    CHECK(nor_id(O1) == ID_NOR);

    ospim_config(MUXEN);
    enable_port(O2, 22u);
    CHECK(psram_id(O2) == ID_PSRAM);

    ospim_config(MUXEN | MODE);
    enable_port(O1, 23u);
    CHECK(nor_id(O1) == ID_NOR);
    enable_port(O2, 23u);
    CHECK(nor_id(O2) == ID_NOR);
    ospim_config(MODE);
    enable_port(O1, 23u);
    enable_port(O2, 22u);
    CHECK(nor_id(O1) == ID_NOR && psram_id(O2) == ID_PSRAM);

    ospim_config(MUXEN);
    enable_port(O1, 22u);
    enable_port(O2, 22u);
    memory_mapped(O1);
    memory_mapped(O2);
    for (i = 0; i < 8u; ++i) {
        CHECK(win_wr(WIN1 + 0x100u + 4u * i, 4, 0x11110000u + i));
        CHECK(win_wr(WIN2 + 0x900u + 4u * i, 4, 0x22220000u + i));
        CHECK(win_rd(WIN2 + 0x100u + 4u * i, 4) == 0x11110000u + i);
    }
    CHECK(win_rd(WIN1 + 0x900u + 28u, 4) == 0x22220007u);
    CHECK(abort_ok(O1) && abort_ok(O2));

    wr(OSPIM, OVR_EN | OVR_O1);
    CHECK(psram_id(O1) == 0xFFFFu);
    wr(O2 + DCR1, DEVSIZE(23u));
    CHECK(nor_id(O2) == ID_NOR);
    wr(OSPIM, OVR_EN);
    CHECK(psram_id(O1) == ID_PSRAM);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_gates(const struct part *p)
{
    mm_u32 v = 0u;
    int rc = 1;

    if (setup(p, PSRAM, 0)) goto out;
    enable_port(O1, 22u);
    memory_mapped(O1);
    CHECK(win_ok(WIN1));
    wr(RCC_AHB4ENR, 0u);
    CHECK(rd(O1 + DCR1) == 0u && !win_ok(WIN1));
    wr(O1 + WIR, 0x55u);
    clocks_on();
    CHECK(rd(O1 + DCR1) == DEVSIZE(22u) && rd(O1 + WIR) == 0x38u);

    wr(TZSC_SECCFGR3, 1u << 24);
    mmio_set_active_sec(MM_NONSECURE);
    v = rd(O1 + DCR1);
    mmio_set_active_sec(MM_SECURE);
    CHECK(v == 0u && rd(O1 + DCR1) == DEVSIZE(22u));
    wr(TZSC_SECCFGR3, 0u);

    if (p->ports == 2u) {
        enable_port(O2, 23u);
        wr(OSPIM, MODE);
        wr(RCC_AHB4RSTR, OSPIM_BIT);
        CHECK(rd(OSPIM) == 0u && rd(O2 + DCR1) == DEVSIZE(23u));
        wr(OSPIM, MODE);
        wr(RCC_AHB4ENR, OCTOSPI1_BIT | OCTOSPI2_BIT);
        CHECK(rd(OSPIM) == 0u);
        clocks_on();
        CHECK(rd(OSPIM) == MODE);
    }
    wr(RCC_AHB4RSTR, OCTOSPI1_BIT);
    wr(RCC_AHB4RSTR, 0u);
    CHECK(rd(O1 + CR) == 0u && rd(O1 + DCR1) == 0u && rd(O1 + SR) == 0u);
    CHECK(p->ports < 2u || rd(O2 + DCR1) == DEVSIZE(23u));

    wr(DLYB1, 1u);
    wr(DLYB1 + 4u, 0x0501u);
    CHECK(rd(DLYB1 + 4u) == 0u);
    wr(DLYB1, 3u);
    wr(DLYB1 + 4u, 0x000Cu);
    CHECK(rd(DLYB1 + 4u) == 0x83FF000Cu);
    wr(DLYB1 + 4u, 0x0502u);
    wr(DLYB1, 1u);
    CHECK(rd(DLYB1 + SEC + 4u) == 0x0502u);
    rc = 0;
out:
    teardown();
    return rc;
}

static mm_u32 count_warnings(const char *name)
{
    char line[256];
    mm_u32 n = 0u;
    FILE *f;

    fflush(stderr);
    f = fopen(g_log_path, "r");
    if (f == 0) return 0xFFFFu;
    while (fgets(line, (int)sizeof(line), f) != 0) {
        if (strstr(line, name) != 0) ++n;
    }
    fclose(f);
    return n;
}

struct mpcwm_case {
    mm_bool ns_sram;
    mm_u32 cfgr;
    mm_u32 range;       /* LENGTH << 16 | START, in 128 KB units */
    mm_u32 offset;
    mm_u32 warnings;
};

/* zone: offset of the subregion registers, 0 or 8. */
static int check_mpcwm_case(const struct part *p, mm_u32 port, mm_u32 zone,
                            const struct mpcwm_case *c)
{
    mm_u32 o = port == 0u ? O1 : O2;
    mm_u32 win = port == 0u ? WIN1 : WIN2;
    mm_u32 wm = (port == 0u ? TZSC_MPCWM1 : TZSC_MPCWM5) + zone;
    mm_u32 other = port == 0u ? TZSC_MPCWM5 : TZSC_MPCWM1;
    const char *name = port == 0u ? "[OCTOSPI1] warning: GTZC MPCWM1 does not open"
                                  : "[OCTOSPI2] warning: GTZC MPCWM5 does not open";
    mm_u32 at = win + c->offset;
    mm_u32 before = count_warnings(name);
    mm_u32 v = 0u;
    int rc = 1;

    CHECK(before != 0xFFFFu);
    if (setup(p, port == 0u ? PSRAM : 0, port == 0u ? 0 : PSRAM)) goto out;
    if (c->ns_sram) {
        wr(MPCBB1_SECCFGR, 0u);
    }
    if (p->ports == 2u) {
        wr(other, 1u);
        wr(other + 4u, WM_ALL);
    }
    wr(wm, c->cfgr);
    wr(wm + 4u, c->range);
    CHECK(rd(wm) == c->cfgr && rd(wm + 4u) == c->range);
    enable_port(o, 22u);
    memory_mapped(o);
    CHECK(win_wr(at, 4, 0x11223344u));
    CHECK(mm_memmap_read(&g_map, MM_NONSECURE, at, 4, &v));
    CHECK(v == (c->warnings != 0u ? 0u : 0x11223344u));
    CHECK(mm_memmap_write(&g_map, MM_NONSECURE, at, 4, 0x55667788u));
    CHECK(win_rd(at, 4) == (c->warnings != 0u ? 0x11223344u : 0x55667788u));
    CHECK(count_warnings(name) == before + c->warnings);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_mpcwm(const struct part *p)
{
    static const struct mpcwm_case cases[] = {
        { MM_FALSE, 0u, 0u, 0u, 0u },
        { MM_TRUE, 0u, 0u, 0u, 1u },
        { MM_TRUE, 1u, WM_ALL, 0u, 0u },
        { MM_TRUE, 0x101u, WM_ALL, 0u, 1u },
        { MM_TRUE, 1u, 0x00020003u, 0x5FFFCu, 1u },
        { MM_TRUE, 1u, 0x00020003u, 0x60000u, 0u },
        { MM_TRUE, 1u, 0x00020003u, 0x9FFFCu, 0u },
        { MM_TRUE, 1u, 0x00020003u, 0xA0000u, 1u },
    };
    mm_u32 port;
    mm_u32 zone;
    size_t i;

    for (port = 0; port < p->ports; ++port) {
        for (zone = 0; zone <= 8u; zone += 8u) {
            for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
                if (check_mpcwm_case(p, port, zone, &cases[i]) != 0) {
                    printf("  port %u, subregion at +%u, case %u\n", (unsigned)port + 1u,
                           (unsigned)zone, (unsigned)i);
                    return 1;
                }
            }
        }
    }
    return 0;
}

static enum mm_sec_state attr_nonsecure(void *opaque, mm_u32 addr)
{
    (void)opaque;
    (void)addr;
    return MM_NONSECURE;
}

/* The transaction counts, not the CPU state: SAU attribution, DMA, range edge. */
static int test_mpcwm_transaction(const struct part *p)
{
    const char *secure = "[OCTOSPI1] warning: GTZC MPCWM1 opens the range";
    mm_u32 before = count_warnings(secure);
    mm_u32 v = 0u;
    int rc = 1;

    if (setup(p, PSRAM, 0)) goto out;
    wr(MPCBB1_SECCFGR, 0u);
    enable_port(O1, 22u);
    memory_mapped(O1);
    CHECK(win_wr(WIN1, 4, 0x11223344u) && win_wr(WIN1 + 0x1FFFCu, 4, 0x11223344u));

    mm_memmap_set_bus_attr(&g_map, attr_nonsecure, 0);
    CHECK(win_rd(WIN1, 4) == 0u && win_wr(WIN1, 4, 0u));
    mm_memmap_set_bus_attr(&g_map, 0, 0);
    CHECK(win_rd(WIN1, 4) == 0x11223344u);

    v = 0x55667788u;
    memcpy(g_ram, &v, 4u);
    dma_start(SINC | DINC, SWREQ, g_base, WIN1, 4u);
    CHECK(win_rd(WIN1, 4) == 0x11223344u);
    CHECK(count_warnings(secure) == before);

    wr(TZSC_MPCWM1, 1u);
    wr(TZSC_MPCWM1 + 4u, 0x00010000u);
    dma_start(SINC | DINC, SWREQ, g_base, WIN1, 4u);
    CHECK(mm_memmap_read(&g_map, MM_NONSECURE, WIN1, 4, &v) && v == 0x55667788u);
    CHECK(mm_memmap_read(&g_map, MM_NONSECURE, WIN1 + 0x1FFFCu, 4, &v) && v == 0x11223344u);
    CHECK(mm_memmap_read(&g_map, MM_NONSECURE, WIN1 + 0x1FFFEu, 4, &v) && v == 0u);
    CHECK(count_warnings(secure) == before);
    CHECK(win_rd(WIN1, 4) == 0x55667788u && win_rd(WIN1, 4) == 0x55667788u);
    CHECK(count_warnings(secure) == before + 1u);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_reset(const struct part *p)
{
    mm_u64 busy;
    int rc = 1;

    if (setup(p, NOR, 0)) goto out;
    enable_port(O1, 23u);
    CHECK(nor_wren(O1));
    command(O1, PHASES(1, 1, 3, 0), 0u, 0x20u, 0u, 0u);
    busy = 45000u * (stm32h5_cpu_hz() / 1000000u);
    CHECK(bring_up(p));
    CHECK(rd(O1 + DCR1) == 0u);
    enable_port(O1, 23u);
    tk(busy - 1u);
    CHECK((read_bytes(O1, PHASES(1, 0, 0, 1), 0x05u, 1u) & 1u) == 1u);
    tk(1u);
    CHECK((read_bytes(O1, PHASES(1, 0, 0, 1), 0x05u, 1u) & 1u) == 0u);

    if (setup(p, PSRAM, 0)) goto out;
    enable_port(O1, 22u);
    memory_mapped(O1);
    CHECK(win_wr(WIN1 + 0x40u, 4, 0xCAFEF00Du));
    p->mmio_reset();
    mm_timer_reset(&g_cfg);
    clocks_on();
    CHECK(rd(O1 + CR) == 0u && !win_ok(WIN1));
    enable_port(O1, 22u);
    memory_mapped(O1);
    CHECK(win_rd(WIN1 + 0x40u, 4) == 0xCAFEF00Du);
    CHECK(abort_ok(O1));
    CHECK(dma_receive(O1, 57u, 0x40u, g_base, 4u));
    CHECK(g_ram[0] == 0x0Du && g_ram[3] == 0xCAu);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_protection(const struct part *p)
{
    static const enum mm_access_type rw[2] = { MM_ACCESS_READ, MM_ACCESS_WRITE };
    struct mm_prot_ctx prot;
    struct mm_scs scs;
    mm_u32 base;
    mm_u32 w;
    mm_u32 i;
    int rc = 1;

    if (setup(p, PSRAM, 0)) goto out;
    memset(&prot, 0, sizeof(prot));
    mm_scs_init(&scs, 0x410fc241u);
    mm_prot_init(&prot, &scs, &g_cfg, 0);
    CHECK(g_cfg.octospi->register_prot(&prot));
    CHECK(prot.count == 2u * p->ports);
    for (w = 0; w < p->ports; ++w) {
        base = g_cfg.octospi->window[w];
        scs.sau_ctrl = 0u;
        for (i = 0; i < 2u; ++i) {
            CHECK(mm_prot_interceptor(&prot, rw[i], MM_SECURE, base, 4));
            CHECK(!mm_prot_interceptor(&prot, rw[i], MM_NONSECURE, base, 4));
        }
        scs.sau_ctrl = 1u;
        scs.sau_rbar[0] = base;
        scs.sau_rlar[0] = (base + 0x0FFFFFE0u) | 1u;
        for (i = 0; i < 2u; ++i) {
            CHECK(mm_prot_interceptor(&prot, rw[i], MM_SECURE, base + 0x0FFFFFFCu, 4));
            CHECK(mm_prot_interceptor(&prot, rw[i], MM_NONSECURE, base + 0x0FFFFFFCu, 4));
        }
        CHECK(!mm_prot_interceptor(&prot, MM_ACCESS_EXEC, MM_SECURE, base, 2));
        CHECK(!mm_prot_interceptor(&prot, MM_ACCESS_EXEC, MM_NONSECURE, base, 2));
    }
    prot.count = sizeof(prot.regions) / sizeof(prot.regions[0]) - 1u;
    CHECK(!g_cfg.octospi->register_prot(&prot));
    rc = 0;
out:
    teardown();
    return rc;
}

int main(void)
{
    struct {
        const char *name;
        int (*fn)(const struct part *p);
    } tests[] = {
        { "map", test_map },
        { "nor", test_nor },
        { "psram_window", test_psram_window },
        { "dma", test_dma },
        { "two_ports", test_two_ports },
        { "ospim", test_ospim },
        { "gates", test_gates },
        { "mpcwm", test_mpcwm },
        { "mpcwm_transaction", test_mpcwm_transaction },
        { "reset", test_reset },
        { "protection", test_protection },
    };
    size_t i;
    size_t j;
    int failures = 0;
    int rc;

    if (freopen(g_log_path, "w", stderr) == 0) {
        printf("cannot redirect stderr\n");
        return 1;
    }
    for (j = 0; j < sizeof(g_parts) / sizeof(g_parts[0]); ++j) {
        for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
            rc = tests[i].fn(&g_parts[j]);
            printf("%-10s %-20s %s\n", g_parts[j].name, tests[i].name, rc == 0 ? "PASS" : "FAIL");
            if (rc != 0) failures++;
        }
    }
    remove(g_log_path);
    return (failures == 0) ? 0 : 1;
}
