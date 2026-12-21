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

/* SPI -> request router -> GPDMA -> RAM on the H5 memory map. */

#include <stdio.h>
#include <string.h>
#include "m33mu/cpu_db.h"
#include "m33mu/memmap.h"
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/spi_bus.h"
#include "m33mu/target.h"
#include "m33mu/target_hal.h"
#include "stm32_gpdma.h"
#include "stm32h563/stm32h563_mmio.h"
#include "stm32h533/stm32h533_mmio.h"
#include "stm32h5f4/stm32h5f4_mmio.h"

#define SPI1      0x40013000u
#define SPI_CR1   0x00u
#define SPI_CR2   0x04u
#define SPI_CFG1  0x08u
#define SPI_CFG2  0x0Cu
#define SPI_SR    0x14u
#define SPI_TXDR  0x20u
#define SPI_RXDR  0x30u

#define SPE       (1u << 0)
#define CSTART    (1u << 9)
#define CSUSP     (1u << 10)
#define RXDMAEN   (1u << 14)
#define TXDMAEN   (1u << 15)
#define DSIZE16   15u
#define MASTER    (1u << 22)
#define COMM_TX   (1u << 17)
#define COMM_RX   (2u << 17)
#define SR_RXP    (1u << 0)
#define SR_EOT    (1u << 3)
#define SR_SUSP   (1u << 11)

#define SPI1_RX   6u
#define SPI1_TX   7u

#define GP1      0x40020000u
#define GP1_CH0_IRQ 27u
#define CH(c, r) (STM32_GPDMA_CH_BASE + STM32_GPDMA_CH_STRIDE * (c) + (r))
#define SINC     (1u << 3)
#define DINC     (1u << 19)
#define HW       ((1u << 0) | (1u << 16))
#define UT1      (1u << 31)
#define UT2      (1u << 30)
#define UB1      (1u << 29)
#define USA      (1u << 28)
#define UDA      (1u << 27)
#define ULL      (1u << 16)
#define ALL_U    (UT1 | UT2 | UB1 | USA | UDA | ULL)
#define EN       STM32_GPDMA_CxCR_EN
#define TCIE     STM32_GPDMA_CxCR_TCIE
#define HTIE     STM32_GPDMA_CxCR_HTIE
#define TCF      STM32_GPDMA_CxSR_TCF
#define HTF      STM32_GPDMA_CxSR_HTF

#define RAM_SIZE 0x10000u

#define CHECK(c) do { if (!(c)) { printf("  line %d: %s\n", __LINE__, #c); goto out; } } while (0)

struct part {
    const char *name;
    void (*mmio_reset)(void);
    mm_bool (*register_mmio)(struct mmio_bus *bus);
    void (*gpdma_set_nvic)(struct mm_nvic *nvic);
};

static const struct part g_parts[] = {
    { "stm32h5f4", mm_stm32h5f4_mmio_reset, mm_stm32h5f4_register_mmio, mm_stm32h5f4_gpdma_set_nvic },
    { "stm32h563", mm_stm32h563_mmio_reset, mm_stm32h563_register_mmio, mm_stm32h563_gpdma_set_nvic },
    { "stm32h533", mm_stm32h533_mmio_reset, mm_stm32h533_register_mmio, mm_stm32h533_gpdma_set_nvic },
};

/* Returns 0, 1, 2, ... and keeps what it was sent. */
struct seq_dev {
    mm_u8 next;
    mm_u8 seen[256];
    int xfers;
};

static struct mm_target_cfg g_cfg;
static struct mm_memmap g_map;
static struct mmio_region g_regions[512];
static mm_u8 g_ram[RAM_SIZE];
static struct mm_nvic g_nvic;
static struct seq_dev g_dev;
static mm_u32 g_base;
static mm_u32 g_rx;
static mm_u32 g_tx;
static mm_u32 g_node;

static mm_u8 seq_xfer(void *opaque, mm_u8 out)
{
    struct seq_dev *d = (struct seq_dev *)opaque;
    d->seen[d->xfers & 0xFF] = out;
    d->xfers++;
    return d->next++;
}

static void wr(mm_u32 addr, mm_u32 v)
{
    (void)mmio_bus_write(&g_map.mmio, addr, 4, v);
}

static mm_u32 rd(mm_u32 addr)
{
    mm_u32 v = 0xDEADBEEFu;
    if (!mmio_bus_read(&g_map.mmio, addr, 4, &v)) return 0xDEADBEEFu;
    return v;
}

static mm_u8 ram8(mm_u32 addr)
{
    return g_ram[addr - g_base];
}

static mm_u32 ram16(mm_u32 addr)
{
    mm_u32 o = addr - g_base;
    return (mm_u32)g_ram[o] | ((mm_u32)g_ram[o + 1u] << 8);
}

static void ram_wr32(mm_u32 addr, mm_u32 v)
{
    mm_u32 o = addr - g_base;
    g_ram[o] = (mm_u8)(v & 0xFFu);
    g_ram[o + 1u] = (mm_u8)((v >> 8) & 0xFFu);
    g_ram[o + 2u] = (mm_u8)((v >> 16) & 0xFFu);
    g_ram[o + 3u] = (mm_u8)((v >> 24) & 0xFFu);
}

static void spi_devices_init(void)
{
    mm_target_spi_reset(&g_cfg);
    mm_target_spi_init(&g_cfg, &g_map.mmio, &g_nvic);
}

/* The way mm_execution_state brings a part up: SoC reset, MMIO (router), then SPI init. */
static int setup(const struct part *p)
{
    struct mm_target_cfg ram;
    struct mm_spi_device dev;
    mm_u32 i;

    if (!mm_cpu_lookup(p->name, &g_cfg)) return 1;
    mmio_set_active_sec(MM_SECURE);
    memset(g_ram, 0, sizeof(g_ram));
    memset(&g_dev, 0, sizeof(g_dev));
    mm_memmap_init(&g_map, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    ram = g_cfg;
    ram.ram_regions = 0;
    ram.ram_region_count = 0u;
    ram.ram_size_s = RAM_SIZE;
    ram.ram_size_ns = RAM_SIZE;
    if (!mm_memmap_configure_ram(&g_map, &ram, g_ram, MM_TRUE)) return 1;
    g_base = ram.ram_base_ns;
    g_node = g_base + 0x800u;
    g_rx = g_base + 0x1000u;
    g_tx = g_base + 0x2000u;
    for (i = 0; i < 64u; ++i) {
        g_ram[g_tx - g_base + i] = (mm_u8)(0xA0u + i);
    }
    p->mmio_reset();
    if (!p->register_mmio(&g_map.mmio)) return 1;
    mm_nvic_init(&g_nvic);
    mm_nvic_set_lines(&g_nvic, g_cfg.irq_lines);
    p->gpdma_set_nvic(&g_nvic);
    mm_spi_bus_clear();
    memset(&dev, 0, sizeof(dev));
    dev.bus = 1;
    dev.xfer = seq_xfer;
    dev.opaque = &g_dev;
    if (!mm_spi_bus_register_device(&dev)) return 1;
    spi_devices_init();
    return 0;
}

static void teardown(void)
{
    mm_target_spi_reset(&g_cfg);
    mm_spi_bus_clear();
    mmio_set_active_sec(MM_SECURE);
}

static void dma_prog(mm_u32 c, mm_u32 tr1, mm_u32 line, mm_u32 sar, mm_u32 bytes, mm_u32 dar, mm_u32 llr)
{
    wr(GP1 + CH(c, STM32_GPDMA_CxLBAR), g_base & 0xFFFF0000u);
    wr(GP1 + CH(c, STM32_GPDMA_CxTR1), tr1);
    wr(GP1 + CH(c, STM32_GPDMA_CxTR2), line);
    wr(GP1 + CH(c, STM32_GPDMA_CxBR1), bytes);
    wr(GP1 + CH(c, STM32_GPDMA_CxSAR), sar);
    wr(GP1 + CH(c, STM32_GPDMA_CxDAR), dar);
    wr(GP1 + CH(c, STM32_GPDMA_CxLLR), llr);
}

static void dma_cr(mm_u32 c, mm_u32 v)
{
    wr(GP1 + CH(c, STM32_GPDMA_CxCR), v);
}

static mm_u32 dma_sr(mm_u32 c)
{
    return rd(GP1 + CH(c, STM32_GPDMA_CxSR));
}

/* HAL_SPI_TransmitReceive_DMA order: RX channel, RXDMAEN, TX channel, TSIZE, TXDMAEN, SPE, CSTART. */
static int test_full_duplex_hal_order(const struct part *p)
{
    int rc = 1;
    mm_u32 i;
    if (setup(p)) goto out;
    wr(SPI1 + SPI_CFG2, MASTER);
    wr(SPI1 + SPI_CFG1, 0u);
    dma_prog(0, DINC, SPI1_RX, SPI1 + SPI_RXDR, 16u, g_rx, 0u);
    dma_cr(0, EN | TCIE);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    dma_prog(1, SINC, SPI1_TX, g_tx, 16u, SPI1 + SPI_TXDR, 0u);
    dma_cr(1, EN);
    wr(SPI1 + SPI_CR2, 16u);
    wr(SPI1 + SPI_CFG1, RXDMAEN | TXDMAEN);
    wr(SPI1 + SPI_CR1, SPE);
    CHECK(g_dev.xfers == 0);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 16);
    for (i = 0; i < 16u; ++i) {
        CHECK(ram8(g_rx + i) == i);
        CHECK(g_dev.seen[i] == (mm_u8)(0xA0u + i));
    }
    CHECK((dma_sr(0) & TCF) != 0u && (dma_sr(1) & TCF) != 0u);
    CHECK(mm_nvic_is_pending(&g_nvic, GP1_CH0_IRQ));
    CHECK((rd(SPI1 + SPI_SR) & (SR_EOT | SR_RXP)) == SR_EOT);
    CHECK((rd(SPI1 + SPI_CR1) & CSTART) == 0u);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_tx_only(const struct part *p)
{
    int rc = 1;
    if (setup(p)) goto out;
    wr(SPI1 + SPI_CFG2, MASTER | COMM_TX);
    dma_prog(1, SINC, SPI1_TX, g_tx, 8u, SPI1 + SPI_TXDR, 0u);
    dma_cr(1, EN);
    wr(SPI1 + SPI_CR2, 8u);
    wr(SPI1 + SPI_CFG1, TXDMAEN);
    wr(SPI1 + SPI_CR1, SPE);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 8);
    CHECK(g_dev.seen[7] == 0xA7u);
    CHECK((rd(SPI1 + SPI_SR) & (SR_EOT | SR_RXP)) == SR_EOT);
    CHECK((dma_sr(1) & TCF) != 0u);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_rx_only(const struct part *p)
{
    int rc = 1;
    mm_u32 i;
    if (setup(p)) goto out;
    wr(SPI1 + SPI_CFG2, MASTER | COMM_RX);
    dma_prog(0, DINC, SPI1_RX, SPI1 + SPI_RXDR, 40u, g_rx, 0u);
    dma_cr(0, EN);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    wr(SPI1 + SPI_CR2, 40u);
    wr(SPI1 + SPI_CR1, SPE);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 40);
    for (i = 0; i < 40u; ++i) {
        CHECK(ram8(g_rx + i) == i);
    }
    CHECK(g_dev.seen[0] == 0xFFu);
    CHECK((rd(SPI1 + SPI_SR) & (SR_EOT | SR_RXP)) == SR_EOT);
    CHECK((dma_sr(0) & TCF) != 0u);
    rc = 0;
out:
    teardown();
    return rc;
}

static int test_frames16_halfword_beats(const struct part *p)
{
    int rc = 1;
    if (setup(p)) goto out;
    wr(SPI1 + SPI_CFG2, MASTER);
    wr(SPI1 + SPI_CFG1, DSIZE16);
    dma_prog(0, HW | DINC, SPI1_RX, SPI1 + SPI_RXDR, 8u, g_rx, 0u);
    dma_cr(0, EN);
    wr(SPI1 + SPI_CFG1, DSIZE16 | RXDMAEN);
    dma_prog(1, HW | SINC, SPI1_TX, g_tx, 8u, SPI1 + SPI_TXDR, 0u);
    dma_cr(1, EN);
    wr(SPI1 + SPI_CR2, 4u);
    wr(SPI1 + SPI_CFG1, DSIZE16 | RXDMAEN | TXDMAEN);
    wr(SPI1 + SPI_CR1, SPE);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 8);
    CHECK(ram16(g_rx) == 0x0100u && ram16(g_rx + 6u) == 0x0706u);
    CHECK(g_dev.seen[0] == 0xA0u && g_dev.seen[1] == 0xA1u && g_dev.seen[7] == 0xA7u);
    CHECK((rd(SPI1 + SPI_SR) & SR_EOT) != 0u);
    CHECK((dma_sr(0) & TCF) != 0u && (dma_sr(1) & TCF) != 0u);
    rc = 0;
out:
    teardown();
    return rc;
}

/* HAL_SPI_Receive_DMA with a circular list: TSIZE = 0, 32 frames per pass, stopped by CSUSP. */
static int test_circular_rx_only(const struct part *p)
{
    int rc = 1;
    mm_u32 i;
    int frozen;
    if (setup(p)) goto out;
    ram_wr32(g_node, DINC);
    ram_wr32(g_node + 4u, SPI1_RX);
    ram_wr32(g_node + 8u, 16u);
    ram_wr32(g_node + 12u, SPI1 + SPI_RXDR);
    ram_wr32(g_node + 16u, g_rx);
    ram_wr32(g_node + 20u, ALL_U | (g_node & 0xFFFCu));
    dma_prog(0, 0u, 0u, 0u, 0u, 0u, ALL_U | (g_node & 0xFFFCu));
    dma_cr(0, EN | HTIE | TCIE);
    wr(SPI1 + SPI_CFG2, MASTER | COMM_RX);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    wr(SPI1 + SPI_CR2, 0u);
    wr(SPI1 + SPI_CR1, SPE);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 32);
    CHECK((dma_sr(0) & (TCF | HTF)) == (TCF | HTF));
    CHECK(mm_nvic_is_pending(&g_nvic, GP1_CH0_IRQ));
    for (i = 0; i < 16u; ++i) {
        CHECK(ram8(g_rx + i) == 16u + i);
    }
    mm_target_spi_poll(&g_cfg);
    CHECK(g_dev.xfers == 64);
    CHECK(ram8(g_rx) == 48u && ram8(g_rx + 15u) == 63u);
    wr(SPI1 + SPI_CR1, rd(SPI1 + SPI_CR1) | CSUSP);
    CHECK((rd(SPI1 + SPI_SR) & SR_SUSP) != 0u);
    CHECK((rd(SPI1 + SPI_CR1) & CSTART) == 0u);
    frozen = g_dev.xfers;
    mm_target_spi_poll(&g_cfg);
    CHECK(g_dev.xfers == frozen);
    rc = 0;
out:
    teardown();
    return rc;
}

/* A SoC reset touches neither the router nor the SPI; a target reset rebuilds both. */
static int test_resets_keep_bindings(const struct part *p)
{
    int rc = 1;
    if (setup(p)) goto out;
    p->mmio_reset();
    wr(SPI1 + SPI_CFG2, MASTER | COMM_RX);
    dma_prog(0, DINC, SPI1_RX, SPI1 + SPI_RXDR, 4u, g_rx, 0u);
    dma_cr(0, EN);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    wr(SPI1 + SPI_CR2, 4u);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 4 && ram8(g_rx + 3u) == 3u);

    teardown();
    if (setup(p)) goto out;
    wr(SPI1 + SPI_CFG2, MASTER | COMM_RX);
    dma_prog(0, DINC, SPI1_RX, SPI1 + SPI_RXDR, 4u, g_rx, 0u);
    dma_cr(0, EN);
    wr(SPI1 + SPI_CFG1, RXDMAEN);
    wr(SPI1 + SPI_CR2, 4u);
    wr(SPI1 + SPI_CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 4 && ram8(g_rx + 3u) == 3u);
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
        { "full_duplex_hal_order", test_full_duplex_hal_order },
        { "tx_only", test_tx_only },
        { "rx_only", test_rx_only },
        { "frames16_halfword_beats", test_frames16_halfword_beats },
        { "circular_rx_only", test_circular_rx_only },
        { "resets_keep_bindings", test_resets_keep_bindings },
    };
    size_t i;
    size_t j;
    int failures = 0;
    int rc;

    for (j = 0; j < sizeof(g_parts) / sizeof(g_parts[0]); ++j) {
        for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
            rc = tests[i].fn(&g_parts[j]);
            printf("%-10s %-35s %s\n", g_parts[j].name, tests[i].name, rc == 0 ? "PASS" : "FAIL");
            if (rc != 0) failures++;
        }
    }
    return (failures == 0) ? 0 : 1;
}
