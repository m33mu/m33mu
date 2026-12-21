/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/spi_bus.h"
#include "m33mu/snapshot.h"
#include "stm32_spi.h"

struct fake_spi_dev {
    mm_u8 response;
    int xfer_count;
    int end_count;
    int poll_count;
};

static mm_u8 fake_xfer(void *opaque, mm_u8 out)
{
    struct fake_spi_dev *dev = (struct fake_spi_dev *)opaque;
    dev->xfer_count++;
    dev->response = (mm_u8)(out ^ 0xFFu);
    return dev->response;
}

static void fake_end(void *opaque)
{
    struct fake_spi_dev *dev = (struct fake_spi_dev *)opaque;
    dev->end_count++;
}

static mm_u8 fake_cs_level(void *opaque)
{
    struct fake_spi_dev *dev = (struct fake_spi_dev *)opaque;
    dev->poll_count++;
    return 0u;
}

static int test_u585_cs_polling(void)
{
    static const mm_u32 bases[] = { 0x40013000u };
    static const mm_u32 bases_sec[] = { 0x50013000u };
    static const int irq_map[] = { 59 };
    struct stm32_spi_config cfg;
    struct stm32_spi_state state;
    struct mmio_bus bus;
    struct mmio_region regions[4];
    struct mm_nvic nvic;
    struct fake_spi_dev dev;
    struct mm_spi_device spi_dev;

    mm_spi_bus_clear();
    memset(&cfg, 0, sizeof(cfg));
    memset(&state, 0, sizeof(state));
    memset(&dev, 0, sizeof(dev));
    memset(&spi_dev, 0, sizeof(spi_dev));
    mm_nvic_init(&nvic);
    mmio_bus_init(&bus, regions, 4);

    cfg.bases = bases;
    cfg.bases_sec = bases_sec;
    cfg.irq_map = irq_map;
    cfg.count = 1u;
    cfg.poll_cs = MM_TRUE;

    spi_dev.bus = 1;
    spi_dev.xfer = fake_xfer;
    spi_dev.end = fake_end;
    spi_dev.cs_level = fake_cs_level;
    spi_dev.opaque = &dev;
    if (!mm_spi_bus_register_device(&spi_dev)) return 1;

    stm32_spi_init(&state, &cfg, &bus, &nvic);
    if (!mmio_bus_write(&bus, bases[0] + 0x04u, 4, 1u)) return 1;
    if (!mmio_bus_write(&bus, bases[0] + 0x00u, 4, (1u << 0) | (1u << 9))) return 1;
    if (!mmio_bus_write(&bus, bases[0] + 0x20u, 1, 0x12u)) return 1;
    if (dev.xfer_count != 1) return 1;
    if (dev.end_count != 0) return 1;
    if (dev.poll_count < 3) return 1;
    return 0;
}

static int test_h5_snapshot_roundtrip(void)
{
    static const mm_u32 bases[] = { 0x40013000u };
    static const mm_u32 bases_sec[] = { 0x50013000u };
    static const int irq_map[] = { 55 };
    static const char *const names[] = { "SPI1" };
    struct stm32_spi_config cfg;
    struct stm32_spi_state src_state;
    struct stm32_spi_state dst_state;
    struct mmio_bus src_bus;
    struct mmio_bus dst_bus;
    struct mmio_region src_regions[4];
    struct mmio_region dst_regions[4];
    struct mm_nvic src_nvic;
    struct mm_nvic dst_nvic;
    struct fake_spi_dev dev;
    struct mm_spi_device spi_dev;
    mm_u8 snap_buf[512];
    struct mm_snapshot_writer w;
    struct mm_snapshot_reader r;
    mm_u32 value = 0;

    mm_spi_bus_clear();
    memset(&cfg, 0, sizeof(cfg));
    memset(&src_state, 0, sizeof(src_state));
    memset(&dst_state, 0, sizeof(dst_state));
    memset(&dev, 0, sizeof(dev));
    memset(&spi_dev, 0, sizeof(spi_dev));
    memset(snap_buf, 0, sizeof(snap_buf));
    mm_nvic_init(&src_nvic);
    mm_nvic_init(&dst_nvic);
    mmio_bus_init(&src_bus, src_regions, 4);
    mmio_bus_init(&dst_bus, dst_regions, 4);

    cfg.bases = bases;
    cfg.bases_sec = bases_sec;
    cfg.irq_map = irq_map;
    cfg.names = names;
    cfg.count = 1u;
    cfg.enable_snapshot = MM_TRUE;

    spi_dev.bus = 1;
    spi_dev.xfer = fake_xfer;
    spi_dev.end = fake_end;
    spi_dev.opaque = &dev;
    if (!mm_spi_bus_register_device(&spi_dev)) return 1;

    stm32_spi_init(&src_state, &cfg, &src_bus, &src_nvic);
    if (!mmio_bus_write(&src_bus, bases[0] + 0x04u, 4, 1u)) return 1;
    if (!mmio_bus_write(&src_bus, bases[0] + 0x00u, 4, (1u << 0) | (1u << 9))) return 1;
    if (!mmio_bus_write(&src_bus, bases[0] + 0x20u, 1, 0x22u)) return 1;

    mm_snapshot_writer_init(&w, snap_buf, (mm_u32)sizeof(snap_buf));
    if (!mmio_bus_save(&src_bus, &w)) return 1;

    stm32_spi_init(&dst_state, &cfg, &dst_bus, &dst_nvic);
    mm_snapshot_reader_init(&r, snap_buf, mm_snapshot_bytes_used(&w));
    if (!mmio_bus_load(&dst_bus, &r)) return 1;
    if (!mmio_bus_read(&dst_bus, bases[0] + 0x30u, 1, &value)) return 1;
    if ((value & 0xFFu) != 0xDDu) return 1;
    return 0;
}

#define B0       0x40013000u
#define CR1      0x00u
#define CR2      0x04u
#define CFG1     0x08u
#define CFG2     0x0Cu
#define IER      0x10u
#define SR       0x14u
#define IFCR     0x18u
#define TXDR     0x20u
#define RXDR     0x30u

#define SPE      (1u << 0)
#define CSTART   (1u << 9)
#define CSUSP    (1u << 10)
#define HDDIR    (1u << 11)
#define RXDMAEN  (1u << 14)
#define TXDMAEN  (1u << 15)
#define DSIZE16  15u
#define MASTER   (1u << 22)
#define COMM_TX  (1u << 17)
#define COMM_RX  (2u << 17)
#define COMM_HD  (3u << 17)
#define EOTIE    (1u << 3)

#define RXP      (1u << 0)
#define EOT      (1u << 3)
#define TXTF     (1u << 4)
#define SUSPF    (1u << 11)
#define TXC      (1u << 12)
#define RXPLVL(sr) (((sr) >> 13) & 3u)

#define LINE_RX  6
#define LINE_TX  7

#define CHECK(c) do { if (!(c)) { printf("  line %d: %s\n", __LINE__, #c); return 1; } } while (0)

/* Returns 0, 1, 2, ... and records what it was sent. */
struct seq_dev {
    mm_u8 next;
    mm_u8 last_out;
    int xfers;
};

static struct seq_dev g_dev;
static struct stm32_spi_state g_st;
static struct mmio_bus g_bus;
static struct mmio_region g_regs[4];
static struct mm_nvic g_nvic;
static struct stm32_spi_config g_cfg;

static const mm_u32 g_bases[] = { B0 };
static const mm_u32 g_bases_sec[] = { 0x50013000u };
static const int g_irq[] = { 55 };
static const char *const g_names[] = { "SPI1" };
static const int g_rx_line[] = { LINE_RX };
static const int g_tx_line[] = { LINE_TX };

/* Fake GPDMA: TX copies from tx_buf, RX into rx_buf, logging the order. */
struct fake_dma {
    mm_u8 tx_buf[256];
    mm_u32 tx_len;
    mm_u32 tx_pos;
    mm_u8 rx_buf[256];
    mm_u32 rx_len;
    mm_u32 rx_pos;
    char log[64];
    mm_u32 log_len;
    mm_bool rx_endless;
    mm_bool tx_no_access;
    mm_bool rx_no_access;
    mm_bool rx_hold;
    mm_u32 wake_rx_at_tx;      /* 1-based TX beat that releases rx_hold, 0: never */
    int calls;
    int bound_lines[8];
    int bound_count;
    void *bound_ctx;
};

static struct fake_dma g_dma;

static mm_u8 seq_xfer(void *opaque, mm_u8 out)
{
    struct seq_dev *d = (struct seq_dev *)opaque;
    d->last_out = out;
    d->xfers++;
    return d->next++;
}

static void dma_log(char c)
{
    if (g_dma.log_len + 1u < sizeof(g_dma.log)) {
        g_dma.log[g_dma.log_len++] = c;
        g_dma.log[g_dma.log_len] = '\0';
    }
}

static enum stm32_dma_req_result fake_request(mm_u32 line)
{
    mm_u32 v = 0;
    g_dma.calls++;
    if (line == (mm_u32)LINE_TX) {
        if (g_dma.tx_pos >= g_dma.tx_len) return STM32_DMA_REQ_NONE;
        dma_log('T');
        if (g_dma.wake_rx_at_tx == g_dma.tx_pos + 1u) {
            g_dma.rx_hold = MM_FALSE;
            stm32_spi_dma_ready(g_dma.bound_ctx);
        }
        if (!g_dma.tx_no_access) {
            (void)mmio_bus_write(&g_bus, B0 + TXDR, 1, g_dma.tx_buf[g_dma.tx_pos]);
        }
        g_dma.tx_pos++;
        return (g_dma.tx_pos == g_dma.tx_len) ? STM32_DMA_REQ_LAST : STM32_DMA_REQ_SERVED;
    }
    if (line == (mm_u32)LINE_RX) {
        if (g_dma.rx_hold) return STM32_DMA_REQ_NONE;
        if (!g_dma.rx_endless && g_dma.rx_pos >= g_dma.rx_len) return STM32_DMA_REQ_NONE;
        dma_log('R');
        if (g_dma.rx_no_access) return STM32_DMA_REQ_SERVED;
        (void)mmio_bus_read(&g_bus, B0 + RXDR, 1, &v);
        g_dma.rx_buf[g_dma.rx_pos % sizeof(g_dma.rx_buf)] = (mm_u8)v;
        g_dma.rx_pos++;
        return STM32_DMA_REQ_SERVED;
    }
    return STM32_DMA_REQ_NONE;
}

static void fake_bind(mm_u32 line, void (*ready)(void *ctx), void *ctx)
{
    (void)ready;
    if (g_dma.bound_count < 8) {
        g_dma.bound_lines[g_dma.bound_count++] = (int)line;
    }
    g_dma.bound_ctx = ctx;
}

static int setup(mm_bool with_dma)
{
    struct mm_spi_device dev;
    mm_spi_bus_clear();
    memset(&g_dev, 0, sizeof(g_dev));
    memset(&g_dma, 0, sizeof(g_dma));
    memset(&g_cfg, 0, sizeof(g_cfg));
    memset(&g_st, 0, sizeof(g_st));
    memset(&dev, 0, sizeof(dev));
    mm_nvic_init(&g_nvic);
    mmio_bus_init(&g_bus, g_regs, 4);
    g_cfg.bases = g_bases;
    g_cfg.bases_sec = g_bases_sec;
    g_cfg.irq_map = g_irq;
    g_cfg.names = g_names;
    g_cfg.count = 1u;
    g_cfg.enable_snapshot = MM_TRUE;
    g_cfg.poll_cs = MM_TRUE;
    if (with_dma) {
        g_cfg.dma_rx_line = g_rx_line;
        g_cfg.dma_tx_line = g_tx_line;
        g_cfg.dma_request = fake_request;
        g_cfg.dma_bind = fake_bind;
    }
    dev.bus = 1;
    dev.xfer = seq_xfer;
    dev.opaque = &g_dev;
    if (!mm_spi_bus_register_device(&dev)) return 1;
    stm32_spi_init(&g_st, &g_cfg, &g_bus, &g_nvic);
    return 0;
}

static void w(mm_u32 off, mm_u32 v)
{
    (void)mmio_bus_write(&g_bus, B0 + off, 4, v);
}

static void w8(mm_u32 off, mm_u32 v)
{
    (void)mmio_bus_write(&g_bus, B0 + off, 1, v);
}

static mm_u32 r(mm_u32 off)
{
    mm_u32 v = 0xDEADBEEFu;
    (void)mmio_bus_read(&g_bus, B0 + off, 4, &v);
    return v;
}

static mm_u32 r16(mm_u32 off)
{
    mm_u32 v = 0xDEADBEEFu;
    (void)mmio_bus_read(&g_bus, B0 + off, 2, &v);
    return v;
}

static mm_bool irq_pending(void)
{
    return mm_nvic_is_pending(&g_nvic, 55u);
}

static int test_tsize_counts_frames(void)
{
    mm_u32 sr;
    CHECK(setup(MM_FALSE) == 0);
    w(CFG1, DSIZE16);
    w(CR2, 2u);
    w(CR1, SPE | CSTART);
    (void)mmio_bus_write(&g_bus, B0 + TXDR, 2, 0x1234u);
    sr = r(SR);
    CHECK((sr & EOT) == 0u);
    CHECK((sr & RXP) != 0u);
    CHECK(RXPLVL(sr) == 1u);
    CHECK((sr & TXC) == 0u);
    CHECK((r(CR1) & CSTART) != 0u);
    (void)mmio_bus_write(&g_bus, B0 + TXDR, 2, 0x5678u);
    sr = r(SR);
    CHECK((sr & EOT) != 0u && (sr & TXTF) != 0u && (sr & TXC) != 0u);
    CHECK((r(CR1) & CSTART) == 0u);
    CHECK(g_dev.xfers == 4);
    CHECK(r16(RXDR) == 0x0100u);
    CHECK(r16(RXDR) == 0x0302u);
    CHECK((r(SR) & RXP) == 0u);
    CHECK((r(SR) & (1u << 10)) == 0u);
    return 0;
}

static int test_tx_only_keeps_rx_empty(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER | COMM_TX);
    w(CR2, 3u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w8(TXDR, 2u);
    w8(TXDR, 3u);
    CHECK((r(SR) & RXP) == 0u);
    CHECK((r(SR) & EOT) != 0u);
    CHECK(g_dev.xfers == 3);
    return 0;
}

static int test_rx_only_master_clocks(void)
{
    mm_u32 i;
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER | COMM_RX);
    w(CR2, 40u);
    w(CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 31);
    CHECK(g_dev.last_out == 0xFFu);
    w8(TXDR, 0x55u);
    CHECK(g_dev.xfers == 31);
    for (i = 0; i < 40u; ++i) {
        CHECK((r(SR) & RXP) != 0u);
        CHECK((r(RXDR) & 0xFFu) == i);
    }
    CHECK(g_dev.xfers == 40);
    CHECK((r(SR) & (EOT | RXP)) == EOT);
    CHECK((r(CR1) & CSTART) == 0u);
    return 0;
}

static int test_half_duplex_rx_clocks(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER | COMM_HD);
    w(CR2, 3u);
    w(CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 3);
    CHECK((r(SR) & EOT) != 0u);
    w(CR1, 0u);
    w(CR1, SPE | HDDIR);
    w(CR1, SPE | HDDIR | CSTART);
    CHECK(g_dev.xfers == 3);
    return 0;
}

static int test_rx_only_slave_does_not_clock(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, COMM_RX);
    w(CR2, 4u);
    w(CR1, SPE | CSTART);
    stm32_spi_poll(&g_st);
    CHECK(g_dev.xfers == 0);
    CHECK((r(SR) & RXP) == 0u);
    return 0;
}

/* tests/firmware/test-stm32h563 pattern: slave, CR1 |= CSTART per transfer, EOTC after. */
static int test_slave_fixture_pattern(void)
{
    int pass;
    mm_u32 i;
    CHECK(setup(MM_FALSE) == 0);
    w(CR1, 0u);
    w(CFG1, 0u);
    w(CFG2, 0u);
    w(CR1, SPE);
    for (pass = 0; pass < 2; ++pass) {
        w(CR2, (r(CR2) & ~0xFFFFu) | 2u);
        w(CR1, r(CR1) | CSTART);
        for (i = 0; i < 2u; ++i) {
            w(TXDR, 0xA0u + i);
            CHECK((r(SR) & RXP) != 0u);
            (void)r(RXDR);
        }
        CHECK((r(SR) & EOT) != 0u);
        w(IFCR, 1u << 3);
        CHECK((r(SR) & EOT) == 0u);
    }
    CHECK(g_dev.xfers == 4);
    return 0;
}

static int test_csusp_rmw_suspends(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER);
    w(CR2, 0u);
    w(IER, EOTIE);
    w(CR1, SPE | CSTART);
    w8(TXDR, 0x11u);
    CHECK((r(SR) & TXC) != 0u);
    w(CR1, r(CR1) | CSUSP);
    CHECK((r(CR1) & (CSTART | CSUSP)) == 0u);
    CHECK((r(SR) & SUSPF) != 0u);
    stm32_spi_poll(&g_st);
    CHECK(irq_pending());
    w(CR1, SPE | CSTART | CSUSP);
    CHECK((r(CR1) & CSTART) == 0u);
    w(IFCR, 1u << 11);
    CHECK((r(SR) & SUSPF) == 0u);
    w(CR1, 0u);
    CHECK((r(CR1) & SPE) == 0u);
    return 0;
}

static int test_flag_clearing(void)
{
    mm_u32 sr;
    CHECK(setup(MM_FALSE) == 0);
    w(CR2, 1u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w(IFCR, 1u << 4);
    sr = r(SR);
    CHECK((sr & EOT) != 0u && (sr & TXTF) == 0u);
    w(IFCR, 1u << 3);
    w(CR2, 1u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w(CR1, 0u);
    w(CR1, SPE);
    sr = r(SR);
    CHECK((sr & EOT) == 0u);
    CHECK((sr & TXTF) != 0u);
    return 0;
}

static int test_spe_off_mid_transfer(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CR2, 4u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w(CR1, 0u);
    CHECK((r(CR1) & (SPE | CSTART)) == 0u);
    CHECK((r(SR) & RXP) == 0u);
    CHECK((r(SR) & TXC) != 0u);
    w(CR1, SPE);
    w8(TXDR, 2u);
    CHECK((r(SR) & EOT) == 0u);
    return 0;
}

static int test_susp_survives_reenable(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER);
    w(CR2, 0u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w(CR1, SPE | CSTART | CSUSP);
    CHECK((r(SR) & SUSPF) != 0u);
    w(CR1, 0u);
    w(CR1, SPE);
    CHECK((r(SR) & SUSPF) != 0u);
    w(IFCR, 1u << 11);
    CHECK((r(SR) & SUSPF) == 0u);
    return 0;
}

static int test_eot_latched_until_enabled(void)
{
    CHECK(setup(MM_FALSE) == 0);
    w(CR2, 1u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    (void)r(RXDR);
    stm32_spi_poll(&g_st);
    CHECK(!irq_pending());
    w(IER, EOTIE);
    stm32_spi_poll(&g_st);
    CHECK(irq_pending());
    return 0;
}

static void dma_tx_fill(mm_u32 len)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        g_dma.tx_buf[i] = (mm_u8)(0x80u + i);
    }
    g_dma.tx_len = len;
}

static int test_dma_full_duplex(void)
{
    CHECK(setup(MM_TRUE) == 0);
    CHECK(g_dma.bound_count == 2 && g_dma.bound_lines[0] == LINE_RX && g_dma.bound_lines[1] == LINE_TX);
    dma_tx_fill(4u);
    g_dma.rx_len = 4u;
    w(CFG2, MASTER);
    w(CFG1, RXDMAEN);
    w(CFG1, RXDMAEN | TXDMAEN);
    w(CR2, 4u);
    w(CR1, SPE);
    CHECK(g_dma.calls == 0);
    w(CR1, SPE | CSTART);
    CHECK(strcmp(g_dma.log, "TRTRTRTR") == 0);
    CHECK(g_dma.rx_buf[0] == 0u && g_dma.rx_buf[3] == 3u);
    CHECK(g_dev.last_out == 0x83u);
    CHECK((r(SR) & (EOT | RXP)) == EOT);
    return 0;
}

static int test_dma_none_then_ready(void)
{
    CHECK(setup(MM_TRUE) == 0);
    w(CFG2, MASTER | COMM_TX);
    w(CFG1, TXDMAEN);
    w(CR2, 2u);
    w(CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 0);
    dma_tx_fill(2u);
    stm32_spi_dma_ready(g_dma.bound_ctx);
    CHECK(g_dev.xfers == 2);
    CHECK((r(SR) & EOT) != 0u);
    return 0;
}

static int test_dma_no_progress_guard(void)
{
    CHECK(setup(MM_TRUE) == 0);
    dma_tx_fill(8u);
    g_dma.tx_no_access = MM_TRUE;
    w(CFG2, MASTER | COMM_TX);
    w(CFG1, TXDMAEN);
    w(CR2, 8u);
    w(CR1, SPE | CSTART);
    CHECK(g_dma.calls == 1);
    CHECK(g_dev.xfers == 0);
    return 0;
}

static int test_dma_rx_no_progress_guard(void)
{
    CHECK(setup(MM_TRUE) == 0);
    g_dma.rx_endless = MM_TRUE;
    g_dma.rx_no_access = MM_TRUE;
    w(CFG2, MASTER | COMM_RX);
    w(CFG1, RXDMAEN);
    w(CR2, 40u);
    w(CR1, SPE | CSTART);
    CHECK(g_dma.calls == 1);
    CHECK(g_dev.xfers == 31);
    return 0;
}

static int test_dma_tx_disabled_no_request(void)
{
    CHECK(setup(MM_TRUE) == 0);
    dma_tx_fill(2u);
    w(CFG2, MASTER | COMM_TX);
    w(CR2, 2u);
    w(CR1, SPE | CSTART);
    stm32_spi_poll(&g_st);
    CHECK(g_dma.calls == 0);
    CHECK(g_dev.xfers == 0);
    w(CFG1, TXDMAEN);
    CHECK(g_dma.tx_pos == 2u);
    CHECK((r(SR) & EOT) != 0u);
    return 0;
}

static int test_dma_gating(void)
{
    CHECK(setup(MM_TRUE) == 0);
    dma_tx_fill(4u);
    g_dma.rx_len = 4u;
    w(CFG2, MASTER | COMM_TX);
    w(CFG1, RXDMAEN | TXDMAEN);
    w(CR2, 2u);
    w(CR1, SPE);
    CHECK(g_dma.calls == 0);
    w(CR1, SPE | CSTART);
    CHECK(strcmp(g_dma.log, "TT") == 0);
    w(CR1, 0u);
    w(CFG2, MASTER | COMM_RX);
    w(CR2, 2u);
    w(CR1, SPE | CSTART);
    CHECK(strcmp(g_dma.log, "TTRR") == 0);
    CHECK(g_dma.tx_pos == 2u);
    return 0;
}

static int test_dma_ready_during_pass_reruns(void)
{
    CHECK(setup(MM_TRUE) == 0);
    dma_tx_fill(3u);
    g_dma.rx_len = 3u;
    g_dma.rx_hold = MM_TRUE;
    w(CFG2, MASTER);
    w(CFG1, RXDMAEN | TXDMAEN);
    w(CR2, 3u);
    w(CR1, SPE);
    w(CR1, SPE | CSTART);
    CHECK(g_dma.rx_pos == 0u);
    CHECK(g_dma.tx_pos == 3u);
    w(CR1, 0u);
    memset(g_dma.log, 0, sizeof(g_dma.log));
    g_dma.log_len = 0u;
    g_dma.tx_pos = 0u;
    g_dma.rx_hold = MM_TRUE;
    /* RX gets NONE after beat 1 and is stopped; beat 2 releases it from inside the pass. */
    g_dma.wake_rx_at_tx = 2u;
    w(CR2, 3u);
    w(CR1, SPE | CSTART);
    CHECK(strcmp(g_dma.log, "TTTRRR") == 0);
    CHECK(g_dma.rx_pos == 3u);
    CHECK((r(SR) & RXP) == 0u);
    return 0;
}

static int test_dma_endless_paced_by_poll(void)
{
    CHECK(setup(MM_TRUE) == 0);
    g_dma.rx_endless = MM_TRUE;
    w(CFG2, MASTER | COMM_RX);
    w(CFG1, RXDMAEN);
    w(CR2, 0u);
    w(CR1, SPE | CSTART);
    CHECK(g_dev.xfers == 32);
    CHECK(g_dma.rx_pos == 32u);
    stm32_spi_poll(&g_st);
    CHECK(g_dev.xfers == 64);
    w(CR1, r(CR1) | CSUSP);
    stm32_spi_poll(&g_st);
    CHECK(g_dev.xfers == 64);
    CHECK(g_dma.rx_buf[63] == 63u);
    return 0;
}

static int test_snapshot_flags(void)
{
    struct stm32_spi_state dst;
    struct mmio_bus dst_bus;
    struct mmio_region dst_regs[4];
    struct mm_nvic dst_nvic;
    mm_u8 buf[512];
    struct mm_snapshot_writer sw;
    struct mm_snapshot_reader sr;
    mm_u32 v = 0;
    CHECK(setup(MM_FALSE) == 0);
    w(CFG2, MASTER);
    w(CR2, 0u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 1u);
    w(CR1, SPE | CSTART | CSUSP);
    w(CR2, 1u);
    w(CR1, SPE | CSTART);
    w8(TXDR, 2u);
    w(IFCR, 1u << 4);
    mm_snapshot_writer_init(&sw, buf, (mm_u32)sizeof(buf));
    CHECK(mmio_bus_save(&g_bus, &sw));
    memset(&dst, 0, sizeof(dst));
    mm_nvic_init(&dst_nvic);
    mmio_bus_init(&dst_bus, dst_regs, 4);
    stm32_spi_init(&dst, &g_cfg, &dst_bus, &dst_nvic);
    mm_snapshot_reader_init(&sr, buf, mm_snapshot_bytes_used(&sw));
    CHECK(mmio_bus_load(&dst_bus, &sr));
    CHECK(mmio_bus_read(&dst_bus, B0 + SR, 4, &v));
    CHECK((v & SUSPF) != 0u && (v & RXP) != 0u);
    CHECK((v & EOT) != 0u && (v & TXTF) == 0u);
    return 0;
}

int main(void)
{
    struct { const char *name; int (*fn)(void); } tests[] = {
        { "u585_cs_polling", test_u585_cs_polling },
        { "h5_snapshot_roundtrip", test_h5_snapshot_roundtrip },
        { "tsize_counts_frames", test_tsize_counts_frames },
        { "tx_only_keeps_rx_empty", test_tx_only_keeps_rx_empty },
        { "rx_only_master_clocks", test_rx_only_master_clocks },
        { "half_duplex_rx_clocks", test_half_duplex_rx_clocks },
        { "rx_only_slave_does_not_clock", test_rx_only_slave_does_not_clock },
        { "slave_fixture_pattern", test_slave_fixture_pattern },
        { "csusp_rmw_suspends", test_csusp_rmw_suspends },
        { "flag_clearing", test_flag_clearing },
        { "spe_off_mid_transfer", test_spe_off_mid_transfer },
        { "susp_survives_reenable", test_susp_survives_reenable },
        { "eot_latched_until_enabled", test_eot_latched_until_enabled },
        { "dma_full_duplex", test_dma_full_duplex },
        { "dma_none_then_ready", test_dma_none_then_ready },
        { "dma_no_progress_guard", test_dma_no_progress_guard },
        { "dma_rx_no_progress_guard", test_dma_rx_no_progress_guard },
        { "dma_tx_disabled_no_request", test_dma_tx_disabled_no_request },
        { "dma_gating", test_dma_gating },
        { "dma_ready_during_pass_reruns", test_dma_ready_during_pass_reruns },
        { "dma_endless_paced_by_poll", test_dma_endless_paced_by_poll },
        { "snapshot_flags", test_snapshot_flags },
    };
    int failures = 0;
    int i;
    const int count = (int)(sizeof(tests) / sizeof(tests[0]));
    for (i = 0; i < count; ++i) {
        if (tests[i].fn() != 0) {
            ++failures;
            printf("FAIL: %s\n", tests[i].name);
        } else {
            printf("PASS: %s\n", tests[i].name);
        }
    }
    if (failures != 0) {
        printf("stm32_spi_test: %d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
