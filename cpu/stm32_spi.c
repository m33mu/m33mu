/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "stm32_spi.h"
#include "m33mu/mmio.h"
#include "m33mu/spi_bus.h"
#include "m33mu/snapshot.h"

#define SPI_CR1   0x00u
#define SPI_CR2   0x04u
#define SPI_CFG1  0x08u
#define SPI_CFG2  0x0Cu
#define SPI_IER   0x10u
#define SPI_SR    0x14u
#define SPI_IFCR  0x18u
#define SPI_TXDR  0x20u
#define SPI_RXDR  0x30u

#define CR1_SPE    (1u << 0)
#define CR1_CSTART (1u << 9)
#define CR1_CSUSP  (1u << 10)
#define CR1_HDDIR  (1u << 11)

#define CFG1_RXDMAEN (1u << 14)
#define CFG1_TXDMAEN (1u << 15)

#define CFG2_COMM_SHIFT 17
#define CFG2_MASTER     (1u << 22)
#define CFG2_SSOE       (1u << 29)

#define COMM_FULL_DUPLEX 0u
#define COMM_TX_ONLY     1u
#define COMM_RX_ONLY     2u
#define COMM_HALF_DUPLEX 3u

#define IER_RXPIE  (1u << 0)
#define IER_TXPIE  (1u << 1)
#define IER_DXPIE  (1u << 2)
#define IER_EOTIE  (1u << 3)
#define IER_TXTFIE (1u << 4)

#define SR_RXP   (1u << 0)
#define SR_TXP   (1u << 1)
#define SR_DXP   (1u << 2)
#define SR_EOT   (1u << 3)
#define SR_TXTF  (1u << 4)
#define SR_SUSP  (1u << 11)
#define SR_TXC   (1u << 12)
#define SR_RXPLVL_SHIFT 13
#define SR_RXWNE (1u << 15)

#define IFCR_EOTC  (1u << 3)
#define IFCR_TXTFC (1u << 4)
#define IFCR_SUSPC (1u << 11)

#define SPI_FIFO_MASK  0x1Fu
#define SPI_FIFO_USABLE 31u

/* An endless (TSIZE = 0) transfer moves at most this many frames per service pass. */
#define SPI_ENDLESS_FRAMES_PER_PASS 32u

#define SPI_WARN_NO_DMA      (1u << 0)
#define SPI_WARN_TX_WIDTH    (1u << 1)
#define SPI_WARN_RX_WIDTH    (1u << 2)
#define SPI_WARN_RX_NO_POP   (1u << 3)
#define SPI_WARN_TX_NO_FRAME (1u << 4)

struct spi_snapshot {
    mm_u32 regs[0x50 / 4];
    mm_u8 rx_fifo[32];
    mm_u32 rx_head;
    mm_u32 rx_tail;
    mm_u32 enabled;
    mm_u32 transfer_active;
    mm_u32 endless;
    mm_u32 eot;
    mm_u32 txtf;
    mm_u32 suspended;
    mm_u32 tsize_rem;
    mm_u32 tx_frames;
    mm_u32 dma_warned;
};

static mm_bool spi_trace_enabled(void)
{
    static mm_bool init = MM_FALSE;
    static mm_bool enabled = MM_FALSE;
    if (!init) {
        const char *env = getenv("M33MU_SPI_TRACE");
        enabled = (env != 0 && env[0] != '\0') ? MM_TRUE : MM_FALSE;
        init = MM_TRUE;
    }
    return enabled;
}

static void spi_warn(struct stm32_spi_inst *s, mm_u32 bit, const char *msg)
{
    if ((s->dma_warned & bit) != 0u) {
        return;
    }
    s->dma_warned |= bit;
    fprintf(stderr, "[SPI] warning: %s: %s\n", s->name != 0 ? s->name : "SPI", msg);
}

static mm_u32 spi_frame_bytes(const struct stm32_spi_inst *s)
{
    mm_u32 cfg1 = s->regs[SPI_CFG1 / 4];
    mm_u32 dsize = (cfg1 & 0x1Fu) + 1u;
    if ((cfg1 & 0x1Fu) == 0u) {
        dsize = 8u;
    }
    if (dsize <= 8u) return 1u;
    if (dsize <= 16u) return 2u;
    return 4u;
}

static mm_u32 spi_comm(const struct stm32_spi_inst *s)
{
    return (s->regs[SPI_CFG2 / 4] >> CFG2_COMM_SHIFT) & 0x3u;
}

static mm_bool spi_rx_only(const struct stm32_spi_inst *s)
{
    mm_u32 comm = spi_comm(s);
    return (comm == COMM_RX_ONLY ||
            (comm == COMM_HALF_DUPLEX && (s->regs[SPI_CR1 / 4] & CR1_HDDIR) == 0u)) ? MM_TRUE : MM_FALSE;
}

static mm_bool spi_tx_only(const struct stm32_spi_inst *s)
{
    mm_u32 comm = spi_comm(s);
    return (comm == COMM_TX_ONLY ||
            (comm == COMM_HALF_DUPLEX && (s->regs[SPI_CR1 / 4] & CR1_HDDIR) != 0u)) ? MM_TRUE : MM_FALSE;
}

static mm_u8 fifo_count(const struct stm32_spi_inst *s)
{
    return (mm_u8)((s->rx_tail - s->rx_head) & SPI_FIFO_MASK);
}

static mm_u32 fifo_free(const struct stm32_spi_inst *s)
{
    return SPI_FIFO_USABLE - (mm_u32)fifo_count(s);
}

static void fifo_push(struct stm32_spi_inst *s, mm_u8 v)
{
    s->rx_fifo[s->rx_tail] = v;
    s->rx_tail = (mm_u8)((s->rx_tail + 1u) & SPI_FIFO_MASK);
}

static mm_bool fifo_pop(struct stm32_spi_inst *s, mm_u8 *out)
{
    if (s->rx_head == s->rx_tail) {
        return MM_FALSE;
    }
    if (out != 0) {
        *out = s->rx_fifo[s->rx_head];
    }
    s->rx_head = (mm_u8)((s->rx_head + 1u) & SPI_FIFO_MASK);
    return MM_TRUE;
}

static mm_u32 compute_sr(const struct stm32_spi_inst *s)
{
    mm_u32 sr = SR_TXP;
    mm_u32 count = fifo_count(s);
    mm_u32 fb = spi_frame_bytes(s);
    if (count >= fb) sr |= SR_RXP | SR_DXP;
    if (s->eot) sr |= SR_EOT;
    if (s->txtf) sr |= SR_TXTF;
    if (s->suspended) sr |= SR_SUSP;
    if (!s->transfer_active || s->endless) sr |= SR_TXC;
    if (count >= 4u) sr |= SR_RXWNE;
    if (fb < 4u) {
        mm_u32 rest = (count >= 4u) ? (count & 3u) : count;
        sr |= ((rest / fb) & 0x3u) << SR_RXPLVL_SHIFT;
    }
    if (s->transfer_active && !s->endless) {
        sr |= (s->tsize_rem & 0xFFFFu) << 16;
    }
    return sr;
}

static void update_sr(struct stm32_spi_inst *s)
{
    s->regs[SPI_SR / 4] = compute_sr(s);
}

static mm_bool spi_poll_cs(const struct stm32_spi_inst *s)
{
    return (s->owner != 0 && s->owner->cfg != 0 && s->owner->cfg->poll_cs) ? MM_TRUE : MM_FALSE;
}

static void spi_bus_poll_if_needed(struct stm32_spi_inst *s)
{
    if (spi_poll_cs(s)) {
        mm_spi_bus_poll_cs(s->bus_index);
    }
}

static void spi_disable(struct stm32_spi_inst *s)
{
    s->enabled = MM_FALSE;
    s->transfer_active = MM_FALSE;
    s->endless = MM_FALSE;
    s->tsize_rem = 0u;
    s->rx_head = 0u;
    s->rx_tail = 0u;
    s->regs[SPI_CR1 / 4] &= ~CR1_CSTART;
    /* With a polled GPIO CS, transaction boundaries follow CS, unless the SPI drives NSS. */
    if (!spi_poll_cs(s) || (s->regs[SPI_CFG2 / 4] & CFG2_SSOE) != 0u) {
        mm_spi_bus_end(s->bus_index);
    }
}

static void spi_start_transfer(struct stm32_spi_inst *s)
{
    mm_u32 tsize = s->regs[SPI_CR2 / 4] & 0xFFFFu;
    s->transfer_active = MM_TRUE;
    s->endless = (tsize == 0u) ? MM_TRUE : MM_FALSE;
    s->tsize_rem = tsize;
    spi_bus_poll_if_needed(s);
}

static void spi_end_transfer(struct stm32_spi_inst *s)
{
    s->transfer_active = MM_FALSE;
    s->eot = MM_TRUE;
    s->txtf = MM_TRUE;
    s->regs[SPI_CR1 / 4] &= ~CR1_CSTART;
    spi_bus_poll_if_needed(s);
}

static mm_u8 spi_xfer_byte(struct stm32_spi_inst *s, mm_u8 out)
{
    spi_bus_poll_if_needed(s);
    return mm_spi_bus_xfer(s->bus_index, out);
}

/* Shift one frame of nbytes out and in; a frame that does not fit in the RX FIFO is dropped. */
static void spi_shift_frame(struct stm32_spi_inst *s, mm_u32 out, mm_u32 nbytes)
{
    mm_u32 i;
    mm_bool keep = (!spi_tx_only(s) && fifo_free(s) >= nbytes) ? MM_TRUE : MM_FALSE;
    for (i = 0; i < nbytes; ++i) {
        mm_u8 b = (mm_u8)((out >> (i * 8u)) & 0xFFu);
        mm_u8 in = spi_xfer_byte(s, b);
        if (keep) {
            fifo_push(s, in);
        }
        if (spi_trace_enabled()) {
            printf("[SPI] SPI%d TX=0x%02x RX=0x%02x\n", s->bus_index, b, in);
        }
    }
    s->tx_frames++;
    if (s->transfer_active && !s->endless) {
        if (s->tsize_rem > 0u) {
            s->tsize_rem--;
        }
        if (s->tsize_rem == 0u) {
            spi_end_transfer(s);
        }
    }
}

static mm_bool spi_dma_line_ok(const struct stm32_spi_inst *s, int line)
{
    return (line >= 0 && s->owner != 0 && s->owner->cfg != 0 &&
            s->owner->cfg->dma_request != 0) ? MM_TRUE : MM_FALSE;
}

static mm_bool spi_rx_request(const struct stm32_spi_inst *s)
{
    return (s->enabled && (s->regs[SPI_CFG1 / 4] & CFG1_RXDMAEN) != 0u && !spi_tx_only(s) &&
            fifo_count(s) >= spi_frame_bytes(s) && spi_dma_line_ok(s, s->dma_rx_line)) ? MM_TRUE : MM_FALSE;
}

static mm_bool spi_tx_request(const struct stm32_spi_inst *s)
{
    return (s->enabled && (s->regs[SPI_CFG1 / 4] & CFG1_TXDMAEN) != 0u && !spi_rx_only(s) &&
            s->transfer_active && spi_dma_line_ok(s, s->dma_tx_line)) ? MM_TRUE : MM_FALSE;
}

static mm_bool spi_can_clock(const struct stm32_spi_inst *s)
{
    return (s->enabled && s->transfer_active && spi_rx_only(s) &&
            (s->regs[SPI_CFG2 / 4] & CFG2_MASTER) != 0u &&
            fifo_free(s) >= spi_frame_bytes(s)) ? MM_TRUE : MM_FALSE;
}

/* Serve DMA requests and clock receive-only frames until nothing moves. */
static void spi_service(struct stm32_spi_inst *s)
{
    mm_bool rx_stop = MM_FALSE;
    mm_bool tx_stop = MM_FALSE;
    mm_u32 frames = 0u;
    if (s->owner == 0 || s->dma_busy) {
        return;
    }
    s->dma_busy = MM_TRUE;
    s->dma_rerun = MM_FALSE;
    for (;;) {
        mm_bool limited = (s->endless && frames >= SPI_ENDLESS_FRAMES_PER_PASS) ? MM_TRUE : MM_FALSE;
        if (!rx_stop && spi_rx_request(s)) {
            mm_u8 before = fifo_count(s);
            if (s->owner->cfg->dma_request((mm_u32)s->dma_rx_line) == STM32_DMA_REQ_NONE) {
                rx_stop = MM_TRUE;
            } else if (fifo_count(s) >= before) {
                spi_warn(s, SPI_WARN_RX_NO_POP, "RX DMA beat did not read RXDR");
                rx_stop = MM_TRUE;
            }
            continue;
        }
        if (!limited && spi_can_clock(s)) {
            spi_shift_frame(s, 0xFFFFFFFFu, spi_frame_bytes(s));
            frames++;
            continue;
        }
        if (!tx_stop && !limited && spi_tx_request(s)) {
            mm_u32 before = s->tx_frames;
            if (s->owner->cfg->dma_request((mm_u32)s->dma_tx_line) == STM32_DMA_REQ_NONE) {
                tx_stop = MM_TRUE;
            } else if (s->tx_frames == before) {
                spi_warn(s, SPI_WARN_TX_NO_FRAME, "TX DMA beat did not write TXDR");
                tx_stop = MM_TRUE;
            } else {
                frames += s->tx_frames - before;
            }
            continue;
        }
        if (s->dma_rerun) {
            s->dma_rerun = MM_FALSE;
            rx_stop = MM_FALSE;
            tx_stop = MM_FALSE;
            continue;
        }
        break;
    }
    s->dma_busy = MM_FALSE;
    update_sr(s);
}

void stm32_spi_dma_ready(void *inst)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)inst;
    if (s == 0 || s->owner == 0) {
        return;
    }
    if (s->dma_busy) {
        s->dma_rerun = MM_TRUE;
        return;
    }
    spi_service(s);
}

static void spi_handle_tx(struct stm32_spi_inst *s, mm_u32 value, mm_u32 size_bytes)
{
    mm_u32 fb = spi_frame_bytes(s);
    if (!s->enabled || spi_rx_only(s)) return;
    if (size_bytes > fb && (s->regs[SPI_CFG1 / 4] & CFG1_TXDMAEN) != 0u) {
        spi_warn(s, SPI_WARN_TX_WIDTH, "TXDR access wider than a frame moves one frame (no packing)");
    }
    spi_shift_frame(s, value, (size_bytes < fb) ? size_bytes : fb);
    update_sr(s);
    spi_service(s);
}

static mm_u32 spi_rx_peek_value(const struct stm32_spi_inst *s, mm_u32 frame_bytes)
{
    mm_u32 val = 0;
    mm_u8 count = fifo_count(s);
    mm_u32 i;
    for (i = 0; i < frame_bytes; ++i) {
        mm_u8 b = 0;
        if (count > i) {
            b = s->rx_fifo[(mm_u8)((s->rx_head + i) & SPI_FIFO_MASK)];
        }
        val |= ((mm_u32)b << (i * 8u));
    }
    return val;
}

static mmio_peek_result_t spi_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)opaque;
    mm_u32 val = 0;
    mm_u8 *out = (mm_u8 *)dst;
    mm_u32 i;
    if (s == 0 || dst == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    if (offset >= sizeof(s->regs)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    if (offset == SPI_RXDR) {
        mm_u32 frame_bytes = spi_frame_bytes(s);
        val = spi_rx_peek_value(s, (frame_bytes > size_bytes) ? size_bytes : frame_bytes);
    } else if (offset == SPI_SR) {
        val = compute_sr(s);
    } else {
        memcpy(&val, (mm_u8 *)s->regs + offset, size_bytes);
    }
    for (i = 0; i < size_bytes; ++i) {
        out[i] = (mm_u8)((val >> (8u * i)) & 0xffu);
    }
    return MMIO_PEEK_OK;
}

static mm_bool spi_save(void *opaque, struct mm_snapshot_writer *w)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)opaque;
    struct spi_snapshot snap;
    if (s == 0 || w == 0) {
        return MM_FALSE;
    }
    memset(&snap, 0, sizeof(snap));
    memcpy(snap.regs, s->regs, sizeof(snap.regs));
    memcpy(snap.rx_fifo, s->rx_fifo, sizeof(snap.rx_fifo));
    snap.rx_head = s->rx_head;
    snap.rx_tail = s->rx_tail;
    snap.enabled = s->enabled ? 1u : 0u;
    snap.transfer_active = s->transfer_active ? 1u : 0u;
    snap.endless = s->endless ? 1u : 0u;
    snap.eot = s->eot ? 1u : 0u;
    snap.txtf = s->txtf ? 1u : 0u;
    snap.suspended = s->suspended ? 1u : 0u;
    snap.tsize_rem = s->tsize_rem;
    snap.tx_frames = s->tx_frames;
    snap.dma_warned = s->dma_warned;
    return mm_snapshot_write(w, &snap, (mm_u32)sizeof(snap));
}

static mm_bool spi_load(void *opaque, struct mm_snapshot_reader *r)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)opaque;
    struct spi_snapshot snap;
    if (s == 0 || r == 0) {
        return MM_FALSE;
    }
    if ((r->size - r->offset) < (mm_u32)sizeof(snap)) {
        return MM_FALSE;
    }
    if (!mm_snapshot_read(r, &snap, (mm_u32)sizeof(snap))) {
        return MM_FALSE;
    }
    memcpy(s->regs, snap.regs, sizeof(s->regs));
    memcpy(s->rx_fifo, snap.rx_fifo, sizeof(s->rx_fifo));
    s->rx_head = (mm_u8)(snap.rx_head & SPI_FIFO_MASK);
    s->rx_tail = (mm_u8)(snap.rx_tail & SPI_FIFO_MASK);
    s->enabled = snap.enabled ? MM_TRUE : MM_FALSE;
    s->transfer_active = snap.transfer_active ? MM_TRUE : MM_FALSE;
    s->endless = snap.endless ? MM_TRUE : MM_FALSE;
    s->eot = snap.eot ? MM_TRUE : MM_FALSE;
    s->txtf = snap.txtf ? MM_TRUE : MM_FALSE;
    s->suspended = snap.suspended ? MM_TRUE : MM_FALSE;
    s->tsize_rem = snap.tsize_rem;
    s->tx_frames = snap.tx_frames;
    s->dma_warned = snap.dma_warned;
    s->dma_busy = MM_FALSE;
    s->dma_rerun = MM_FALSE;
    return MM_TRUE;
}

static mm_bool spi_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)opaque;
    if (value_out == 0 || size_bytes == 0 || size_bytes > 4u) return MM_FALSE;
    if (offset >= sizeof(s->regs)) return MM_FALSE;
    if (offset == SPI_RXDR) {
        mm_u32 v = 0;
        mm_u8 b;
        mm_u32 i;
        mm_u32 frame_bytes = spi_frame_bytes(s);
        if (frame_bytes > size_bytes) {
            frame_bytes = size_bytes;
        }
        if (mmio_peek_mode()) {
            *value_out = spi_rx_peek_value(s, frame_bytes);
            return MM_TRUE;
        }
        if (size_bytes > spi_frame_bytes(s) && (s->regs[SPI_CFG1 / 4] & CFG1_RXDMAEN) != 0u) {
            spi_warn(s, SPI_WARN_RX_WIDTH, "RXDR access wider than a frame moves one frame (no packing)");
        }
        for (i = 0; i < frame_bytes; ++i) {
            if (!fifo_pop(s, &b)) {
                b = 0u;
            }
            v |= ((mm_u32)b << (i * 8u));
            if (spi_trace_enabled()) {
                printf("[SPI] SPI%d RXDR=0x%02x\n", s->bus_index, b);
            }
        }
        *value_out = v;
        update_sr(s);
        spi_service(s);
        return MM_TRUE;
    }
    if (!mmio_peek_mode()) {
        update_sr(s);
    }
    memcpy(value_out, (mm_u8 *)s->regs + offset, size_bytes);
    return MM_TRUE;
}

static void spi_cr1_write(struct stm32_spi_inst *s, mm_u32 value)
{
    mm_u32 prev = s->regs[SPI_CR1 / 4];
    mm_u32 stored = (value & ~(CR1_CSUSP | CR1_CSTART)) | (prev & CR1_CSTART);
    mm_bool cstart_edge = ((value & CR1_CSTART) != 0u && (prev & CR1_CSTART) == 0u) ? MM_TRUE : MM_FALSE;
    if ((value & CR1_SPE) == 0u) {
        s->regs[SPI_CR1 / 4] = stored;
        if (s->enabled) {
            spi_disable(s);
        }
        return;
    }
    s->regs[SPI_CR1 / 4] = stored;
    if (!s->enabled) {
        s->enabled = MM_TRUE;
        s->eot = MM_FALSE;
    }
    if ((value & CR1_CSUSP) != 0u) {
        if (s->transfer_active) {
            s->transfer_active = MM_FALSE;
            s->suspended = MM_TRUE;
            spi_bus_poll_if_needed(s);
        }
        s->regs[SPI_CR1 / 4] &= ~CR1_CSTART;
    } else if (cstart_edge) {
        s->regs[SPI_CR1 / 4] |= CR1_CSTART;
        spi_start_transfer(s);
    }
    update_sr(s);
    spi_service(s);
}

static mm_bool spi_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    struct stm32_spi_inst *s = (struct stm32_spi_inst *)opaque;
    if (size_bytes == 0 || size_bytes > 4u) return MM_FALSE;
    if (offset >= sizeof(s->regs)) return MM_FALSE;
    if (offset == SPI_CR1) {
        spi_cr1_write(s, value);
        return MM_TRUE;
    }
    if (offset == SPI_TXDR) {
        spi_handle_tx(s, value, size_bytes);
        return MM_TRUE;
    }
    if (offset == SPI_IFCR) {
        if ((value & IFCR_EOTC) != 0u) s->eot = MM_FALSE;
        if ((value & IFCR_TXTFC) != 0u) s->txtf = MM_FALSE;
        if ((value & IFCR_SUSPC) != 0u) s->suspended = MM_FALSE;
        update_sr(s);
        return MM_TRUE;
    }
    if (offset == SPI_SR) {
        return MM_TRUE;
    }
    memcpy((mm_u8 *)s->regs + offset, &value, size_bytes);
    if (offset == SPI_CFG1 &&
        (s->regs[SPI_CFG1 / 4] & (CFG1_TXDMAEN | CFG1_RXDMAEN)) != 0u &&
        !spi_dma_line_ok(s, s->dma_rx_line) && !spi_dma_line_ok(s, s->dma_tx_line)) {
        spi_warn(s, SPI_WARN_NO_DMA, "TXDMAEN/RXDMAEN set but this part has no SPI DMA requests");
    }
    if (offset == SPI_CFG1 || offset == SPI_CFG2) {
        spi_service(s);
    }
    return MM_TRUE;
}

static void poll_instance(struct stm32_spi_state *state, struct stm32_spi_inst *s)
{
    mm_u32 ier;
    mm_u32 sr;
    if (!s->enabled) return;
    spi_service(s);
    update_sr(s);
    ier = s->regs[SPI_IER / 4];
    sr = s->regs[SPI_SR / 4];
    if (state->nvic == 0 || s->irq < 0) return;
    if ((ier & IER_RXPIE) && (sr & SR_RXP)) {
        mm_nvic_set_pending(state->nvic, (mm_u32)s->irq, MM_TRUE);
    }
    if ((ier & IER_TXPIE) && (sr & SR_TXP)) {
        mm_nvic_set_pending(state->nvic, (mm_u32)s->irq, MM_TRUE);
    }
    if ((ier & IER_DXPIE) && (sr & SR_DXP)) {
        mm_nvic_set_pending(state->nvic, (mm_u32)s->irq, MM_TRUE);
    }
    if ((ier & IER_EOTIE) && ((sr & (SR_EOT | SR_SUSP)) != 0u)) {
        mm_nvic_set_pending(state->nvic, (mm_u32)s->irq, MM_TRUE);
    }
    if ((ier & IER_TXTFIE) && (sr & SR_TXTF)) {
        mm_nvic_set_pending(state->nvic, (mm_u32)s->irq, MM_TRUE);
    }
}

void stm32_spi_poll(struct stm32_spi_state *state)
{
    size_t i;
    if (state == 0) {
        return;
    }
    for (i = 0; i < state->spi_count; ++i) {
        poll_instance(state, &state->spis[i]);
    }
}

void stm32_spi_init(struct stm32_spi_state *state,
                    const struct stm32_spi_config *cfg,
                    struct mmio_bus *bus,
                    struct mm_nvic *nvic)
{
    size_t i;
    if (state == 0 || cfg == 0) {
        return;
    }
    state->cfg = cfg;
    state->nvic = nvic;
    state->spi_count = cfg->count;
    if (state->spi_count > STM32_SPI_MAX_INSTANCES) {
        state->spi_count = STM32_SPI_MAX_INSTANCES;
    }
    for (i = 0; i < state->spi_count; ++i) {
        struct stm32_spi_inst *s = &state->spis[i];
        struct mmio_region reg;
        memset(s, 0, sizeof(*s));
        memset(&reg, 0, sizeof(reg));
        s->owner = state;
        s->base = cfg->bases[i];
        s->bus_index = (int)(i + 1u);
        s->irq = cfg->irq_map != 0 ? cfg->irq_map[i] : -1;
        s->name = cfg->names != 0 ? cfg->names[i] : 0;
        s->dma_rx_line = cfg->dma_rx_line != 0 ? cfg->dma_rx_line[i] : -1;
        s->dma_tx_line = cfg->dma_tx_line != 0 ? cfg->dma_tx_line[i] : -1;
        update_sr(s);
        reg.base = cfg->bases[i];
        reg.size = 0x400u;
        reg.opaque = s;
        reg.read = spi_read;
        reg.write = spi_write;
        if (cfg->enable_snapshot) {
            reg.magic = MMIO_REGION_MAGIC;
            reg.flags = MMIO_REGION_F_EXT;
            reg.peek = spi_peek;
            reg.name = s->name;
            reg.version = 2u;
            reg.save = spi_save;
            reg.load = spi_load;
        }
        if (bus != 0) {
            (void)mmio_bus_register_region(bus, &reg);
            reg.base = cfg->bases_sec[i];
            reg.name = 0;
            reg.save = 0;
            reg.load = 0;
            (void)mmio_bus_register_region(bus, &reg);
        }
        if (cfg->dma_bind != 0) {
            if (s->dma_rx_line >= 0) {
                cfg->dma_bind((mm_u32)s->dma_rx_line, stm32_spi_dma_ready, s);
            }
            if (s->dma_tx_line >= 0) {
                cfg->dma_bind((mm_u32)s->dma_tx_line, stm32_spi_dma_ready, s);
            }
        }
    }
}

void stm32_spi_reset(struct stm32_spi_state *state)
{
    size_t i;
    if (state == 0) {
        return;
    }
    for (i = 0; i < STM32_SPI_MAX_INSTANCES; ++i) {
        memset(&state->spis[i], 0, sizeof(state->spis[i]));
    }
    state->spi_count = 0u;
    state->nvic = 0;
    state->cfg = 0;
}
