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


/* OCTOSPI controller with a fake device behind it. */

#include <stdio.h>
#include <string.h>
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/snapshot.h"
#include "stm32_octospi.h"

#define BASE   0x47001400u
#define WINDOW 0x90000000u
#define IRQ    78u
#define LINE   57u

#define CR     0x000u
#define DCR1   0x008u
#define DCR2   0x00Cu
#define DCR3   0x010u
#define SR     0x020u
#define FCR    0x024u
#define DLR    0x040u
#define AR     0x048u
#define DR     0x050u
#define PSMKR  0x080u
#define PSMAR  0x088u
#define PIR    0x090u
#define CCR    0x100u
#define TCR    0x108u
#define IR     0x110u
#define ABR    0x120u
#define LPTR   0x130u
#define WCCR   0x180u
#define WTCR   0x188u
#define WIR    0x190u
#define WABR   0x1A0u

#define EN     (1u << 0)
#define ABORT  (1u << 1)
#define DMAEN  (1u << 2)
#define TCEN   (1u << 3)
#define DMM    (1u << 6)
#define FTH(n) ((n) << 8)
#define TEIE   (1u << 16)
#define TCIE   (1u << 17)
#define FTIE   (1u << 18)
#define SMIE   (1u << 19)
#define TOIE   (1u << 20)
#define APMS   (1u << 22)
#define PMM    (1u << 23)
#define CSSEL  (1u << 24)
#define M_WR   0u
#define M_RD   (1u << 28)
#define M_POLL (2u << 28)
#define M_MM   (3u << 28)

#define TEF    (1u << 0)
#define TCF    (1u << 1)
#define FTF    (1u << 2)
#define SMF    (1u << 3)
#define TOF    (1u << 4)
#define BUSY   (1u << 5)
#define FLEVEL(v) (((v) >> 8) & 0x3Fu)

#define FRCK      (1u << 1)
#define DEVSIZE(n) ((n) << 16)
#define EXTENDMEM (1u << 21)
#define MTYP(n)   ((n) << 24)
#define SIZE_64K  DEVSIZE(15u)

/* CCR values: I = instruction, A = 24-bit address, D = data, one line each. */
#define C_I    0x00000001u
#define C_IA   0x00002101u
#define C_IAD  0x01002101u
#define C_ID   0x01000001u
#define C_OCT  0x0C003404u /* 8 lines, 32-bit address, DDTR */
#define DQSE   (1u << 29)
#define D8     (4u << 24)
#define D4     (3u << 24)

#define LOG_MAX  128u
#define MEM_SIZE 0x10000u
#define ANY_CS   2u

#define CHECK(c) do { if (!(c)) { printf("  line %d: %s\n", __LINE__, #c); return MM_FALSE; } } while (0)

struct tx {
    struct mm_octospi_cmd cmd;
    mm_u32 ncs;
    mm_u32 reads;
    mm_u32 writes;
    mm_bool ended;
};

struct fake {
    mm_u32 ncs;
    mm_bool active;
    mm_bool use_status;
    mm_u8 status[4];
    mm_u32 cur;
    mm_u64 busy;
    mm_u8 mem[MEM_SIZE];
};

struct fake_dma {
    mm_u32 beats;
    mm_u32 width;
    mm_bool to_device;
    mm_bool no_access;
    mm_u32 rerun_beats;     /* beats added by a ready callback inside a NONE request */
    mm_u32 calls;
    mm_u32 pos;
    mm_u8 buf[4096];
};

static struct fake g_fake[2];
static struct tx g_log[LOG_MAX];
static mm_u32 g_ntx;
static mm_u32 g_errors;
static struct fake_dma g_dma;
static struct stm32_octospi_state g_s;
static struct mm_nvic g_nvic;
static struct mmio_bus g_bus;
static struct mmio_region g_regions[8];
static mm_bool g_clock;
static mm_bool g_allowed;
static mm_bool g_no_device;
static mm_u32 g_window_calls;
static mm_bool g_window_blocked;
static mm_u32 g_acquires;
static mm_u32 g_acquire_ncs;

static void fake_begin(void *ctx, const struct mm_octospi_cmd *cmd)
{
    struct fake *f = (struct fake *)ctx;
    if (f->active || g_acquire_ncs != f->ncs) {
        g_errors++;
    }
    f->active = MM_TRUE;
    f->cur = cmd->addr;
    if (g_ntx < LOG_MAX) {
        memset(&g_log[g_ntx], 0, sizeof(g_log[g_ntx]));
        g_log[g_ntx].cmd = *cmd;
        g_log[g_ntx].ncs = f->ncs;
    } else {
        g_errors++;
    }
    g_ntx++;
}

static struct tx *fake_tx(struct fake *f)
{
    static struct tx dummy;
    if (!f->active || g_ntx == 0u || g_ntx > LOG_MAX) {
        g_errors++;
        return &dummy;
    }
    return &g_log[g_ntx - 1u];
}

static mm_u8 fake_read(void *ctx)
{
    struct fake *f = (struct fake *)ctx;
    struct tx *t = fake_tx(f);
    mm_u32 n = t->reads++;
    if (f->use_status) {
        return f->status[n & 3u];
    }
    return f->mem[f->cur++ % MEM_SIZE];
}

static void fake_write(void *ctx, mm_u8 value)
{
    struct fake *f = (struct fake *)ctx;
    fake_tx(f)->writes++;
    f->mem[f->cur++ % MEM_SIZE] = value;
}

static void fake_end(void *ctx)
{
    struct fake *f = (struct fake *)ctx;
    fake_tx(f)->ended = MM_TRUE;
    f->active = MM_FALSE;
}

static mm_u8 fake_peek(void *ctx, mm_u32 addr)
{
    return ((struct fake *)ctx)->mem[addr % MEM_SIZE];
}

static void fake_tick(void *ctx, mm_u64 cycles)
{
    struct fake *f = (struct fake *)ctx;
    f->busy = f->busy > cycles ? f->busy - cycles : 0u;
}

static mm_u64 fake_busy(void *ctx)
{
    return ((struct fake *)ctx)->busy;
}

static void fake_shutdown(void *ctx)
{
    (void)ctx;
}

static const struct mm_octospi_dev_ops g_ops = {
    fake_begin, fake_read, fake_write, fake_end, fake_peek, fake_tick, fake_busy, fake_shutdown
};

static const struct mm_octospi_dev g_dev[2] = {
    { &g_ops, &g_fake[0] },
    { &g_ops, &g_fake[1] }
};

static mm_bool cb_clock(mm_u32 index)
{
    return index == 0u && g_clock;
}

static mm_bool cb_allowed(mm_u32 index)
{
    return index == 0u && g_allowed;
}

static const struct mm_octospi_dev *cb_device(mm_u32 index, mm_u32 ncs)
{
    return (index != 0u || ncs > 1u || g_no_device) ? 0 : &g_dev[ncs];
}

static void cb_acquire(mm_u32 index, mm_u32 ncs)
{
    if (index != 0u) {
        g_errors++;
    }
    g_acquires++;
    g_acquire_ncs = ncs;
}

static mm_bool cb_window(mm_u32 index, mm_u32 offset, mm_u32 size_bytes)
{
    if (index != 0u || size_bytes == 0u || offset >= STM32_OCTOSPI_WINDOW) {
        g_errors++;
    }
    g_window_calls++;
    return !g_window_blocked;
}

static enum stm32_dma_req_result cb_dma(mm_u32 line)
{
    mm_u32 v = 0u;
    mm_u32 i;

    g_dma.calls++;
    if (line != LINE) {
        g_errors++;
    }
    if (g_dma.no_access) {
        return STM32_DMA_REQ_SERVED;
    }
    if (g_dma.beats == 0u) {
        if (g_dma.rerun_beats != 0u) {
            g_dma.beats = g_dma.rerun_beats;
            g_dma.rerun_beats = 0u;
            stm32_octospi_dma_ready(&g_s);
        }
        return STM32_DMA_REQ_NONE;
    }
    if (g_dma.pos + g_dma.width > sizeof(g_dma.buf)) {
        g_errors++;
        return STM32_DMA_REQ_NONE;
    }
    if (g_dma.to_device) {
        for (i = 0; i < g_dma.width; ++i) {
            v |= (mm_u32)g_dma.buf[g_dma.pos + i] << (8u * i);
        }
        if (!mmio_bus_write(&g_bus, BASE + DR, g_dma.width, v)) {
            g_errors++;
        }
    } else {
        if (!mmio_bus_read(&g_bus, BASE + DR, g_dma.width, &v)) {
            g_errors++;
        }
        for (i = 0; i < g_dma.width; ++i) {
            g_dma.buf[g_dma.pos + i] = (mm_u8)(v >> (8u * i));
        }
    }
    g_dma.pos += g_dma.width;
    g_dma.beats--;
    return g_dma.beats == 0u ? STM32_DMA_REQ_LAST : STM32_DMA_REQ_SERVED;
}

static const struct stm32_octospi_soc g_h563 = {
    0u, "OCTOSPI1", BASE, WINDOW, (int)IRQ, LINE,
    0x30DF1FCFu, 0x30C000C8u, 0x071F3F0Bu, 0x001F0000u,
    cb_clock, cb_allowed, cb_device, cb_acquire, cb_window, cb_dma
};

static const struct stm32_octospi_soc g_h5f4 = {
    0u, "OCTOSPI1", BASE, WINDOW, (int)IRQ, LINE,
    0x73DF1F4Fu, 0x71C00048u, 0x073F3F0Bu, 0x001F00FFu,
    cb_clock, cb_allowed, cb_device, cb_acquire, cb_window, cb_dma
};

static mm_u8 pattern(mm_u32 i)
{
    return (mm_u8)(i * 7u + (i >> 8) + 3u);
}

static void setup_window(const struct stm32_octospi_soc *soc, mm_bool map_window)
{
    mm_u32 i;

    memset(g_fake, 0, sizeof(g_fake));
    memset(&g_dma, 0, sizeof(g_dma));
    memset(&g_s, 0, sizeof(g_s));
    g_fake[1].ncs = 1u;
    for (i = 0; i < MEM_SIZE; ++i) {
        g_fake[0].mem[i] = pattern(i);
        g_fake[1].mem[i] = (mm_u8)~pattern(i);
    }
    g_ntx = 0u;
    g_clock = MM_TRUE;
    g_allowed = MM_TRUE;
    g_no_device = MM_FALSE;
    g_window_calls = 0u;
    g_window_blocked = MM_FALSE;
    g_acquires = 0u;
    g_acquire_ncs = ANY_CS;
    mm_nvic_init(&g_nvic);
    mmio_bus_init(&g_bus, g_regions, sizeof(g_regions) / sizeof(g_regions[0]));
    stm32_octospi_init(&g_s, soc, &g_bus, &g_nvic, map_window);
}

static void setup(const struct stm32_octospi_soc *soc)
{
    setup_window(soc, MM_TRUE);
}

static mm_u32 rdn(mm_u32 off, mm_u32 size)
{
    mm_u32 v = 0xDEADBEEFu;
    if (!mmio_bus_read(&g_bus, BASE + off, size, &v)) {
        g_errors++;
    }
    return v;
}

static mm_u32 rd(mm_u32 off)
{
    return rdn(off, 4u);
}

static void wrn(mm_u32 off, mm_u32 size, mm_u32 value)
{
    if (!mmio_bus_write(&g_bus, BASE + off, size, value)) {
        g_errors++;
    }
}

static void wr(mm_u32 off, mm_u32 value)
{
    wrn(off, 4u, value);
}

static mm_bool win_rd(mm_u32 off, mm_u32 size, mm_u32 *value)
{
    return mmio_bus_read(&g_bus, WINDOW + off, size, value);
}

static mm_bool win_wr(mm_u32 off, mm_u32 size, mm_u32 value)
{
    return mmio_bus_write(&g_bus, WINDOW + off, size, value);
}

static void advance(mm_u64 cycles)
{
    fake_tick(&g_fake[0], cycles);
    stm32_octospi_tick(&g_s, cycles);
}

static mm_bool pending(void)
{
    return mm_nvic_is_pending(&g_nvic, IRQ);
}

static mm_u32 expect_bytes(mm_u32 addr, mm_u32 count)
{
    mm_u32 v = 0u;
    mm_u32 i;
    for (i = 0; i < count; ++i) {
        v |= (mm_u32)pattern(addr + i) << (8u * i);
    }
    return v;
}

struct reg_check {
    mm_u32 off;
    mm_u32 mask;
};

static mm_bool check_masks(const struct stm32_octospi_soc *soc, mm_u32 cr, mm_u32 dcr1,
                           mm_u32 dcr3)
{
    static const struct reg_check plain[] = {
        { 0x00Cu, 0x000700FFu }, { 0x014u, 0xFFFFFFFFu }, { 0x080u, 0xFFFFFFFFu },
        { 0x088u, 0xFFFFFFFFu }, { 0x090u, 0x0000FFFFu }, { 0x100u, 0x2F3F3F3Fu },
        { 0x140u, 0x2F3F3F3Fu }, { 0x180u, 0x2F3F3F3Fu }, { 0x108u, 0x5000001Fu },
        { 0x148u, 0x5000001Fu }, { 0x110u, 0xFFFFFFFFu }, { 0x150u, 0xFFFFFFFFu },
        { 0x190u, 0xFFFFFFFFu }, { 0x120u, 0xFFFFFFFFu }, { 0x160u, 0xFFFFFFFFu },
        { 0x1A0u, 0xFFFFFFFFu }, { 0x130u, 0x0000FFFFu }, { 0x188u, 0x0000001Fu },
        { 0x200u, 0x00FFFF03u }, { 0x004u, 0u }, { 0x01Cu, 0u }, { 0x024u, 0u },
        { 0x204u, 0u }, { 0x3FCu, 0u }
    };
    const mm_u32 count = (mm_u32)(sizeof(plain) / sizeof(plain[0]));
    mm_u32 v = 0u;
    mm_u32 i;

    setup(soc);
    for (i = 0; i < 0x400u; i += 4u) {
        CHECK(rd(i) == 0u);
    }
    for (i = 0; i < count; ++i) {
        wr(plain[i].off, 0xFFFFFFFFu);
        CHECK(rd(plain[i].off) == plain[i].mask);
    }
    wr(DCR1, 0xFFFFFFFFu);
    CHECK(rd(DCR1) == dcr1);
    wr(DCR3, 0xFFFFFFFFu);
    CHECK(rd(DCR3) == dcr3);
    wr(AR, 0xFFFFFFFFu);
    CHECK(rd(AR) == 0xFFFFFFFFu);
    wr(DLR, 0xFFFFFFFEu);
    CHECK(rd(DLR) == 0xFFFFFFFEu);
    CHECK(mmio_bus_read(&g_bus, BASE + 0x10000000u + CCR, 4u, &v) && v == 0x2F3F3F3Fu);
    CHECK(rd(SR) == 0u && g_ntx == 0u);

    /* EN rises with FRCK = 1: BUSY. */
    wr(CR, 0xFFFFFFFFu);
    CHECK(rd(CR) == (cr & ~ABORT));
    CHECK((rd(SR) & BUSY) != 0u);
    CHECK(rd(AR) == 0xFFFFFFFEu);
    CHECK(rd(DLR) == 0xFFFFFFFFu);
    for (i = 0; i < count; ++i) {
        wr(plain[i].off, 0u);
        CHECK(rd(plain[i].off) == plain[i].mask);
    }
    wr(DCR1, 0u);
    wr(DCR3, 0u);
    wr(AR, 0u);
    wr(DLR, 0u);
    CHECK(rd(DCR1) == dcr1 && rd(DCR3) == dcr3);
    CHECK(rd(AR) == 0xFFFFFFFEu && rd(DLR) == 0xFFFFFFFFu);
    wr(CR, EN);
    CHECK(rd(CR) == ((soc->cr_lock & cr) | EN));
    wr(CR, 0u);
    CHECK(rd(CR) == (soc->cr_lock & cr));
    CHECK((rd(SR) & (BUSY | TCF)) == 0u);
    wr(CR, 0u);
    CHECK(rd(CR) == 0u);
    CHECK(rd(DLR) == 0xFFFFFFFEu);
    return MM_TRUE;
}

static mm_bool test_registers(void)
{
    CHECK(check_masks(&g_h563, 0x30DF1FCFu, 0x071F3F0Bu, 0x001F0000u));
    CHECK(check_masks(&g_h5f4, 0x73DF1F4Fu, 0x073F3F0Bu, 0x001F00FFu));
    return MM_TRUE;
}

static mm_bool test_access(void)
{
    setup(&g_h563);
    wr(ABR, 0x11223344u);
    CHECK(rdn(ABR, 1u) == 0x44u && rdn(ABR + 3u, 1u) == 0x11u && rdn(ABR + 2u, 2u) == 0x1122u);
    wrn(ABR + 1u, 1u, 0xAAu);
    CHECK(rd(ABR) == 0x1122AA44u);
    wrn(ABR + 2u, 2u, 0x5566u);
    CHECK(rd(ABR) == 0x5566AA44u);
    wrn(ABR + 2u, 4u, 0xFFFFFFFFu);
    CHECK(rd(ABR) == 0x5566AA44u);
    CHECK(rdn(ABR + 2u, 4u) == 0u);

    g_allowed = MM_FALSE;
    CHECK(rd(ABR) == 0u);
    wr(ABR, 1u);
    g_allowed = MM_TRUE;
    CHECK(rd(ABR) == 0x5566AA44u);
    g_clock = MM_FALSE;
    CHECK(rd(ABR) == 0u);
    wr(ABR, 1u);
    g_clock = MM_TRUE;
    CHECK(rd(ABR) == 0x5566AA44u);
    return MM_TRUE;
}

static mm_bool test_triggers(void)
{
    static const mm_u32 reading[2] = { M_RD, M_POLL };
    mm_u32 i;

    setup(&g_h563);
    wr(DCR1, SIZE_64K);

    /* EN = 0 and an empty CCR start nothing. */
    wr(CCR, C_I);
    wr(IR, 0x06u);
    CHECK(g_ntx == 0u && rd(SR) == 0u);
    wr(CR, EN);
    wr(CCR, 0u);
    wr(IR, 0x06u);
    wr(AR, 0u);
    CHECK(g_ntx == 0u && rd(SR) == FTF);

    /* Write mode, no data. */
    wr(CCR, C_I);
    wr(AR, 0u);
    wr(ABR, 0u);
    wr(DLR, 0u);
    wr(DR, 0u);
    CHECK(g_ntx == 0u);
    wr(IR, 0x06u);
    CHECK(g_ntx == 1u && g_log[0].ended && g_log[0].cmd.instr == 0x06u);
    CHECK(g_log[0].cmd.instr_lines == 1u && g_log[0].cmd.instr_bytes == 1u);
    CHECK(g_log[0].cmd.addr_lines == 0u && g_log[0].cmd.data_lines == 0u);
    CHECK(rd(SR) == (TCF | FTF));
    wr(FCR, TCF);
    CHECK(rd(SR) == FTF);
    wr(IR, 0x06u);
    CHECK(g_ntx == 2u);
    wrn(IR, 1u, 0x04u);
    CHECK(g_ntx == 3u && g_log[2].cmd.instr == 0x04u);
    wr(CCR, C_IA);
    CHECK(g_ntx == 3u);
    wr(IR, 0x20u);
    CHECK(g_ntx == 3u);
    wr(AR, 0x1000u);
    CHECK(g_ntx == 4u && g_log[3].cmd.addr == 0x1000u && g_log[3].cmd.addr_bytes == 3u);
    wr(AR, 0x1000u);
    CHECK(g_ntx == 5u);

    /* Write mode with data: only DR, with the DLR written last. */
    wr(CCR, C_IAD);
    wr(IR, 0x02u);
    wr(AR, 0x20u);
    wr(DLR, 3u);
    CHECK(g_ntx == 5u);
    wr(FCR, TCF);
    wr(DR, 0x44332211u);
    CHECK(g_ntx == 6u && g_log[5].writes == 4u && g_log[5].ended);
    CHECK(g_fake[0].mem[0x20] == 0x11u && g_fake[0].mem[0x23] == 0x44u);
    CHECK((rd(SR) & (TCF | BUSY)) == TCF);
    wr(CCR, C_ID);
    wr(IR, 0x01u);
    CHECK(g_ntx == 6u);
    wr(DR, 0u);
    CHECK(g_ntx == 7u);

    /* Read and polling modes. */
    for (i = 0; i < 2u; ++i) {
        wr(CR, EN);
        wr(CCR, C_ID);
        wr(PSMKR, 0u);
        wr(CR, EN | APMS | reading[i]);
        g_ntx = 0u;
        wr(AR, 0u);
        wr(CCR, C_ID);
        wr(DLR, 0u);
        wr(DR, 0u);
        CHECK(g_ntx == 0u);
        wr(IR, 0x05u);
        CHECK(g_ntx == 1u && g_log[0].reads == 1u);
        (void)rdn(DR, 1u);
        CHECK((rd(SR) & BUSY) == 0u);
        wr(CCR, C_IAD);
        wr(IR, 0x05u);
        CHECK(g_ntx == 1u);
        wr(AR, 0x10u);
        CHECK(g_ntx == 2u && g_log[1].cmd.addr == 0x10u);
        (void)rdn(DR, 1u);
        wrn(AR + 1u, 1u, 0x01u);
        CHECK(g_ntx == 3u && g_log[2].cmd.addr == 0x110u);
        (void)rdn(DR, 1u);
    }

    /* A read without data is a plain command. */
    wr(CR, EN);
    wr(CCR, C_I);
    wr(CR, EN | M_RD);
    wr(FCR, 0x1Bu);
    wr(IR, 0x06u);
    CHECK(g_ntx == 4u && rd(SR) == TCF);
    return MM_TRUE;
}

static mm_bool test_command_fields(void)
{
    setup(&g_h563);
    wr(DCR1, DEVSIZE(24u));
    wr(CR, EN);
    /* 4-line instruction (2 bytes), 2-line 32-bit address, 1-line 16-bit alternate, 8-line data. */
    wr(CCR, 0x00000013u | 0x00003200u | 0x00110000u | D8);
    wr(TCR, 0x40000006u);
    wr(ABR, 0xFFFFA55Au);
    wr(DLR, 0u);
    wr(CR, EN | M_RD);
    wr(IR, 0xFFFF1234u);
    wr(AR, 0x01000010u);
    CHECK(g_ntx == 1u);
    CHECK(g_log[0].cmd.instr == 0x1234u && g_log[0].cmd.instr_lines == 4u &&
          g_log[0].cmd.instr_bytes == 2u);
    CHECK(g_log[0].cmd.addr == 0x01000010u && g_log[0].cmd.addr_lines == 2u &&
          g_log[0].cmd.addr_bytes == 4u);
    CHECK(g_log[0].cmd.alt == 0xA55Au && g_log[0].cmd.alt_lines == 1u &&
          g_log[0].cmd.alt_bytes == 2u);
    CHECK(g_log[0].cmd.data_lines == 8u && g_log[0].cmd.dummy == 6u && !g_log[0].cmd.data_dtr);
    return MM_TRUE;
}

static mm_bool test_octal_dtr_odd(void)
{
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_OCT);
    wr(DLR, 2u);
    wr(IR, 0x80u);
    wr(AR, 5u);

    wr(DR, 0x44332211u);
    CHECK(g_ntx == 1u && g_log[0].cmd.addr == 4u && g_log[0].writes == 4u && g_log[0].ended);
    CHECK(g_log[0].cmd.data_dtr && g_log[0].cmd.data_lines == 8u);
    wr(CCR, C_OCT | DQSE);
    wr(DR, 0x44332211u);
    CHECK(g_ntx == 2u && g_log[1].cmd.addr == 5u && g_log[1].writes == 3u && g_log[1].ended);

    wr(CR, EN | M_RD);
    wr(AR, 5u);
    CHECK(g_ntx == 3u && g_log[2].cmd.addr == 4u && g_log[2].reads == 4u);
    CHECK(rd(AR) == 5u && rd(DLR) == 2u);
    (void)rd(DR);

    /* DMM: bit 0 of AR and DLR is forced, no device answers. */
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(CR, EN | DMM | M_RD);
    CHECK(rd(AR) == 4u && rd(DLR) == 3u);
    wr(AR, 9u);
    CHECK(rd(AR) == 8u && FLEVEL(rd(SR)) == 4u && g_ntx == 3u);
    CHECK(rd(DR) == 0xFFFFFFFFu);
    CHECK((rd(SR) & (TCF | BUSY)) == TCF);
    wr(CR, EN);
    CHECK(rd(AR) == 9u && rd(DLR) == 2u);
    return MM_TRUE;
}

static mm_bool test_chip_select(void)
{
    mm_u32 v = 0u;

    setup(&g_h5f4);
    wr(DCR1, DEVSIZE(8u));
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 3u);
    wr(CR, EN | CSSEL | M_RD);
    wr(AR, 0u);
    CHECK(g_ntx == 1u && g_log[0].ncs == 1u);
    (void)rd(DR);
    wr(CR, EN | M_RD);
    wr(AR, 0u);
    CHECK(g_ntx == 2u && g_log[1].ncs == 0u);
    (void)rd(DR);

    /* CSSEL is ignored with EXTENDMEM. */
    wr(DCR1, DEVSIZE(8u) | EXTENDMEM);
    wr(CR, EN | CSSEL | M_RD);
    wr(AR, 254u);
    CHECK(g_ntx == 4u);
    CHECK(g_log[2].ncs == 0u && g_log[2].cmd.addr == 254u && g_log[2].reads == 2u);
    CHECK(g_log[3].ncs == 1u && g_log[3].cmd.addr == 256u && g_log[3].reads == 2u);
    CHECK(rd(DR) == ((expect_bytes(254u, 4u) & 0xFFFFu) |
                     (~expect_bytes(254u, 4u) & 0xFFFF0000u)));
    wr(CR, EN | M_RD);
    wr(CCR, C_ID);
    wr(IR, 0x9Fu);
    CHECK(g_ntx == 5u && g_log[4].ncs == 0u);
    (void)rd(DR);

    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(CR, EN | M_MM);
    CHECK(win_rd(254u, 4u, &v));
    CHECK(g_ntx == 7u && g_log[5].ncs == 0u && g_log[6].ncs == 1u && g_log[6].cmd.addr == 256u);
    return MM_TRUE;
}

static mm_bool test_release(void)
{
    mm_u32 i;

    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    stm32_octospi_release(&g_s);

    /* Indirect write. */
    wr(CCR, C_IAD);
    wr(DLR, 7u);
    wr(AR, 0x40u);
    wr(DR, 0x03020100u);
    CHECK(!g_log[0].ended && (rd(SR) & (BUSY | TCF)) == BUSY);
    stm32_octospi_release(&g_s);
    stm32_octospi_release(&g_s);
    CHECK(g_log[0].ended && (rd(SR) & (BUSY | TCF)) == BUSY);
    wr(DR, 0x07060504u);
    CHECK(g_ntx == 2u && g_log[1].cmd.addr == 0x44u && g_log[1].writes == 4u && g_log[1].ended);
    CHECK((rd(SR) & (BUSY | TCF)) == TCF);
    for (i = 0; i < 8u; ++i) {
        CHECK(g_fake[0].mem[0x40u + i] == i);
    }

    /* Indirect read. */
    wr(FCR, TCF);
    wr(DLR, 63u);
    wr(CR, EN | M_RD);
    wr(AR, 0x100u);
    CHECK(g_ntx == 3u && !g_log[2].ended);
    stm32_octospi_release(&g_s);
    CHECK(g_log[2].ended);
    for (i = 0; i < 64u; i += 4u) {
        CHECK(rd(DR) == expect_bytes(0x100u + i, 4u));
    }
    CHECK(g_ntx == 4u && g_log[3].cmd.addr == 0x120u && g_log[3].reads == 32u);
    CHECK((rd(SR) & (BUSY | TCF)) == TCF);

    /* Memory-mapped write. */
    wr(CR, EN);
    wr(WCCR, C_IAD | DQSE);
    wr(CR, EN | M_MM);
    CHECK(win_wr(0x200u, 1u, 0xA0u) && win_wr(0x201u, 1u, 0xA1u));
    CHECK(g_ntx == 5u && !g_log[4].ended);
    stm32_octospi_release(&g_s);
    CHECK(g_log[4].ended && (rd(SR) & BUSY) != 0u);
    CHECK(win_wr(0x202u, 1u, 0xA2u));
    CHECK(g_ntx == 6u && g_log[5].cmd.addr == 0x202u);
    CHECK(g_fake[0].mem[0x201] == 0xA1u && g_fake[0].mem[0x202] == 0xA2u);
    return MM_TRUE;
}

static mm_bool check_read(mm_u32 len, mm_u32 width)
{
    const mm_u32 addr = 0x300u;
    mm_u32 left = len;

    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN | FTH(3u));
    wr(CCR, C_IAD);
    wr(DLR, len - 1u);
    wr(CR, EN | FTH(3u) | M_RD);
    CHECK(rd(SR) == 0u);
    wr(AR, addr);
    for (;;) {
        mm_u32 level = left < 32u ? left : 32u;
        mm_u32 n = left < width ? left : width;
        mm_u32 sr = rd(SR);

        CHECK(FLEVEL(sr) == level);
        CHECK(((sr & TCF) != 0u) == (left <= 32u));
        CHECK(((sr & BUSY) != 0u) == (left != 0u));
        CHECK(((sr & FTF) != 0u) == (left != 0u));
        CHECK(g_log[0].ended == (left <= 32u));
        if (left == 0u) {
            break;
        }
        CHECK(rdn(DR, width) == expect_bytes(addr + len - left, n));
        left -= n;
    }
    CHECK(rd(DR) == 0u);
    CHECK(g_ntx == 1u && g_log[0].reads == len);
    return MM_TRUE;
}

static mm_bool test_indirect_read(void)
{
    static const mm_u32 lens[4] = { 1u, 32u, 33u, 100u };
    mm_u32 i;
    mm_u32 width;

    for (i = 0; i < 4u; ++i) {
        for (width = 1u; width <= 4u; width *= 2u) {
            CHECK(check_read(lens[i], width));
        }
    }

    /* Highest threshold; accesses inside DR are ignored. */
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN | FTH(31u));
    wr(CCR, C_IAD);
    wr(DLR, 31u);
    wr(CR, EN | FTH(31u) | M_RD);
    wr(AR, 0u);
    CHECK((rd(SR) & FTF) != 0u);
    CHECK(rdn(DR + 1u, 1u) == 0u && rdn(DR + 2u, 2u) == 0u);
    wr(DR, 0u);
    CHECK(FLEVEL(rd(SR)) == 32u);
    return MM_TRUE;
}

static mm_bool test_indirect_write(void)
{
    mm_u32 i;

    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    CHECK(rd(SR) == FTF && rd(DR) == 0u);
    wr(CCR, C_IAD);
    wr(DLR, 2u);
    wr(AR, 0x80u);
    wrn(DR + 1u, 1u, 0x99u);
    CHECK(g_ntx == 0u);
    wr(DR, 0xDDCCBBAAu);
    CHECK(g_ntx == 1u && g_log[0].writes == 3u && g_log[0].ended);
    CHECK(g_fake[0].mem[0x82] == 0xCCu && g_fake[0].mem[0x83] == pattern(0x83u));
    wrn(DR, 1u, 0x01u);
    CHECK(g_ntx == 2u && !g_log[1].ended);
    CHECK(rd(SR) == (TCF | FTF | BUSY));
    wrn(DR, 2u, 0x0302u);
    CHECK(g_ntx == 2u && g_log[1].writes == 3u && g_log[1].ended);
    CHECK(g_fake[0].mem[0x80] == 0x01u && g_fake[0].mem[0x82] == 0x03u);

    /* No device: the command completes. */
    g_no_device = MM_TRUE;
    wr(FCR, TCF);
    wr(DR, 0u);
    CHECK(g_ntx == 2u && rd(SR) == (TCF | FTF));
    wr(CR, EN | M_RD);
    wr(AR, 0x80u);
    CHECK(rd(DR) == 0x00FFFFFFu);
    g_no_device = MM_FALSE;

    /* Undefined length ends at the device size. */
    wr(CR, EN);
    wr(DLR, 0xFFFFFFFFu);
    wr(FCR, TCF);
    wr(CR, EN | M_RD);
    wr(AR, 0xFFF0u);
    CHECK(g_ntx == 3u && g_log[2].reads == 16u && (rd(SR) & TCF) != 0u);
    wr(CR, EN | M_RD | ABORT);

    /* DEVSIZE = 31: no end, the address wraps. */
    wr(FCR, TCF);
    wr(DCR1, DEVSIZE(31u));
    wr(CCR, C_IAD | 0x3000u);
    wr(AR, 0xFFFFFFF0u);
    for (i = 0; i < 64u; i += 4u) {
        CHECK(rd(DR) == expect_bytes((0xFFF0u + i) & 0xFFFFu, 4u));
    }
    CHECK(g_ntx == 4u && (rd(SR) & (TCF | BUSY)) == BUSY);
    wr(CR, EN | M_RD | ABORT);
    CHECK(rd(SR) == TCF && g_log[3].ended);
    return MM_TRUE;
}

static mm_bool test_transfer_error(void)
{
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 3u);
    wr(AR, 0x10000u);
    CHECK(rd(SR) == FTF);
    wr(DR, 0u);
    CHECK(g_ntx == 0u && rd(SR) == (TEF | FTF));
    wr(FCR, TEF);
    CHECK(rd(SR) == FTF);

    wr(CR, EN | M_RD);
    wr(AR, 0xFFFDu);
    CHECK(g_ntx == 0u && rd(SR) == TEF);
    wr(FCR, TEF);
    wr(AR, 0xFFFCu);
    CHECK(g_ntx == 1u && (rd(SR) & (TEF | TCF)) == TCF);
    (void)rd(DR);
    wr(FCR, TCF);

    /* A stale AR does not matter without address. */
    wr(AR, 0x20000u);
    CHECK(rd(SR) == TEF);
    wr(FCR, TEF);
    wr(CCR, C_ID);
    wr(IR, 0x9Fu);
    CHECK(g_ntx == 2u && (rd(SR) & TEF) == 0u);
    (void)rd(DR);

    /* No data: only the address counts. */
    wr(CR, EN);
    wr(FCR, TCF);
    wr(CCR, C_IA);
    wr(AR, 0xFFFFu);
    CHECK(g_ntx == 3u && rd(SR) == (TCF | FTF));
    wr(FCR, TCF);
    wr(AR, 0x10000u);
    CHECK(g_ntx == 3u && rd(SR) == (TEF | FTF));
    wr(FCR, TEF);

    /* Polling checks the address only. */
    wr(CCR, C_IAD);
    wr(PSMKR, 0u);
    wr(CR, EN | APMS | M_POLL);
    wr(AR, 0x10000u);
    CHECK(g_ntx == 3u && rd(SR) == TEF);
    wr(FCR, TEF);
    wr(AR, 0xFFFFu);
    CHECK(g_ntx == 4u && rd(SR) == (SMF | FTF));
    return MM_TRUE;
}

static void poll_setup(mm_u32 len, mm_u32 mask, mm_u32 match, mm_u32 cr)
{
    setup(&g_h563);
    g_fake[0].use_status = MM_TRUE;
    wr(DCR1, SIZE_64K);
    wr(DCR2, 1u);
    wr(PIR, 0x10u);
    wr(PSMKR, mask);
    wr(PSMAR, match);
    wr(DLR, len - 1u);
    wr(CCR, C_ID);
    wr(CR, cr | EN | M_POLL);
}

/* The period is (16 + 16) * 2 = 64 cycles. */
static mm_bool test_polling(void)
{
    mm_u32 len;

    poll_setup(1u, 1u, 0u, APMS);
    CHECK(rd(SR) == 0u);
    g_fake[0].status[0] = 0x03u;
    wr(IR, 0x05u);
    CHECK(g_ntx == 1u && g_log[0].reads == 1u && g_log[0].ended);
    CHECK(rd(SR) == (BUSY | FTF));
    CHECK(rdn(DR, 1u) == 0x03u);
    CHECK(rd(SR) == BUSY);
    advance(63u);
    CHECK(g_ntx == 1u);
    advance(1u);
    CHECK(g_ntx == 2u && rd(SR) == (BUSY | FTF));
    advance(200u);
    CHECK(g_ntx == 3u);
    g_fake[0].status[0] = 0x02u;
    advance(55u);
    CHECK(g_ntx == 3u);
    advance(1u);
    CHECK(g_ntx == 4u && rd(SR) == (SMF | FTF));
    advance(1000u);
    CHECK(g_ntx == 4u);
    CHECK(rd(DR) == 0x02u);
    CHECK(rd(SR) == SMF);
    wr(FCR, SMF);
    CHECK(rd(SR) == 0u);

    /* A match that is already true; the stale FTF and data go with the mode. */
    wr(IR, 0x05u);
    CHECK(g_ntx == 5u && rd(SR) == (SMF | FTF));
    wr(CR, EN | M_RD);
    CHECK(rd(SR) == SMF);
    wr(CR, EN | M_POLL);
    CHECK(rd(SR) == SMF && rd(DR) == 0u);

    for (len = 1u; len <= 5u; ++len) {
        mm_u32 n = len < 4u ? len : 4u;
        mm_u32 data = 0x44332211u & (n == 4u ? 0xFFFFFFFFu : (1u << (8u * n)) - 1u);

        poll_setup(len, 0xFFFFFFFFu, data, APMS);
        g_fake[0].status[0] = 0x11u;
        g_fake[0].status[1] = 0x22u;
        g_fake[0].status[2] = 0x33u;
        g_fake[0].status[3] = 0x44u;
        wr(IR, 0x05u);
        CHECK(g_log[0].reads == n && rd(SR) == (SMF | FTF));
        CHECK(rd(DR) == data);
    }

    /* OR: any unmasked bit equal. */
    poll_setup(1u, 0x03u, 0x03u, APMS | PMM);
    wr(IR, 0x05u);
    CHECK(rd(SR) == (BUSY | FTF));
    g_fake[0].status[0] = 0x02u;
    advance(64u);
    CHECK(rd(SR) == (SMF | FTF));
    poll_setup(1u, 0u, 0u, APMS | PMM);
    wr(IR, 0x05u);
    CHECK((rd(SR) & SMF) == 0u);
    poll_setup(1u, 0u, 0xFFu, APMS);
    wr(IR, 0x05u);
    CHECK((rd(SR) & SMF) != 0u);

    /* APMS = 0 goes on after a match. */
    poll_setup(1u, 1u, 0u, 0u);
    wr(IR, 0x05u);
    CHECK(rd(SR) == (BUSY | SMF | FTF));
    wr(FCR, SMF);
    CHECK((rd(SR) & SMF) == 0u);
    advance(64u);
    CHECK(rd(SR) == (BUSY | SMF | FTF) && g_ntx == 2u);
    wr(CR, EN | M_POLL | ABORT);
    CHECK(rd(SR) == (SMF | TCF));
    advance(64u);
    CHECK(g_ntx == 2u);
    return MM_TRUE;
}

static mm_bool test_poll_events(void)
{
    /* Busy device: straight to the first poll after the busy time. */
    poll_setup(1u, 1u, 0u, APMS | SMIE);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);
    g_fake[0].status[0] = 0x01u;
    g_fake[0].busy = 1000u;
    wr(IR, 0x05u);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 1024u);
    advance(10u);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 1014u);
    g_fake[0].busy = 20u;
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 54u);
    g_fake[0].status[0] = 0u;
    advance(54u);
    CHECK(rd(SR) == (SMF | FTF) && pending());
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);

    /* Idle device without a match: the status cannot change. */
    poll_setup(1u, 1u, 1u, APMS | SMIE | FTIE);
    wr(IR, 0x05u);
    CHECK(rd(SR) == (BUSY | FTF));
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);
    (void)rdn(DR, 1u);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 64u);

    /* Repeated matches. */
    poll_setup(1u, 1u, 0u, SMIE);
    wr(IR, 0x05u);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);
    advance(4u);
    wr(FCR, SMF);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 60u);
    advance(60u);
    CHECK((rd(SR) & SMF) != 0u);
    return MM_TRUE;
}

static void mm_setup(const struct stm32_octospi_soc *soc, mm_u32 cr, mm_u32 dcr1, mm_u32 ccr,
                     mm_u32 wccr)
{
    setup(soc);
    wr(DCR1, dcr1);
    wr(CCR, ccr);
    wr(IR, 0x03u);
    wr(WCCR, wccr);
    wr(WIR, 0x02u);
    wr(CR, cr | EN | M_MM);
}

static mm_bool test_memory_mapped(void)
{
    mm_u32 v = 0u;
    mm_u32 i;

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    wr(WTCR, 7u);
    wr(WABR, 0x5Au);
    CHECK(rd(SR) == 0u && g_ntx == 0u);
    wr(AR, 0x1234u);
    CHECK(rd(AR) == 0u);
    g_window_blocked = MM_TRUE;
    v = 1u;
    CHECK(win_rd(0x100u, 4u, &v) && v == 0u && win_wr(0x100u, 4u, 0x55u));
    CHECK(rd(SR) == 0u && g_ntx == 0u);
    g_window_blocked = MM_FALSE;
    g_window_calls = 0u;
    CHECK(win_rd(0x100u, 4u, &v) && v == expect_bytes(0x100u, 4u));
    CHECK(rd(SR) == BUSY && g_ntx == 1u && g_window_calls == 1u);
    CHECK(g_log[0].cmd.instr == 0x03u && g_log[0].cmd.addr == 0x100u);
    CHECK(rd(DR) == 0u);
    wr(DR, 0u);
    wr(CCR, 0u);
    CHECK(rd(CCR) == C_IAD);
    CHECK(win_rd(0x104u, 1u, &v) && v == pattern(0x104u));
    CHECK(win_rd(0x105u, 2u, &v) && v == expect_bytes(0x105u, 2u));
    CHECK(g_ntx == 1u && g_log[0].reads == 7u);
    CHECK(win_rd(0x105u, 4u, &v) && v == expect_bytes(0x105u, 4u));
    CHECK(g_ntx == 2u && g_log[0].ended);

    /* Stores form one transaction until a jump or a read. */
    for (i = 0; i < 8u; ++i) {
        CHECK(win_wr(0x200u + i, 1u, 0xC0u + i));
    }
    CHECK(g_ntx == 3u && g_log[1].ended && !g_log[2].ended && g_log[2].writes == 8u);
    CHECK(g_log[2].cmd.instr == 0x02u && g_log[2].cmd.dummy == 7u);
    CHECK(win_wr(0x300u, 4u, 0x04030201u));
    CHECK(g_ntx == 4u && g_log[2].ended && g_fake[0].mem[0x303] == 0x04u);
    CHECK(win_rd(0x304u, 1u, &v));
    CHECK(g_ntx == 5u && g_log[3].ended && g_log[4].cmd.instr == 0x03u);
    CHECK(win_wr(0x305u, 1u, 0u));
    CHECK(g_ntx == 6u);
    wr(CR, EN | M_MM | ABORT);
    CHECK(g_log[5].ended && rd(SR) == TCF);
    CHECK(win_wr(0x306u, 1u, 0u));
    CHECK(g_ntx == 7u && (rd(SR) & BUSY) != 0u);
    wr(CR, M_MM);
    CHECK(g_log[6].ended && rd(SR) == TCF);
    wr(CR, EN | M_MM);
    CHECK(win_wr(0x307u, 1u, 0u));
    stm32_octospi_reset(&g_s);
    CHECK(g_log[7].ended && rd(SR) == 0u && rd(CR) == 0u);

    /* 24-bit addresses are truncated on the wire. */
    mm_setup(&g_h563, 0u, DEVSIZE(24u), C_IAD, C_IAD | DQSE);
    CHECK(win_rd(0x01000010u, 1u, &v) && g_log[0].cmd.addr == 0x10u);

    /* DQSE = 0 on one line works, with a warning. */
    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD);
    CHECK(win_wr(0u, 1u, 0x77u) && g_fake[0].mem[0] == 0x77u && g_s.warned != 0u);

    /* No address phase. */
    mm_setup(&g_h563, 0u, SIZE_64K, C_ID, C_ID | DQSE);
    CHECK(win_rd(0x40u, 4u, &v) && g_ntx == 1u && g_log[0].cmd.addr_lines == 0u);

    setup_window(&g_h563, MM_FALSE);
    wr(CR, EN | M_MM);
    CHECK(!win_rd(0u, 4u, &v));
    return MM_TRUE;
}

static mm_bool test_timeout(void)
{
    mm_u32 v = 0u;

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    wr(CR, EN);
    wr(DCR2, 1u);
    wr(LPTR, 100u);
    wr(CR, EN | TCEN | TOIE | M_MM);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);
    CHECK(win_wr(0u, 4u, 0u));
    CHECK(stm32_octospi_cycles_until_event(&g_s) == 264u);
    advance(263u);
    CHECK(rd(SR) == BUSY && !g_log[0].ended);
    CHECK(win_wr(4u, 4u, 0u));
    CHECK(g_ntx == 1u);
    advance(263u);
    CHECK(rd(SR) == BUSY && stm32_octospi_cycles_until_event(&g_s) == 1u);
    advance(1u);
    CHECK(rd(SR) == (BUSY | TOF) && g_log[0].ended && pending());
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);
    wr(FCR, TOF);
    CHECK(rd(SR) == BUSY);
    CHECK(win_wr(8u, 4u, 0u) && g_ntx == 2u && g_log[1].cmd.addr == 8u);
    CHECK(win_rd(0x40u, 4u, &v));
    advance(264u);
    CHECK(rd(SR) == (BUSY | TOF) && g_log[2].ended);

    /* LPTR = 0 keeps the slack of one translation block; TCEN = 0 never ends. */
    mm_setup(&g_h563, TCEN, SIZE_64K, C_IAD, C_IAD | DQSE);
    CHECK(win_rd(0u, 4u, &v));
    advance(63u);
    CHECK(!g_log[0].ended);
    advance(1u);
    CHECK(g_log[0].ended);
    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    CHECK(win_rd(0u, 4u, &v));
    advance(1000000u);
    CHECK(rd(SR) == BUSY && !g_log[0].ended);
    return MM_TRUE;
}

static mm_bool test_csbound(void)
{
    mm_u32 v = 0u;
    mm_u32 i;

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    wr(CR, EN);
    wr(DCR3, 4u << 16);
    wr(CR, EN | M_MM);
    for (i = 0; i < 32u; i += 4u) {
        CHECK(win_wr(8u + i, 4u, 0x01010101u * i));
    }
    CHECK(g_ntx == 3u);
    CHECK(g_log[0].cmd.addr == 8u && g_log[0].writes == 8u);
    CHECK(g_log[1].cmd.addr == 16u && g_log[1].writes == 16u);
    CHECK(g_log[2].cmd.addr == 32u && g_log[2].writes == 8u);
    CHECK(win_rd(0x10Eu, 4u, &v) && v == expect_bytes(0x10Eu, 4u));
    CHECK(g_ntx == 5u && g_log[3].reads == 2u && g_log[4].cmd.addr == 0x110u);

    wr(CR, EN | M_MM | ABORT);
    wr(CR, EN);
    wr(DLR, 39u);
    wr(CR, EN | M_RD);
    wr(AR, 0x200u);
    for (i = 0; i < 40u; i += 4u) {
        CHECK(rd(DR) == expect_bytes(0x200u + i, 4u));
    }
    CHECK(g_ntx == 8u && g_log[5].reads == 16u && g_log[6].reads == 16u && g_log[7].reads == 8u);
    CHECK(g_log[7].cmd.addr == 0x220u && g_log[7].ended);

    /* A transfer that ends on the boundary has no empty transaction after it. */
    wr(CR, EN);
    wr(DLR, 15u);
    wr(AR, 0x400u);
    for (i = 0; i < 4u; ++i) {
        wr(DR, i);
    }
    CHECK(g_ntx == 9u && g_log[8].writes == 16u && g_log[8].ended);

    /* No split without address. */
    wr(CCR, C_ID);
    wr(DLR, 31u);
    wr(CR, EN | M_RD);
    wr(IR, 0x9Fu);
    CHECK(g_ntx == 10u && g_log[9].reads == 32u);
    return MM_TRUE;
}

static mm_bool refused(mm_u32 offset, mm_u32 size, mm_bool write)
{
    mm_u32 v = 0u;
    mm_u32 sr = rd(SR);
    mm_bool ok = write ? win_wr(offset, size, 0u) : win_rd(offset, size, &v);
    return !ok && rd(SR) == sr && g_ntx == 0u;
}

static mm_bool test_refusals(void)
{
    mm_u32 v = 0u;

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    g_clock = MM_FALSE;
    CHECK(!win_rd(0u, 4u, &v) && !win_wr(0u, 4u, 0u));
    g_clock = MM_TRUE;
    CHECK(refused(0x10000u, 1u, MM_FALSE) && refused(0xFFFDu, 4u, MM_FALSE));
    CHECK(refused(0x10000u, 1u, MM_TRUE) && refused(0x0FFFFFFFu, 1u, MM_FALSE));
    wr(CR, M_MM);
    CHECK(refused(0u, 4u, MM_FALSE) && refused(0u, 4u, MM_TRUE));
    wr(CR, EN | M_RD);
    CHECK(refused(0u, 4u, MM_FALSE) && refused(0u, 4u, MM_TRUE));
    wr(CR, EN);
    CHECK(refused(0u, 4u, MM_FALSE));
    wr(CR, EN | M_MM);
    CHECK(win_rd(0xFFFCu, 4u, &v) && v == expect_bytes(0xFFFCu, 4u));

    mm_setup(&g_h563, 0u, SIZE_64K, C_IA, C_IAD | DQSE);
    CHECK(refused(0u, 4u, MM_FALSE) && win_wr(0u, 4u, 0u));
    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IA | DQSE);
    CHECK(refused(0u, 4u, MM_TRUE) && win_rd(0u, 4u, &v));

    mm_setup(&g_h563, 0u, SIZE_64K, C_OCT, C_OCT);
    CHECK(refused(0u, 4u, MM_TRUE) && win_rd(0u, 4u, &v));
    mm_setup(&g_h563, 0u, SIZE_64K, C_OCT, C_OCT | DQSE);
    CHECK(win_wr(1u, 1u, 0x12u) && g_fake[0].mem[1] == 0x12u);

    mm_setup(&g_h563, DMM, SIZE_64K, C_IAD | D4, C_IAD | D4);
    CHECK(refused(0u, 4u, MM_TRUE));
    CHECK(win_rd(0u, 4u, &v) && v == 0xFFFFFFFFu && g_ntx == 0u);
    mm_setup(&g_h563, DMM, SIZE_64K, C_IAD | D4, C_IAD | D4 | DQSE);
    CHECK(refused(1u, 1u, MM_TRUE) && win_wr(2u, 2u, 0u));
    mm_setup(&g_h563, DMM, SIZE_64K, C_IAD | D4, C_IAD | D4 | DQSE);
    wr(CR, EN | DMM);
    wr(CCR, 0x04002101u);
    wr(WCCR, 0x04002101u | DQSE);
    wr(CR, EN | DMM | M_MM);
    CHECK(refused(0u, 4u, MM_FALSE) && refused(0u, 4u, MM_TRUE));

    /* HyperBus: DMODE = 0 is no error, no device answers. */
    mm_setup(&g_h563, 0u, SIZE_64K | MTYP(4u), 0u, 0u);
    CHECK(refused(0u, 4u, MM_TRUE));
    CHECK(win_rd(0u, 4u, &v) && v == 0xFFFFFFFFu && g_ntx == 0u);
    mm_setup(&g_h563, 0u, SIZE_64K | MTYP(5u), 0u, DQSE);
    CHECK(win_wr(0u, 4u, 0u) && g_ntx == 0u);

    /* The window is 256 MB even with a larger device. */
    mm_setup(&g_h563, 0u, DEVSIZE(31u), C_IAD, C_IAD | DQSE);
    CHECK(win_rd(0x0FFFFFFCu, 4u, &v) && !win_rd(0x0FFFFFFEu, 4u, &v));
    return MM_TRUE;
}

static mm_bool test_abort(void)
{
    mm_u32 v = 0u;

    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CR, EN | ABORT);
    CHECK(rd(SR) == FTF && rd(CR) == EN);

    /* Indirect read; FMODE is locked in the write that aborts and free in the next. */
    wr(CCR, C_IAD);
    wr(DLR, 99u);
    wr(CR, EN | M_RD);
    wr(AR, 0u);
    wr(CR, EN | ABORT);
    CHECK(g_log[0].ended && rd(SR) == TCF && rd(CR) == (EN | M_RD));
    CHECK(rd(DR) == 0u);
    wr(CR, EN);
    CHECK(rd(CR) == EN);
    wr(FCR, TCF);

    /* Indirect write: the bytes so far are committed by end. */
    wr(DR, 0u);
    CHECK(!g_log[1].ended);
    wr(CR, EN | ABORT);
    CHECK(g_log[1].ended && g_log[1].writes == 4u && rd(SR) == (TCF | FTF));
    wr(FCR, TCF);

    /* EN = 0: no TCF, registers stay. */
    wr(CR, EN | M_RD);
    wr(AR, 0x10u);
    CHECK((rd(SR) & BUSY) != 0u);
    wr(CR, M_RD);
    CHECK(g_log[2].ended && rd(SR) == 0u && rd(DLR) == 99u);

    poll_setup(1u, 1u, 1u, 0u);
    wr(IR, 0x05u);
    CHECK(rd(SR) == (BUSY | FTF));
    wr(CR, EN | M_POLL | ABORT);
    CHECK(rd(SR) == TCF);
    wr(FCR, TCF);
    wr(IR, 0x05u);
    wr(CR, M_POLL);
    CHECK(rd(SR) == 0u);
    wr(CR, EN | M_POLL);
    CHECK(rd(SR) == 0u);

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    CHECK(win_rd(0u, 4u, &v));
    wr(CR, M_MM);
    CHECK(rd(SR) == 0u && g_log[0].ended);
    return MM_TRUE;
}

static mm_bool test_free_running_clock(void)
{
    setup(&g_h5f4);
    wr(DCR1, SIZE_64K);
    wr(CCR, C_I);
    wr(CR, EN);
    wr(DCR1, SIZE_64K | FRCK);
    CHECK((rd(SR) & BUSY) != 0u);
    wr(IR, 0x06u);
    CHECK(g_ntx == 0u);
    wr(CR, EN | ABORT);
    CHECK((rd(SR) & (BUSY | TCF)) == TCF);
    wr(FCR, TCF);
    wr(CR, EN);
    CHECK((rd(SR) & BUSY) == 0u);
    wr(IR, 0x06u);
    CHECK(g_ntx == 0u);
    CHECK((rd(DCR1) & FRCK) != 0u);
    wr(DCR1, SIZE_64K);
    CHECK((rd(DCR1) & FRCK) == 0u);
    wr(IR, 0x06u);
    CHECK(g_ntx == 1u && (rd(SR) & TCF) != 0u);
    return MM_TRUE;
}

static void irq_enter(void)
{
    mm_nvic_set_pending(&g_nvic, IRQ, MM_FALSE);
    mm_nvic_set_active(&g_nvic, IRQ, MM_TRUE);
}

static mm_bool test_irq(void)
{
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IA);
    wr(AR, 0u);
    wr(AR, 0x10000u);
    CHECK(rd(SR) == (TEF | TCF | FTF) && !pending());

    /* Enable after the flags; one flag served per entry. */
    wr(CR, EN | TCIE | TEIE);
    CHECK(pending());
    irq_enter();
    wr(FCR, TCF);
    CHECK(!pending());
    advance(1u);
    CHECK(!pending());
    mm_nvic_set_active(&g_nvic, IRQ, MM_FALSE);
    advance(1u);
    CHECK(pending());
    irq_enter();
    wr(FCR, TEF);
    mm_nvic_set_active(&g_nvic, IRQ, MM_FALSE);
    advance(1u);
    CHECK(!pending());

    wr(AR, 0u);
    CHECK(pending());
    mm_nvic_set_pending(&g_nvic, IRQ, MM_FALSE);
    wr(CR, EN);
    wr(FCR, TCF);
    CHECK(!pending());

    /* FTF of an idle write mode is a level too. */
    wr(CR, EN | FTIE);
    CHECK(pending());
    return MM_TRUE;
}

static void dma_read_setup(mm_u32 len, mm_u32 width)
{
    setup(&g_h563);
    g_dma.width = width;
    wr(DCR1, SIZE_64K);
    wr(CR, EN | FTH(3u));
    wr(CCR, C_IAD);
    wr(DLR, len - 1u);
    wr(CR, EN | FTH(3u) | M_RD);
}

static mm_bool dma_data_ok(mm_u32 addr, mm_u32 len)
{
    mm_u32 i;
    for (i = 0; i < len; ++i) {
        if (g_dma.buf[i] != pattern(addr + i)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

static mm_bool test_dma(void)
{
    const mm_u32 rx = EN | FTH(3u) | M_RD;
    mm_u32 i;

    /* HAL order: channel, AR, then DMAEN. The last bytes are below the threshold. */
    dma_read_setup(50u, 1u);
    g_dma.beats = 50u;
    wr(AR, 0x500u);
    CHECK(g_dma.calls == 0u);
    wr(CR, rx | DMAEN);
    CHECK(g_dma.beats == 0u && dma_data_ok(0x500u, 50u) && rd(SR) == TCF);
    CHECK(g_dma.calls == 50u);

    /* Channel enabled late. */
    dma_read_setup(10u, 1u);
    wr(AR, 0x500u);
    wr(CR, rx | DMAEN);
    CHECK(g_dma.calls == 1u && FLEVEL(rd(SR)) == 10u);
    g_dma.beats = 10u;
    stm32_octospi_dma_ready(&g_s);
    CHECK(g_dma.beats == 0u && dma_data_ok(0x500u, 10u));

    /* Ready reported while a request returns NONE. */
    dma_read_setup(10u, 1u);
    g_dma.beats = 4u;
    g_dma.rerun_beats = 6u;
    wr(AR, 0x500u);
    wr(CR, rx | DMAEN);
    CHECK(g_dma.beats == 0u && g_dma.pos == 10u && dma_data_ok(0x500u, 10u));

    /* A CPU pop is followed by a pass. */
    dma_read_setup(8u, 4u);
    wr(AR, 0x500u);
    wr(CR, rx | DMAEN);
    g_dma.beats = 1u;
    CHECK(rd(DR) == expect_bytes(0x500u, 4u));
    CHECK(g_dma.beats == 0u && dma_data_ok(0x504u, 4u));

    dma_read_setup(8u, 1u);
    g_dma.no_access = MM_TRUE;
    wr(AR, 0u);
    wr(CR, rx | DMAEN);
    CHECK(g_dma.calls == 1u && FLEVEL(rd(SR)) == 8u);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);

    /* 1024 beats per pass, the tick goes on. */
    dma_read_setup(3000u, 1u);
    g_dma.beats = 3000u;
    wr(AR, 0x1000u);
    wr(CR, rx | DMAEN);
    CHECK(g_dma.pos == 1024u && stm32_octospi_cycles_until_event(&g_s) == 1u);
    advance(1u);
    CHECK(g_dma.pos == 2048u);
    advance(1u);
    CHECK(g_dma.pos == 3000u && dma_data_ok(0x1000u, 3000u) && rd(SR) == TCF);
    CHECK(stm32_octospi_cycles_until_event(&g_s) == STM32_OCTOSPI_NO_EVENT);

    /* Transmit. */
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN | FTH(3u));
    wr(CCR, C_IAD);
    wr(DLR, 63u);
    wr(AR, 0x600u);
    g_dma.width = 4u;
    g_dma.beats = 16u;
    g_dma.to_device = MM_TRUE;
    for (i = 0; i < 64u; ++i) {
        g_dma.buf[i] = (mm_u8)(0x80u + i);
    }
    wr(CR, EN | FTH(3u) | DMAEN | TCIE);
    CHECK(g_dma.beats == 0u && g_ntx == 1u && g_log[0].writes == 64u && g_log[0].ended);
    CHECK(memcmp(&g_fake[0].mem[0x600], g_dma.buf, 64u) == 0);
    CHECK(rd(SR) == (TCF | FTF) && pending());

    /* No request without DMODE, while polling or when memory-mapped. */
    wr(CR, EN);
    wr(CCR, C_I);
    g_dma.calls = 0u;
    wr(CR, EN | DMAEN);
    CHECK(g_dma.calls == 0u);
    wr(CR, EN);
    wr(CCR, C_ID);
    wr(PSMKR, 0u);
    wr(CR, EN | M_POLL | APMS);
    wr(CR, EN | M_POLL | APMS | DMAEN);
    wr(IR, 0x05u);
    CHECK((rd(SR) & FTF) != 0u && g_dma.calls == 0u);
    wr(CR, EN | M_MM | DMAEN);
    CHECK(g_dma.calls == 0u);
    return MM_TRUE;
}

static mm_bool test_peek(void)
{
    struct stm32_octospi_state before;
    mm_u8 b[4];
    mm_u32 v = 0u;

    setup(&g_h563);
    mmio_bus_enable_step_hooks(&g_bus);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 7u);
    wr(CR, EN | M_RD);
    wr(AR, 0x20u);
    before = g_s;
    CHECK(mmio_bus_peek(&g_bus, BASE + DR, 4u, b) == MMIO_PEEK_OK);
    CHECK(b[0] == pattern(0x20u) && b[3] == pattern(0x23u));
    CHECK(mmio_bus_peek(&g_bus, BASE + SR, 2u, b) == MMIO_PEEK_OK);
    CHECK(b[0] == (BUSY | TCF | FTF) && b[1] == 8u);
    mmio_set_peek_mode(MM_TRUE);
    v = rd(DR);
    mmio_set_peek_mode(MM_FALSE);
    CHECK(v == expect_bytes(0x20u, 4u));
    CHECK(mmio_bus_peek(&g_bus, WINDOW, 1u, b) == MMIO_PEEK_UNSUPPORTED);
    CHECK(memcmp(&before, &g_s, sizeof(before)) == 0 && g_ntx == 1u);

    mm_setup(&g_h563, 0u, SIZE_64K, C_IAD, C_IAD | DQSE);
    mmio_bus_enable_step_hooks(&g_bus);
    CHECK(win_wr(0x10u, 1u, 0x42u));
    before = g_s;
    v = g_acquires;
    CHECK(mmio_bus_peek(&g_bus, WINDOW + 0x10u, 4u, b) == MMIO_PEEK_OK);
    CHECK(b[0] == 0x42u && b[1] == pattern(0x11u) && b[3] == pattern(0x13u));
    CHECK(mmio_bus_peek(&g_bus, WINDOW + 0x10000u, 1u, b) == MMIO_PEEK_UNSUPPORTED);
    CHECK(memcmp(&before, &g_s, sizeof(before)) == 0);
    CHECK(g_ntx == 1u && g_acquires == v && g_window_calls == 1u && !g_log[0].ended);
    return MM_TRUE;
}

static mm_u8 g_snap[4096];

static mm_u32 snap_save(void)
{
    struct mm_snapshot_writer w;
    mm_snapshot_writer_init(&w, g_snap, (mm_u32)sizeof(g_snap));
    return mmio_bus_save(&g_bus, &w) ? mm_snapshot_bytes_used(&w) : 0u;
}

static mm_bool snap_load(mm_u32 len)
{
    struct mm_snapshot_reader r;
    mm_snapshot_reader_init(&r, g_snap, len);
    return mmio_bus_load(&g_bus, &r);
}

static mm_bool snap_rejected(mm_u32 len)
{
    struct stm32_octospi_state before = g_s;
    return len != 0u && !snap_load(len) && memcmp(&before, &g_s, sizeof(before)) == 0;
}

static mm_bool test_snapshot(void)
{
    struct stm32_octospi_state good;
    mm_u32 len;
    mm_u32 i;

    /* Indirect read half way. */
    setup(&g_h563);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 63u);
    wr(CR, EN | M_RD);
    wr(AR, 0x700u);
    CHECK(rd(DR) == expect_bytes(0x700u, 4u));
    len = snap_save();
    CHECK(len != 0u);
    for (i = 4u; i < 64u; i += 4u) {
        CHECK(rd(DR) == expect_bytes(0x700u + i, 4u));
    }
    wr(CR, EN);
    CHECK(snap_load(len));
    CHECK(rd(CR) == (EN | M_RD) && rd(SR) == ((32u << 8) | BUSY | FTF));
    for (i = 4u; i < 64u; i += 4u) {
        CHECK(rd(DR) == expect_bytes(0x700u + i, 4u));
    }
    CHECK(rd(SR) == TCF && g_ntx == 2u && g_log[1].cmd.addr == 0x724u);

    /* Load while an indirect write is open: its transaction is closed. */
    wr(FCR, TCF);
    wr(CR, EN);
    wr(AR, 0x800u);
    wr(DR, 0x04030201u);
    CHECK(g_ntx == 3u && !g_log[2].ended);
    CHECK(snap_load(len));
    CHECK(g_log[2].ended && rd(DR) == expect_bytes(0x704u, 4u));
    wr(CR, EN | M_RD | ABORT);
    wr(CR, EN);
    wr(FCR, TCF);

    /* Load while a memory-mapped write is open; the saved one reopens at the next store. */
    wr(WCCR, C_IAD | DQSE);
    wr(CR, EN | M_MM);
    CHECK(win_wr(0x900u, 4u, 1u));
    len = snap_save();
    CHECK(len != 0u);
    i = g_ntx;
    CHECK(!g_log[i - 1u].ended && snap_load(len) && g_log[i - 1u].ended);
    CHECK(rd(SR) == BUSY);
    CHECK(win_wr(0x904u, 4u, 2u));
    CHECK(g_ntx == i + 1u && g_log[i].cmd.addr == 0x904u);

    /* Invalid contents change nothing. */
    good = g_s;
    g_s.fifo_count = STM32_OCTOSPI_FIFO + 1u;
    len = snap_save();
    g_s = good;
    CHECK(snap_rejected(len));
    g_s.dma_busy = MM_TRUE;
    len = snap_save();
    g_s = good;
    CHECK(snap_rejected(len));
    g_s.open = (enum stm32_octospi_open)7;
    len = snap_save();
    g_s = good;
    CHECK(snap_rejected(len));
    return MM_TRUE;
}

static mm_bool test_reset_and_init(void)
{
    setup(&g_h563);
    stm32_octospi_reset(&g_s);
    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 7u);
    advance(5u);
    wr(DR, 0u);
    CHECK(!g_log[0].ended);
    stm32_octospi_reset(&g_s);
    CHECK(g_log[0].ended && rd(SR) == 0u && rd(CCR) == 0u && g_s.now == 5u);

    wr(DCR1, SIZE_64K);
    wr(CR, EN);
    wr(CCR, C_IAD);
    wr(DLR, 7u);
    wr(DR, 0u);
    CHECK(g_ntx == 2u && !g_log[1].ended);
    stm32_octospi_init(&g_s, &g_h563, 0, &g_nvic, MM_TRUE);
    CHECK(g_log[1].ended && rd(SR) == 0u && rd(CR) == 0u);
    return MM_TRUE;
}

struct test {
    const char *name;
    mm_bool (*fn)(void);
};

static const struct test g_tests[] = {
    { "registers", test_registers },
    { "access", test_access },
    { "triggers", test_triggers },
    { "command_fields", test_command_fields },
    { "octal_dtr_odd", test_octal_dtr_odd },
    { "chip_select", test_chip_select },
    { "release", test_release },
    { "indirect_read", test_indirect_read },
    { "indirect_write", test_indirect_write },
    { "transfer_error", test_transfer_error },
    { "polling", test_polling },
    { "poll_events", test_poll_events },
    { "memory_mapped", test_memory_mapped },
    { "timeout", test_timeout },
    { "csbound", test_csbound },
    { "refusals", test_refusals },
    { "abort", test_abort },
    { "free_running_clock", test_free_running_clock },
    { "irq", test_irq },
    { "dma", test_dma },
    { "peek", test_peek },
    { "snapshot", test_snapshot },
    { "reset_and_init", test_reset_and_init }
};

int main(void)
{
    const size_t count = sizeof(g_tests) / sizeof(g_tests[0]);
    int failures = 0;
    size_t i;

    for (i = 0; i < count; ++i) {
        mm_bool ok;

        g_errors = 0u;
        ok = g_tests[i].fn();
        stm32_octospi_reset(&g_s);
        if (g_errors != 0u || g_fake[0].active || g_fake[1].active) {
            printf("  device or bus errors: %lu\n", (unsigned long)g_errors);
            ok = MM_FALSE;
        }
        if (!ok) {
            printf("FAIL: %s\n", g_tests[i].name);
            failures++;
        }
    }
    return failures == 0 ? 0 : 1;
}
