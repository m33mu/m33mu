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


#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32_octospi.h"

#define OSPI_CR     0x000u
#define OSPI_DCR1   0x008u
#define OSPI_DCR2   0x00Cu
#define OSPI_DCR3   0x010u
#define OSPI_DCR4   0x014u
#define OSPI_SR     0x020u
#define OSPI_FCR    0x024u
#define OSPI_DLR    0x040u
#define OSPI_AR     0x048u
#define OSPI_DR     0x050u
#define OSPI_PSMKR  0x080u
#define OSPI_PSMAR  0x088u
#define OSPI_PIR    0x090u
#define OSPI_CCR    0x100u
#define OSPI_TCR    0x108u
#define OSPI_IR     0x110u
#define OSPI_ABR    0x120u
#define OSPI_LPTR   0x130u
#define OSPI_WPCCR  0x140u
#define OSPI_WPTCR  0x148u
#define OSPI_WPIR   0x150u
#define OSPI_WPABR  0x160u
#define OSPI_WCCR   0x180u
#define OSPI_WTCR   0x188u
#define OSPI_WIR    0x190u
#define OSPI_WABR   0x1A0u
#define OSPI_HLCR   0x200u

#define CR_EN       (1u << 0)
#define CR_ABORT    (1u << 1)
#define CR_DMAEN    (1u << 2)
#define CR_TCEN     (1u << 3)
#define CR_DMM      (1u << 6)
#define CR_FTHRES(v) (((v) >> 8) & 0x1Fu)
#define CR_IE(v)    (((v) >> 16) & 0x1Fu) /* same order as SR bits 4:0 */
#define CR_APMS     (1u << 22)
#define CR_PMM      (1u << 23)
#define CR_CSSEL    (1u << 24)
#define CR_FMODE(v) (((v) >> 28) & 3u)

#define FMODE_WRITE 0u
#define FMODE_READ  1u
#define FMODE_POLL  2u
#define FMODE_MM    3u

#define SR_TEF      (1u << 0)
#define SR_TCF      (1u << 1)
#define SR_FTF      (1u << 2)
#define SR_SMF      (1u << 3)
#define SR_TOF      (1u << 4)
#define SR_BUSY     (1u << 5)
#define SR_LATCHED  (SR_TEF | SR_TCF | SR_SMF | SR_TOF)
#define SR_IRQ      0x1Fu

#define DCR1_FRCK       (1u << 1)
#define DCR1_DEVSIZE(v) (((v) >> 16) & 0x1Fu)
#define DCR1_EXTENDMEM  (1u << 21)
#define DCR1_MTYP(v)    (((v) >> 24) & 7u)

#define CCR_IMODE(v)  ((v) & 7u)
#define CCR_ISIZE(v)  (((v) >> 4) & 3u)
#define CCR_ADMODE(v) (((v) >> 8) & 7u)
#define CCR_ADSIZE(v) (((v) >> 12) & 3u)
#define CCR_ABMODE(v) (((v) >> 16) & 7u)
#define CCR_ABSIZE(v) (((v) >> 20) & 3u)
#define CCR_DMODE(v)  (((v) >> 24) & 7u)
#define CCR_DDTR      (1u << 27)
#define CCR_DQSE      (1u << 29)
#define CCR_MODES     0x07070707u
#define DMODE_8       4u

#define WARN_DMM      (1u << 0)
#define WARN_HYPERBUS (1u << 1)
#define WARN_ODD      (1u << 2)
#define WARN_DQSE     (1u << 3)
#define WARN_DMA      (1u << 4)

#define POLL_FRAME    16u
#define TIMEOUT_SLACK 64u
#define DMA_PASS_MAX  1024u

#define SNAP_FIRST offsetof(struct stm32_octospi_state, regs)
#define SNAP_LEN   (offsetof(struct stm32_octospi_state, warned) - SNAP_FIRST)

struct ospi_trace {
    struct mm_octospi_cmd cmd;
    mm_u64 bytes;
};

static struct ospi_trace g_trace[MM_OCTOSPI_PORTS];

static mm_bool trace_enabled(void)
{
    static int on = -1;
    if (on < 0) {
        const char *v = getenv("M33MU_OCTOSPI_TRACE");
        on = (v != 0 && v[0] != '\0' && v[0] != '0') ? 1 : 0;
    }
    return on != 0;
}

static void warn_once(struct stm32_octospi_state *s, mm_u32 bit, const char *msg)
{
    if ((s->warned & bit) != 0u) {
        return;
    }
    s->warned |= bit;
    fprintf(stderr, "[%s] warning: %s\n", s->soc->name, msg);
}

static mm_u32 lane_mask(mm_u32 size_bytes)
{
    return (size_bytes >= 4u) ? 0xFFFFFFFFu : ((1u << (size_bytes * 8u)) - 1u);
}

static mm_u32 reg(const struct stm32_octospi_state *s, mm_u32 off)
{
    return s->regs[off / 4u];
}

static mm_u32 fmode(const struct stm32_octospi_state *s)
{
    return CR_FMODE(reg(s, OSPI_CR));
}

static mm_bool enabled(const struct stm32_octospi_state *s)
{
    return (reg(s, OSPI_CR) & CR_EN) != 0u;
}

static mm_bool is_busy(const struct stm32_octospi_state *s)
{
    return s->open == STM32_OCTOSPI_INDIRECT || s->fifo_count != 0u || s->polling || s->mm_busy ||
           s->frck_busy;
}

static mm_bool bytes_left(const struct stm32_octospi_state *s)
{
    return s->endless || s->remaining != 0u;
}

static mm_bool ftf(const struct stm32_octospi_state *s)
{
    if (!enabled(s)) {
        return MM_FALSE;
    }
    switch (fmode(s)) {
    case FMODE_WRITE:
        return MM_TRUE;
    case FMODE_READ:
        return s->fifo_count > CR_FTHRES(reg(s, OSPI_CR)) ||
               (!bytes_left(s) && s->fifo_count != 0u);
    case FMODE_POLL:
        return (s->flags & SR_FTF) != 0u;
    default:
        return MM_FALSE;
    }
}

static mm_u32 status(const struct stm32_octospi_state *s)
{
    return (s->fifo_count << 8) | (is_busy(s) ? SR_BUSY : 0u) | (s->flags & SR_LATCHED) |
           (ftf(s) ? SR_FTF : 0u);
}

/* DMM forces AR bit 0 to 0 and DLR bit 0 to 1. */
static mm_u32 reg_value(const struct stm32_octospi_state *s, mm_u32 off)
{
    mm_bool dmm = (reg(s, OSPI_CR) & CR_DMM) != 0u;

    if (off >= STM32_OCTOSPI_REGS * 4u) {
        return 0u;
    }
    switch (off) {
    case OSPI_SR:
        return status(s);
    case OSPI_AR:
        return dmm ? (reg(s, off) & ~1u) : reg(s, off);
    case OSPI_DLR:
        return dmm ? (reg(s, off) | 1u) : reg(s, off);
    default:
        return reg(s, off);
    }
}

static mm_u32 reg_mask(const struct stm32_octospi_state *s, mm_u32 off)
{
    switch (off) {
    case OSPI_DCR1:
        return s->soc->dcr1_mask;
    case OSPI_DCR2:
        return 0x000700FFu;
    case OSPI_DCR3:
        return s->soc->dcr3_mask;
    case OSPI_CCR:
    case OSPI_WPCCR:
    case OSPI_WCCR:
        return 0x2F3F3F3Fu;
    case OSPI_TCR:
    case OSPI_WPTCR:
        return 0x5000001Fu;
    case OSPI_WTCR:
        return 0x0000001Fu;
    case OSPI_PIR:
    case OSPI_LPTR:
        return 0x0000FFFFu;
    case OSPI_HLCR:
        return 0x00FFFF03u;
    case OSPI_DCR4:
    case OSPI_DLR:
    case OSPI_AR:
    case OSPI_PSMKR:
    case OSPI_PSMAR:
    case OSPI_IR:
    case OSPI_WPIR:
    case OSPI_WIR:
    case OSPI_ABR:
    case OSPI_WPABR:
    case OSPI_WABR:
        return 0xFFFFFFFFu;
    default:
        return 0u;
    }
}

/* Level line, held while its handler is active (same as adc_irq_eval). */
static void irq_eval(struct stm32_octospi_state *s)
{
    mm_u32 line;

    s->irq_held = MM_FALSE;
    if (s->nvic == 0 || s->soc->irq < 0 || s->soc->irq >= MM_MAX_IRQ) {
        return;
    }
    if ((status(s) & CR_IE(reg(s, OSPI_CR)) & SR_IRQ) == 0u) {
        return;
    }
    line = (mm_u32)s->soc->irq;
    if (mm_nvic_is_active(s->nvic, line)) {
        s->irq_held = MM_TRUE;
    } else if (!mm_nvic_is_pending(s->nvic, line)) {
        mm_nvic_set_pending(s->nvic, line, MM_TRUE);
    }
}

static mm_u32 mode_lines(mm_u32 mode)
{
    static const mm_u8 lines[8] = { 0u, 1u, 2u, 4u, 8u, 0u, 0u, 0u };
    return lines[mode & 7u];
}

static void build_cmd(const struct stm32_octospi_state *s, enum stm32_octospi_open kind,
                      mm_u32 addr, struct mm_octospi_cmd *cmd)
{
    mm_bool wr = kind == STM32_OCTOSPI_MM_WRITE;
    mm_u32 ccr = reg(s, wr ? OSPI_WCCR : OSPI_CCR);

    memset(cmd, 0, sizeof(*cmd));
    cmd->instr_lines = (mm_u8)mode_lines(CCR_IMODE(ccr));
    cmd->addr_lines = (mm_u8)mode_lines(CCR_ADMODE(ccr));
    cmd->alt_lines = (mm_u8)mode_lines(CCR_ABMODE(ccr));
    cmd->data_lines = (mm_u8)mode_lines(CCR_DMODE(ccr));
    if (cmd->instr_lines != 0u) {
        cmd->instr_bytes = (mm_u8)(CCR_ISIZE(ccr) + 1u);
        cmd->instr = reg(s, wr ? OSPI_WIR : OSPI_IR) & lane_mask(cmd->instr_bytes);
    }
    if (cmd->addr_lines != 0u) {
        cmd->addr_bytes = (mm_u8)(CCR_ADSIZE(ccr) + 1u);
        cmd->addr = addr & lane_mask(cmd->addr_bytes);
    }
    if (cmd->alt_lines != 0u) {
        cmd->alt_bytes = (mm_u8)(CCR_ABSIZE(ccr) + 1u);
        cmd->alt = reg(s, wr ? OSPI_WABR : OSPI_ABR) & lane_mask(cmd->alt_bytes);
    }
    cmd->dummy = (mm_u8)(reg(s, wr ? OSPI_WTCR : OSPI_TCR) & 0x1Fu);
    cmd->data_dtr = (ccr & CCR_DDTR) != 0u;
}

static mm_u32 chip_select(const struct stm32_octospi_state *s, mm_u32 ccr, mm_u32 addr)
{
    mm_u32 dcr1 = reg(s, OSPI_DCR1);

    if ((dcr1 & DCR1_EXTENDMEM) != 0u) {
        return (CCR_ADMODE(ccr) != 0u && addr >= (1u << DCR1_DEVSIZE(dcr1))) ? 1u : 0u;
    }
    return (reg(s, OSPI_CR) & CR_CSSEL) != 0u ? 1u : 0u;
}

static mm_bool is_hyperbus(const struct stm32_octospi_state *s)
{
    mm_u32 mtyp = DCR1_MTYP(reg(s, OSPI_DCR1));
    return mtyp == 4u || mtyp == 5u;
}

static const struct mm_octospi_dev *find_device(const struct stm32_octospi_state *s, mm_u32 ncs)
{
    if ((reg(s, OSPI_CR) & CR_DMM) != 0u || is_hyperbus(s)) {
        return 0;
    }
    return s->soc->device(s->soc->index, ncs);
}

static void tx_begin(struct stm32_octospi_state *s, enum stm32_octospi_open kind)
{
    struct mm_octospi_cmd cmd;
    mm_u32 ccr = reg(s, kind == STM32_OCTOSPI_MM_WRITE ? OSPI_WCCR : OSPI_CCR);
    mm_u32 ncs = chip_select(s, ccr, s->cur_addr);

    if ((reg(s, OSPI_CR) & CR_DMM) != 0u) {
        warn_once(s, WARN_DMM, "dual-memory mode is not modelled, no device answers");
    }
    if (is_hyperbus(s)) {
        warn_once(s, WARN_HYPERBUS, "HyperBus is not modelled, no device answers");
    }
    build_cmd(s, kind, s->cur_addr, &cmd);
    if (s->soc->acquire != 0) {
        s->soc->acquire(s->soc->index, ncs);
    }
    s->dev = find_device(s, ncs);
    if (s->dev != 0) {
        s->dev->ops->begin(s->dev->ctx, &cmd);
    }
    if (s->soc->index < MM_OCTOSPI_PORTS) {
        g_trace[s->soc->index].cmd = cmd;
        g_trace[s->soc->index].bytes = 0u;
    }
}

static void tx_end(struct stm32_octospi_state *s)
{
    if (s->dev != 0) {
        s->dev->ops->end(s->dev->ctx);
        s->dev = 0;
    }
    if (trace_enabled() && s->soc->index < MM_OCTOSPI_PORTS) {
        const struct ospi_trace *t = &g_trace[s->soc->index];
        fprintf(stderr, "[%s] op %02lx addr %08lx lines %u-%u-%u bytes %llu\n", s->soc->name,
                (unsigned long)t->cmd.instr, (unsigned long)t->cmd.addr,
                (unsigned)t->cmd.instr_lines, (unsigned)t->cmd.addr_lines,
                (unsigned)t->cmd.data_lines, (unsigned long long)t->bytes);
    }
}

static void count_byte(const struct stm32_octospi_state *s)
{
    if (s->soc->index < MM_OCTOSPI_PORTS) {
        g_trace[s->soc->index].bytes++;
    }
}

static mm_u8 tx_read(struct stm32_octospi_state *s)
{
    count_byte(s);
    if (s->dev == 0) {
        return 0xFFu;
    }
    return s->dev->ops->read(s->dev->ctx);
}

static void tx_write(struct stm32_octospi_state *s, mm_u8 value)
{
    count_byte(s);
    if (s->dev != 0) {
        s->dev->ops->write(s->dev->ctx, value);
    }
}

static void close_transaction(struct stm32_octospi_state *s)
{
    if (s->open != STM32_OCTOSPI_CLOSED && !s->released) {
        tx_end(s);
    }
    s->open = STM32_OCTOSPI_CLOSED;
    s->released = MM_FALSE;
}

/* CSBOUND, or the chip-select change of EXTENDMEM. */
static mm_bool at_boundary(const struct stm32_octospi_state *s, mm_u32 ccr)
{
    mm_u32 csbound = (reg(s, OSPI_DCR3) >> 16) & 0x1Fu;
    mm_u32 dcr1 = reg(s, OSPI_DCR1);

    if (CCR_ADMODE(ccr) == 0u) {
        return MM_FALSE;
    }
    if (csbound != 0u && (s->cur_addr & ((1u << csbound) - 1u)) == 0u) {
        return MM_TRUE;
    }
    return (dcr1 & DCR1_EXTENDMEM) != 0u &&
           (s->cur_addr & ((1u << DCR1_DEVSIZE(dcr1)) - 1u)) == 0u;
}

static void indirect_prepare(struct stm32_octospi_state *s)
{
    if (s->released) {
        tx_begin(s, STM32_OCTOSPI_INDIRECT);
        s->released = MM_FALSE;
    } else if (at_boundary(s, reg(s, OSPI_CCR))) {
        tx_end(s);
        tx_begin(s, STM32_OCTOSPI_INDIRECT);
    }
}

static void indirect_advance(struct stm32_octospi_state *s)
{
    s->cur_addr++;
    if (!s->endless) {
        s->remaining--;
    }
}

static void indirect_finish(struct stm32_octospi_state *s)
{
    if (s->open == STM32_OCTOSPI_INDIRECT && !bytes_left(s)) {
        close_transaction(s);
        s->flags |= SR_TCF;
    }
}

static void fifo_fill(struct stm32_octospi_state *s)
{
    if (s->open != STM32_OCTOSPI_INDIRECT) {
        return;
    }
    while (s->fifo_count < STM32_OCTOSPI_FIFO && bytes_left(s)) {
        indirect_prepare(s);
        s->fifo[s->fifo_count++] = tx_read(s);
        indirect_advance(s);
    }
    indirect_finish(s);
}

static mm_u32 fifo_peek(const struct stm32_octospi_state *s, mm_u32 count)
{
    mm_u32 v = 0u;
    mm_u32 i;
    for (i = 0; i < count && i < s->fifo_count; ++i) {
        v |= (mm_u32)s->fifo[i] << (8u * i);
    }
    return v;
}

static mm_u32 fifo_pop(struct stm32_octospi_state *s, mm_u32 count)
{
    mm_u32 v = fifo_peek(s, count);
    mm_u32 n = count < s->fifo_count ? count : s->fifo_count;

    s->fifo_count -= n;
    memmove(s->fifo, s->fifo + n, s->fifo_count);
    fifo_fill(s);
    return v;
}

static mm_u64 poll_period(const struct stm32_octospi_state *s)
{
    return ((mm_u64)reg(s, OSPI_PIR) + POLL_FRAME) * ((reg(s, OSPI_DCR2) & 0xFFu) + 1u);
}

static mm_bool poll_match(const struct stm32_octospi_state *s)
{
    mm_u32 diff = s->poll_data ^ reg(s, OSPI_PSMAR);
    mm_u32 mask = reg(s, OSPI_PSMKR);

    if ((reg(s, OSPI_CR) & CR_PMM) != 0u) {
        return (~diff & mask) != 0u;
    }
    return (diff & mask) == 0u;
}

static void poll_once(struct stm32_octospi_state *s)
{
    const struct mm_octospi_dev *dev;
    mm_u32 dl = reg_value(s, OSPI_DLR);
    mm_u32 len = 0u;
    mm_u32 i;

    if (CCR_DMODE(reg(s, OSPI_CCR)) != 0u) {
        len = (dl < 3u ? dl : 3u) + 1u;
    }
    tx_begin(s, STM32_OCTOSPI_INDIRECT);
    dev = s->dev;
    s->poll_data = 0u;
    for (i = 0; i < len; ++i) {
        s->poll_data |= (mm_u32)tx_read(s) << (8u * i);
    }
    tx_end(s);
    s->poll_saw_busy = dev != 0 && dev->ops->busy_cycles(dev->ctx) != 0u;
    s->flags |= SR_FTF;
    if (poll_match(s)) {
        s->flags |= SR_SMF;
        if ((reg(s, OSPI_CR) & CR_APMS) != 0u) {
            s->polling = MM_FALSE;
        }
    }
}

/* Runs the trigger rules; MM_TRUE when an indirect transfer with data is open. */
static mm_bool start_command(struct stm32_octospi_state *s)
{
    mm_u32 ccr = reg(s, OSPI_CCR);
    mm_u32 mode = fmode(s);
    mm_u32 ar = reg_value(s, OSPI_AR);
    mm_u32 dl = reg_value(s, OSPI_DLR);
    mm_u32 devsize = DCR1_DEVSIZE(reg(s, OSPI_DCR1));
    mm_u64 size = (mm_u64)1 << (devsize + 1u);
    mm_bool has_addr = CCR_ADMODE(ccr) != 0u;
    mm_bool endless = MM_FALSE;
    mm_u64 len;

    if (!enabled(s) || is_busy(s) || (reg(s, OSPI_DCR1) & DCR1_FRCK) != 0u || mode == FMODE_MM ||
        (ccr & CCR_MODES) == 0u) {
        return MM_FALSE;
    }
    if (CCR_DMODE(ccr) == DMODE_8 && (ccr & CCR_DDTR) != 0u &&
        (mode == FMODE_READ || (mode == FMODE_WRITE && (ccr & CCR_DQSE) == 0u))) {
        if ((has_addr && (ar & 1u) != 0u) || (dl & 1u) == 0u) {
            warn_once(s, WARN_ODD, "odd address or length in octal DTR, rounded to 16 bits");
        }
        ar &= ~1u;
        dl |= 1u;
    }
    if (has_addr && ar >= size) {
        s->flags |= SR_TEF;
        return MM_FALSE;
    }
    if (CCR_DMODE(ccr) == 0u || mode == FMODE_POLL) {
        len = 0u;
    } else if (dl == 0xFFFFFFFFu) {
        len = size - (has_addr ? ar : 0u);
        endless = devsize == 0x1Fu;
    } else {
        len = (mm_u64)dl + 1u;
    }
    if (has_addr && !endless && mode != FMODE_POLL && ar + len > size) {
        s->flags |= SR_TEF;
        return MM_FALSE;
    }
    s->cur_addr = has_addr ? ar : 0u;
    if (mode == FMODE_POLL) {
        s->polling = MM_TRUE;
        s->next_poll = s->now + poll_period(s);
        poll_once(s);
        return MM_FALSE;
    }
    if (len == 0u) {
        tx_begin(s, STM32_OCTOSPI_INDIRECT);
        tx_end(s);
        s->flags |= SR_TCF;
        return MM_FALSE;
    }
    s->remaining = len;
    s->endless = endless;
    s->open = STM32_OCTOSPI_INDIRECT;
    s->released = MM_TRUE;
    if (mode == FMODE_READ) {
        fifo_fill(s);
    }
    return MM_TRUE;
}

/* IR starts commands without address, AR the others; writes with data start on DR. */
static void address_trigger(struct stm32_octospi_state *s, mm_u32 off)
{
    mm_u32 ccr = reg(s, OSPI_CCR);

    if ((CCR_ADMODE(ccr) != 0u) != (off == OSPI_AR)) {
        return;
    }
    if (fmode(s) == FMODE_WRITE && CCR_DMODE(ccr) != 0u) {
        return;
    }
    (void)start_command(s);
}

static void dr_write(struct stm32_octospi_state *s, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 i;

    if (!enabled(s) || fmode(s) != FMODE_WRITE || CCR_DMODE(reg(s, OSPI_CCR)) == 0u) {
        return;
    }
    s->dr_count++;
    if (s->open != STM32_OCTOSPI_INDIRECT && !start_command(s)) {
        return;
    }
    for (i = 0; i < size_bytes && bytes_left(s); ++i) {
        indirect_prepare(s);
        tx_write(s, (mm_u8)(value >> (8u * i)));
        indirect_advance(s);
    }
    indirect_finish(s);
}

static mm_u32 dr_read(struct stm32_octospi_state *s, mm_u32 size_bytes)
{
    if (fmode(s) == FMODE_READ) {
        s->dr_count++;
        return fifo_pop(s, size_bytes);
    }
    if (fmode(s) == FMODE_POLL) {
        s->dr_count++;
        s->flags &= ~SR_FTF;
        return s->poll_data & lane_mask(size_bytes);
    }
    return 0u;
}

static mm_u32 dr_peek(const struct stm32_octospi_state *s, mm_u32 size_bytes)
{
    if (fmode(s) == FMODE_READ) {
        return fifo_peek(s, size_bytes);
    }
    return fmode(s) == FMODE_POLL ? (s->poll_data & lane_mask(size_bytes)) : 0u;
}

static mm_bool dma_level(const struct stm32_octospi_state *s)
{
    if (s->soc->dma_request == 0 || (reg(s, OSPI_CR) & CR_DMAEN) == 0u || !ftf(s)) {
        return MM_FALSE;
    }
    return fmode(s) == FMODE_READ ||
           (fmode(s) == FMODE_WRITE && CCR_DMODE(reg(s, OSPI_CCR)) != 0u);
}

static void service(struct stm32_octospi_state *s)
{
    mm_u32 n;

    if (s->dma_busy) {
        return;
    }
    s->dma_busy = MM_TRUE;
    s->dma_more = MM_FALSE;
    s->dma_rerun = MM_FALSE;
    for (n = 0;; ++n) {
        mm_u32 before = s->dr_count;

        if (!dma_level(s)) {
            break;
        }
        if (n == DMA_PASS_MAX) {
            s->dma_more = MM_TRUE;
            break;
        }
        if (s->soc->dma_request(s->soc->dma_line) == STM32_DMA_REQ_NONE) {
            if (s->dma_rerun) {
                s->dma_rerun = MM_FALSE;
                continue;
            }
            break;
        }
        if (s->dr_count == before) {
            warn_once(s, WARN_DMA, "DMA request served without a DR access, stopping requests");
            break;
        }
    }
    s->dma_busy = MM_FALSE;
    irq_eval(s);
}

static void stop_all(struct stm32_octospi_state *s)
{
    close_transaction(s);
    s->remaining = 0u;
    s->endless = MM_FALSE;
    s->fifo_count = 0u;
    s->polling = MM_FALSE;
    s->poll_saw_busy = MM_FALSE;
    s->mm_busy = MM_FALSE;
    s->frck_busy = MM_FALSE;
    s->flags &= ~SR_FTF;
}

static void cr_write(struct stm32_octospi_state *s, mm_u32 value)
{
    mm_u32 old = reg(s, OSPI_CR);
    mm_u32 lock = s->soc->cr_lock;
    mm_bool was_busy = is_busy(s);
    mm_u32 cr = value & s->soc->cr_mask & ~CR_ABORT;

    if (was_busy) {
        cr = (cr & ~lock) | (old & lock);
    }
    s->regs[OSPI_CR / 4u] = cr;
    if ((old & CR_EN) != 0u && (cr & CR_EN) == 0u) {
        stop_all(s);
    } else if (was_busy && (value & CR_ABORT) != 0u) {
        stop_all(s);
        s->flags |= SR_TCF;
    }
    if ((old & CR_EN) == 0u && (cr & CR_EN) != 0u && (reg(s, OSPI_DCR1) & DCR1_FRCK) != 0u) {
        s->frck_busy = MM_TRUE;
    }
    if (CR_FMODE(old) != CR_FMODE(cr)) {
        s->flags &= ~SR_FTF;
        s->poll_data = 0u;
    }
}

static void reg_write(struct stm32_octospi_state *s, mm_u32 off, mm_u32 value)
{
    mm_u32 old;

    if (off == OSPI_CR) {
        cr_write(s, value);
        return;
    }
    if (off == OSPI_FCR) {
        s->flags &= ~(value & SR_LATCHED);
        return;
    }
    if (reg_mask(s, off) == 0u || is_busy(s) || (off == OSPI_AR && fmode(s) == FMODE_MM)) {
        return;
    }
    old = reg(s, off);
    s->regs[off / 4u] = value & reg_mask(s, off);
    if (off == OSPI_DCR1 && (~old & reg(s, off) & DCR1_FRCK) != 0u && enabled(s)) {
        s->frck_busy = MM_TRUE;
    }
    if (off == OSPI_IR || off == OSPI_AR) {
        address_trigger(s, off);
    }
}

static mm_bool ospi_reg_access(const struct stm32_octospi_state *s)
{
    return s->soc->clock_enabled(s->soc->index) && s->soc->access_allowed(s->soc->index);
}

static mm_u32 reg_lanes(const struct stm32_octospi_state *s, mm_u32 offset, mm_u32 size_bytes)
{
    mm_u32 byte = offset & 3u;
    return (reg_value(s, offset & ~3u) >> (8u * byte)) & lane_mask(size_bytes);
}

static mm_bool ospi_peek_value(const struct stm32_octospi_state *s, mm_u32 offset,
                               mm_u32 size_bytes, mm_u32 *value_out)
{
    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    *value_out = 0u;
    if ((offset & 3u) + size_bytes > 4u || !s->soc->clock_enabled(s->soc->index)) {
        return MM_TRUE;
    }
    if ((offset & ~3u) == OSPI_DR) {
        *value_out = offset == OSPI_DR ? dr_peek(s, size_bytes) : 0u;
    } else {
        *value_out = reg_lanes(s, offset, size_bytes);
    }
    return MM_TRUE;
}

static mm_bool ospi_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    struct stm32_octospi_state *s = (struct stm32_octospi_state *)opaque;

    if (mmio_peek_mode()) {
        return ospi_peek_value(s, offset, size_bytes, value_out);
    }
    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    *value_out = 0u;
    if ((offset & 3u) + size_bytes > 4u || !ospi_reg_access(s)) {
        return MM_TRUE;
    }
    if ((offset & ~3u) != OSPI_DR) {
        *value_out = reg_lanes(s, offset, size_bytes);
    } else if (offset == OSPI_DR) {
        *value_out = dr_read(s, size_bytes);
        service(s);
    }
    return MM_TRUE;
}

static mm_bool ospi_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    struct stm32_octospi_state *s = (struct stm32_octospi_state *)opaque;
    mm_u32 off = offset & ~3u;
    mm_u32 shift = 8u * (offset & 3u);
    mm_u32 mask;

    if (size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if ((offset & 3u) + size_bytes > 4u || off >= STM32_OCTOSPI_REGS * 4u || !ospi_reg_access(s)) {
        return MM_TRUE;
    }
    if (off == OSPI_DR) {
        if (offset == OSPI_DR) {
            dr_write(s, size_bytes, value);
        }
    } else {
        mask = lane_mask(size_bytes) << shift;
        reg_write(s, off, (reg(s, off) & ~mask) | ((value << shift) & mask));
    }
    service(s);
    return MM_TRUE;
}

static void store_bytes(void *dst, mm_u32 value, mm_u32 size_bytes)
{
    mm_u8 *d = (mm_u8 *)dst;
    mm_u32 i;
    for (i = 0; i < size_bytes; ++i) {
        d[i] = (mm_u8)(value >> (8u * i));
    }
}

static mmio_peek_result_t ospi_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    mm_u32 v = 0u;

    if (dst == 0 ||
        !ospi_peek_value((const struct stm32_octospi_state *)opaque, offset, size_bytes, &v)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    store_bytes(dst, v, size_bytes);
    return MMIO_PEEK_OK;
}

static mm_bool window_refused(const struct stm32_octospi_state *s, mm_u32 offset,
                              mm_u32 size_bytes, mm_bool wr)
{
    mm_u32 ccr = reg(s, wr ? OSPI_WCCR : OSPI_CCR);
    mm_u32 dcr1 = reg(s, OSPI_DCR1);
    mm_bool dmm = (reg(s, OSPI_CR) & CR_DMM) != 0u;
    mm_bool hyper = is_hyperbus(s);
    mm_bool octal = CCR_DMODE(ccr) == DMODE_8;
    mm_u64 limit = (mm_u64)1 << (DCR1_DEVSIZE(dcr1) + 1u);

    if (limit > STM32_OCTOSPI_WINDOW) {
        limit = STM32_OCTOSPI_WINDOW;
    }
    if (size_bytes == 0u || size_bytes > 4u || !s->soc->clock_enabled(s->soc->index) ||
        !enabled(s) || (dcr1 & DCR1_FRCK) != 0u || fmode(s) != FMODE_MM) {
        return MM_TRUE;
    }
    if ((mm_u64)offset + size_bytes > limit || (CCR_DMODE(ccr) == 0u && !hyper) ||
        (dmm && octal)) {
        return MM_TRUE;
    }
    if (!wr) {
        return MM_FALSE;
    }
    if ((ccr & CCR_DQSE) == 0u && ((octal && (ccr & CCR_DDTR) != 0u) || dmm || hyper)) {
        return MM_TRUE;
    }
    return dmm && (offset & 1u) != 0u;
}

/* Moves size_bytes at offset; returns the bytes read. */
static mm_u32 window_move(struct stm32_octospi_state *s, enum stm32_octospi_open want,
                          mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 ccr = reg(s, want == STM32_OCTOSPI_MM_WRITE ? OSPI_WCCR : OSPI_CCR);
    mm_bool fresh = MM_FALSE;
    mm_u32 v = 0u;
    mm_u32 i;

    if (s->open != want || s->cur_addr != offset) {
        close_transaction(s);
        s->cur_addr = offset;
        tx_begin(s, want);
        s->open = want;
        fresh = MM_TRUE;
    }
    for (i = 0; i < size_bytes; ++i) {
        if (!fresh && at_boundary(s, ccr)) {
            tx_end(s);
            tx_begin(s, want);
        }
        fresh = MM_FALSE;
        if (want == STM32_OCTOSPI_MM_WRITE) {
            tx_write(s, (mm_u8)(value >> (8u * i)));
        } else {
            v |= (mm_u32)tx_read(s) << (8u * i);
        }
        s->cur_addr++;
    }
    s->mm_busy = MM_TRUE;
    s->to_deadline = s->now +
                     (mm_u64)reg(s, OSPI_LPTR) * ((reg(s, OSPI_DCR2) & 0xFFu) + 1u) + TIMEOUT_SLACK;
    irq_eval(s);
    return v;
}

static mm_bool window_peek_value(const struct stm32_octospi_state *s, mm_u32 offset,
                                 mm_u32 size_bytes, mm_u32 *value_out)
{
    mm_u32 ccr = reg(s, OSPI_CCR);
    mm_u32 v = 0u;
    mm_u32 i;

    if (value_out == 0 || window_refused(s, offset, size_bytes, MM_FALSE)) {
        return MM_FALSE;
    }
    for (i = 0; i < size_bytes; ++i) {
        mm_u32 addr = offset + i;
        const struct mm_octospi_dev *dev = find_device(s, chip_select(s, ccr, addr));
        mm_u8 b = 0xFFu;

        if (CCR_ADMODE(ccr) != 0u) {
            addr &= lane_mask(CCR_ADSIZE(ccr) + 1u);
        }
        if (dev != 0) {
            b = dev->ops->peek(dev->ctx, addr);
        }
        v |= (mm_u32)b << (8u * i);
    }
    *value_out = v;
    return MM_TRUE;
}

static mm_bool window_blocked(const struct stm32_octospi_state *s, mm_u32 offset,
                              mm_u32 size_bytes)
{
    return s->soc->window_allowed != 0 &&
           !s->soc->window_allowed(s->soc->index, offset, size_bytes);
}

static mm_bool window_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    struct stm32_octospi_state *s = (struct stm32_octospi_state *)opaque;

    if (mmio_peek_mode()) {
        return window_peek_value(s, offset, size_bytes, value_out);
    }
    if (value_out != 0 && window_blocked(s, offset, size_bytes)) {
        *value_out = 0u;
        return MM_TRUE;
    }
    if (value_out == 0 || window_refused(s, offset, size_bytes, MM_FALSE)) {
        return MM_FALSE;
    }
    *value_out = window_move(s, STM32_OCTOSPI_MM_READ, offset, size_bytes, 0u);
    return MM_TRUE;
}

static mm_bool window_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    struct stm32_octospi_state *s = (struct stm32_octospi_state *)opaque;

    if (window_blocked(s, offset, size_bytes)) {
        return MM_TRUE;
    }
    if (window_refused(s, offset, size_bytes, MM_TRUE)) {
        return MM_FALSE;
    }
    if ((reg(s, OSPI_WCCR) & CCR_DQSE) == 0u) {
        warn_once(s, WARN_DQSE,
                  "memory-mapped write with WCCR.DQSE = 0 fails on hardware (ES0565 2.5.1)");
    }
    (void)window_move(s, STM32_OCTOSPI_MM_WRITE, offset, size_bytes, value);
    return MM_TRUE;
}

static mmio_peek_result_t window_peek(void *opaque, mm_u32 offset, mm_u32 size_bytes, void *dst)
{
    mm_u32 v = 0u;

    if (dst == 0 ||
        !window_peek_value((const struct stm32_octospi_state *)opaque, offset, size_bytes, &v)) {
        return MMIO_PEEK_UNSUPPORTED;
    }
    store_bytes(dst, v, size_bytes);
    return MMIO_PEEK_OK;
}

/* Raw copy from regs to irq_held: bump the region version when the state changes. */
static mm_bool ospi_save(void *opaque, struct mm_snapshot_writer *w)
{
    if (opaque == 0 || w == 0) {
        return MM_FALSE;
    }
    return mm_snapshot_write(w, (const mm_u8 *)opaque + SNAP_FIRST, (mm_u32)SNAP_LEN);
}

static mm_bool ospi_load(void *opaque, struct mm_snapshot_reader *r)
{
    struct stm32_octospi_state *s = (struct stm32_octospi_state *)opaque;
    struct stm32_octospi_state snap;

    if (s == 0 || r == 0 || r->size - r->offset != (mm_u32)SNAP_LEN) {
        return MM_FALSE;
    }
    memset(&snap, 0, sizeof(snap));
    if (!mm_snapshot_read(r, (mm_u8 *)&snap + SNAP_FIRST, (mm_u32)SNAP_LEN)) {
        return MM_FALSE;
    }
    if (snap.fifo_count > STM32_OCTOSPI_FIFO || snap.dma_busy ||
        (mm_u32)snap.open > (mm_u32)STM32_OCTOSPI_MM_WRITE) {
        return MM_FALSE;
    }
    close_transaction(s);
    memcpy((mm_u8 *)s + SNAP_FIRST, (const mm_u8 *)&snap + SNAP_FIRST, SNAP_LEN);
    if (s->open != STM32_OCTOSPI_INDIRECT) {
        s->open = STM32_OCTOSPI_CLOSED;
    }
    s->released = s->open == STM32_OCTOSPI_INDIRECT;
    return MM_TRUE;
}

void stm32_octospi_release(struct stm32_octospi_state *s)
{
    if (s == 0 || s->open == STM32_OCTOSPI_CLOSED || s->released) {
        return;
    }
    if (s->open == STM32_OCTOSPI_INDIRECT) {
        tx_end(s);
        s->released = MM_TRUE;
    } else {
        close_transaction(s);
    }
}

void stm32_octospi_dma_ready(struct stm32_octospi_state *s)
{
    if (s == 0 || s->soc == 0) {
        return;
    }
    if (s->dma_busy) {
        s->dma_rerun = MM_TRUE;
    } else {
        service(s);
    }
}

static mm_bool timeout_armed(const struct stm32_octospi_state *s)
{
    return (s->open == STM32_OCTOSPI_MM_READ || s->open == STM32_OCTOSPI_MM_WRITE) &&
           (reg(s, OSPI_CR) & CR_TCEN) != 0u;
}

void stm32_octospi_tick(struct stm32_octospi_state *s, mm_u64 cycles)
{
    mm_bool changed = MM_FALSE;

    if (s == 0 || s->soc == 0) {
        return;
    }
    s->now += cycles;
    if (s->polling && s->now >= s->next_poll) {
        mm_u64 period = poll_period(s);
        s->next_poll += ((s->now - s->next_poll) / period + 1u) * period;
        poll_once(s);
        changed = MM_TRUE;
    }
    if (timeout_armed(s) && s->now >= s->to_deadline) {
        close_transaction(s);
        s->flags |= SR_TOF;
        changed = MM_TRUE;
    }
    if (s->dma_more) {
        service(s);
    }
    if (changed || s->irq_held) {
        irq_eval(s);
    }
}

static mm_u64 earlier(mm_u64 a, mm_u64 b)
{
    return a < b ? a : b;
}

static mm_u64 cycles_to(const struct stm32_octospi_state *s, mm_u64 when)
{
    return when > s->now ? when - s->now : 1u;
}

/* First poll at or after the end of the device's busy time. */
static mm_u64 cycles_to_ready_poll(const struct stm32_octospi_state *s)
{
    mm_u32 ncs = chip_select(s, reg(s, OSPI_CCR), s->cur_addr);
    const struct mm_octospi_dev *dev = find_device(s, ncs);
    mm_u64 period = poll_period(s);
    mm_u64 ready = s->now + (dev != 0 ? dev->ops->busy_cycles(dev->ctx) : 0u);
    mm_u64 when = s->next_poll;

    if (ready > when) {
        when += (ready - when + period - 1u) / period * period;
    }
    return cycles_to(s, when);
}

mm_u64 stm32_octospi_cycles_until_event(const struct stm32_octospi_state *s)
{
    mm_u64 best = STM32_OCTOSPI_NO_EVENT;
    mm_u32 ie;

    if (s == 0 || s->soc == 0) {
        return best;
    }
    if (s->dma_more) {
        best = 1u;
    }
    if (timeout_armed(s)) {
        best = earlier(best, cycles_to(s, s->to_deadline));
    }
    if (s->polling) {
        ie = CR_IE(reg(s, OSPI_CR));
        if (((ie & SR_FTF) != 0u && (s->flags & SR_FTF) == 0u) ||
            ((ie & SR_SMF) != 0u && (s->flags & SR_SMF) == 0u && poll_match(s))) {
            best = earlier(best, cycles_to(s, s->next_poll));
        }
        if (s->poll_saw_busy) {
            best = earlier(best, cycles_to_ready_poll(s));
        }
    }
    return best;
}

void stm32_octospi_reset(struct stm32_octospi_state *s)
{
    const struct stm32_octospi_soc *soc;
    struct mm_nvic *nvic;
    mm_u64 now;
    mm_u32 warned;

    if (s == 0) {
        return;
    }
    close_transaction(s);
    soc = s->soc;
    nvic = s->nvic;
    now = s->now;
    warned = s->warned;
    memset(s, 0, sizeof(*s));
    s->soc = soc;
    s->nvic = nvic;
    s->now = now;
    s->warned = warned;
}

void stm32_octospi_init(struct stm32_octospi_state *s, const struct stm32_octospi_soc *soc,
                        struct mmio_bus *bus, struct mm_nvic *nvic, mm_bool map_window)
{
    struct mmio_region r;

    if (s == 0 || soc == 0) {
        return;
    }
    if (s->soc != 0) {
        stm32_octospi_reset(s);
    }
    memset(s, 0, sizeof(*s));
    s->soc = soc;
    s->nvic = nvic;
    if (bus == 0) {
        return;
    }
    memset(&r, 0, sizeof(r));
    r.magic = MMIO_REGION_MAGIC;
    r.flags = MMIO_REGION_F_EXT;
    r.base = soc->base;
    r.size = 0x400u;
    r.opaque = s;
    r.read = ospi_read;
    r.write = ospi_write;
    r.peek = ospi_peek;
    r.name = soc->name;
    r.version = 1u;
    r.save = ospi_save;
    r.load = ospi_load;
    (void)mmio_bus_register_region(bus, &r);
    r.base = soc->base + 0x10000000u;
    r.name = 0;
    r.save = 0;
    r.load = 0;
    (void)mmio_bus_register_region(bus, &r);
    if (map_window) {
        r.base = soc->window;
        r.size = STM32_OCTOSPI_WINDOW;
        r.read = window_read;
        r.write = window_write;
        r.peek = window_peek;
        (void)mmio_bus_register_region(bus, &r);
    }
}
