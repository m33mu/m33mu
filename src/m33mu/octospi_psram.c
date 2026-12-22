/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m33mu/octospi_dev.h"
#include "octospi_dev_priv.h"

#define PSRAM_MB (1024u * 1024u)
#define PSRAM_MR_COUNT 9u

#define PSRAM_SPI 0x1u
#define PSRAM_QPI 0x2u

enum psram_fn {
    PSRAM_NONE = 0,
    PSRAM_READ,
    PSRAM_WRITE,
    PSRAM_ENTER_QPI,
    PSRAM_EXIT_QPI,
    PSRAM_RESET_ENABLE,
    PSRAM_RESET,
    PSRAM_WRAP,
    PSRAM_ID,
    PSRAM_MR_READ,
    PSRAM_MR_WRITE
};

struct psram_op {
    mm_u8 code;
    enum psram_fn fn;
    mm_u8 modes;
    mm_u8 addr_lines;   /* in SPI mode; QPI uses 4 for every phase */
    mm_u8 data_lines;
};

static const struct psram_op quad_ops[] = {
    { 0x03u, PSRAM_READ, PSRAM_SPI, 1u, 1u },
    { 0x0Bu, PSRAM_READ, PSRAM_SPI | PSRAM_QPI, 1u, 1u },
    { 0xEBu, PSRAM_READ, PSRAM_SPI | PSRAM_QPI, 4u, 4u },
    { 0x02u, PSRAM_WRITE, PSRAM_SPI | PSRAM_QPI, 1u, 1u },
    { 0x38u, PSRAM_WRITE, PSRAM_SPI | PSRAM_QPI, 4u, 4u },
    { 0x35u, PSRAM_ENTER_QPI, PSRAM_SPI, 0u, 0u },
    { 0xF5u, PSRAM_EXIT_QPI, PSRAM_QPI, 0u, 0u },
    { 0x66u, PSRAM_RESET_ENABLE, PSRAM_SPI | PSRAM_QPI, 0u, 0u },
    { 0x99u, PSRAM_RESET, PSRAM_SPI | PSRAM_QPI, 0u, 0u },
    { 0xC0u, PSRAM_WRAP, PSRAM_SPI | PSRAM_QPI, 0u, 0u },
    { 0x9Fu, PSRAM_ID, PSRAM_SPI, 1u, 1u }
};

struct octospi_psram {
    mm_u8 *data;
    mm_u32 size;
    int port;
    mm_bool octal;
    mm_bool qpi;
    mm_bool reset_armed;
    mm_bool warned;
    mm_u8 mr[PSRAM_MR_COUNT];
    enum psram_fn fn;       /* of the open transaction */
    mm_u32 addr;
    mm_u32 count;           /* data bytes moved so far */
};

static struct octospi_psram g_psram[MM_OCTOSPI_PORTS];

static void psram_reset_mode_regs(struct octospi_psram *p)
{
    memset(p->mr, 0, sizeof(p->mr));
    p->mr[0] = 0x09u;
    p->mr[1] = 0x0Du;
    p->mr[4] = 0x40u;
    p->mr[8] = 0x05u;
    switch (p->size / PSRAM_MB) {
    case 4u:
        p->mr[2] = 0x91u;
        break;
    case 8u:
        p->mr[2] = 0x93u;
        break;
    case 16u:
        p->mr[2] = 0x95u;
        break;
    case 32u:
        p->mr[2] = 0xDFu;
        break;
    default:
        p->mr[2] = 0x96u;
        break;
    }
}

static void psram_warn(struct octospi_psram *p, const struct mm_octospi_cmd *cmd,
                       const struct mm_octospi_phases *want)
{
    if (!p->warned) {
        p->warned = MM_TRUE;
        mm_octospi_warn_ignored(p->port, cmd, want);
    }
}

static enum psram_fn psram_decode_quad(struct octospi_psram *p, const struct mm_octospi_cmd *cmd)
{
    mm_u8 mode = p->qpi ? PSRAM_QPI : PSRAM_SPI;
    mm_u8 code = (mm_u8)cmd->instr;
    size_t i;

    for (i = 0u; i < sizeof(quad_ops) / sizeof(quad_ops[0]); ++i) {
        const struct psram_op *op = &quad_ops[i];
        struct mm_octospi_phases want;

        if (op->code != code || (op->modes & mode) == 0u) {
            continue;
        }
        want.instr_lines = p->qpi ? 4u : 1u;
        want.instr_bytes = 1u;
        want.addr_lines = op->addr_lines;
        want.addr_bytes = 3u;
        want.data_lines = op->data_lines;
        want.dtr_ok = MM_FALSE;
        if (p->qpi && op->addr_lines != 0u) {
            want.addr_lines = 4u;
            want.data_lines = 4u;
        }
        if (!mm_octospi_phases_match(cmd, &want)) {
            psram_warn(p, cmd, &want);
            return PSRAM_NONE;
        }
        return op->fn;
    }
    psram_warn(p, cmd, 0);
    return PSRAM_NONE;
}

static enum psram_fn psram_decode_octal(struct octospi_psram *p, const struct mm_octospi_cmd *cmd)
{
    struct mm_octospi_phases want;
    enum psram_fn fn;

    want.instr_lines = 8u;
    want.instr_bytes = MM_OCTOSPI_PHASE_ANY;
    want.addr_lines = 8u;
    want.addr_bytes = 4u;
    want.data_lines = 8u;
    want.dtr_ok = MM_TRUE;
    switch (cmd->instr & 0xFFu) {
    case 0x00u:
    case 0x20u:
        fn = PSRAM_READ;
        break;
    case 0x80u:
    case 0xA0u:
        fn = PSRAM_WRITE;
        break;
    case 0x40u:
        fn = PSRAM_MR_READ;
        break;
    case 0xC0u:
        fn = PSRAM_MR_WRITE;
        break;
    case 0xFFu:
        fn = PSRAM_RESET;
        want.addr_lines = MM_OCTOSPI_PHASE_ANY;
        want.addr_bytes = MM_OCTOSPI_PHASE_ANY;
        want.data_lines = 0u;
        break;
    default:
        psram_warn(p, cmd, 0);
        return PSRAM_NONE;
    }
    if (!mm_octospi_phases_match(cmd, &want)) {
        psram_warn(p, cmd, &want);
        return PSRAM_NONE;
    }
    return fn;
}

static void psram_begin(void *ctx, const struct mm_octospi_cmd *cmd)
{
    struct octospi_psram *p = (struct octospi_psram *)ctx;
    mm_bool reset_armed = p->reset_armed;

    p->fn = PSRAM_NONE;
    p->count = 0u;
    p->reset_armed = MM_FALSE;
    if (p->data == 0) {
        return;
    }
    p->fn = p->octal ? psram_decode_octal(p, cmd) : psram_decode_quad(p, cmd);
    p->addr = (cmd->addr_bytes < 4u) ? (cmd->addr & 0xFFFFFFu) : cmd->addr;

    switch (p->fn) {
    case PSRAM_ENTER_QPI:
        p->qpi = MM_TRUE;
        break;
    case PSRAM_EXIT_QPI:
        p->qpi = MM_FALSE;
        break;
    case PSRAM_RESET_ENABLE:
        p->reset_armed = MM_TRUE;
        break;
    case PSRAM_RESET:
        if (p->octal) {
            psram_reset_mode_regs(p);
        } else if (reset_armed) {
            p->qpi = MM_FALSE;
        }
        break;
    default:
        break;
    }
}

static mm_u8 psram_id_byte(const struct octospi_psram *p, mm_u32 pos)
{
    switch (pos) {
    case 0u:
        return 0x0Du;
    case 1u:
        return 0x5Du;
    case 2u:
        return (p->size == 8u * PSRAM_MB) ? 0x40u : 0x00u;
    default:
        return 0x00u;
    }
}

/* Mode registers are read in pairs. */
static mm_u8 psram_mode_reg(const struct octospi_psram *p, mm_u32 pos)
{
    mm_u32 reg = p->addr;

    if (reg > 4u && reg != 8u) {
        return 0u;
    }
    if ((pos & 1u) != 0u) {
        reg = (reg == 4u) ? 8u : ((reg == 8u) ? 0u : reg + 1u);
    }
    return p->mr[reg];
}

static mm_u8 psram_read(void *ctx)
{
    struct octospi_psram *p = (struct octospi_psram *)ctx;
    mm_u32 pos = p->count++;

    if (p->data == 0) {
        return 0xFFu;
    }
    switch (p->fn) {
    case PSRAM_READ:
        return p->data[(p->addr + pos) & (p->size - 1u)];
    case PSRAM_ID:
        return psram_id_byte(p, pos);
    case PSRAM_MR_READ:
        return psram_mode_reg(p, pos);
    default:
        return 0xFFu;
    }
}

static void psram_write(void *ctx, mm_u8 value)
{
    struct octospi_psram *p = (struct octospi_psram *)ctx;
    mm_u32 pos = p->count++;

    if (p->data == 0) {
        return;
    }
    if (p->fn == PSRAM_WRITE) {
        p->data[(p->addr + pos) & (p->size - 1u)] = value;
    } else if (p->fn == PSRAM_MR_WRITE && pos == 0u &&
               (p->addr == 0u || p->addr == 4u || p->addr == 8u)) {
        p->mr[p->addr] = value;
    }
}

static void psram_end(void *ctx)
{
    struct octospi_psram *p = (struct octospi_psram *)ctx;

    p->fn = PSRAM_NONE;
}

static mm_u8 psram_peek(void *ctx, mm_u32 addr)
{
    const struct octospi_psram *p = (const struct octospi_psram *)ctx;

    return (p->data != 0) ? p->data[addr & (p->size - 1u)] : 0xFFu;
}

static void psram_tick(void *ctx, mm_u64 cycles)
{
    (void)ctx;
    (void)cycles;
}

static mm_u64 psram_busy_cycles(void *ctx)
{
    (void)ctx;
    return 0u;
}

static void psram_shutdown(void *ctx)
{
    struct octospi_psram *p = (struct octospi_psram *)ctx;

    free(p->data);
    p->data = 0;
    p->fn = PSRAM_NONE;
}

static const struct mm_octospi_dev_ops psram_dev_ops = {
    psram_begin,
    psram_read,
    psram_write,
    psram_end,
    psram_peek,
    psram_tick,
    psram_busy_cycles,
    psram_shutdown
};

mm_bool mm_octospi_psram_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out)
{
    struct octospi_psram *p = &g_psram[cfg->port - 1];

    memset(p, 0, sizeof(*p));
    p->data = (mm_u8 *)calloc(1u, (size_t)cfg->size);
    if (p->data == 0) {
        fprintf(stderr, "octospi: out of memory\n");
        return MM_FALSE;
    }
    p->size = cfg->size;
    p->port = cfg->port;
    p->octal = cfg->octal;
    psram_reset_mode_regs(p);
    out->ops = &psram_dev_ops;
    out->ctx = p;
    return MM_TRUE;
}
