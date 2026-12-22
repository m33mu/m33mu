/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>
#include "m33mu/octospi_dev.h"
#include "m33mu/nor_array.h"
#include "octospi_dev_priv.h"

#define NOR_PAGE 256u
#define NOR_SFDP_SIZE 256u
#define NOR_SIZE_4B (32u * 1024u * 1024u)

#define NOR_SR1_BUSY 0x01u
#define NOR_SR1_WEL  0x02u
#define NOR_SR1_BP   0x1Cu
#define NOR_SR1_MASK 0x7Cu
#define NOR_SR2_QE   0x02u
#define NOR_SR2_MASK 0x40u
#define NOR_SR3_ADS  0x01u
#define NOR_SR3_MASK 0x64u
#define NOR_SR3_INIT 0x60u

#define NOR_US_PROGRAM 400u
#define NOR_US_ERASE_4K 45000u
#define NOR_US_ERASE_32K 120000u
#define NOR_US_ERASE_64K 150000u
#define NOR_US_CHIP_PER_MB 2500000u
#define NOR_US_STATUS 10000u

#define NOR_ANY MM_OCTOSPI_PHASE_ANY
#define NOR_CUR 0u /* address length of the current mode */

#define NOR_WARN_PHASES 0x1u
#define NOR_WARN_BUSY   0x2u

enum nor_fn {
    NOR_NONE = 0,
    NOR_READ,
    NOR_PROGRAM,
    NOR_ERASE_4K,
    NOR_ERASE_32K,
    NOR_ERASE_64K,
    NOR_ERASE_CHIP,
    NOR_WREN,
    NOR_WRDI,
    NOR_WREN_VOLATILE,
    NOR_READ_SR1,
    NOR_READ_SR2,
    NOR_READ_SR3,
    NOR_WRITE_SR1,
    NOR_WRITE_SR2,
    NOR_WRITE_SR3,
    NOR_JEDEC_ID,
    NOR_DEVICE_ID,
    NOR_WAKE,
    NOR_SFDP,
    NOR_RESET_ENABLE,
    NOR_RESET,
    NOR_ENTER_4B,
    NOR_EXIT_4B,
    NOR_POWER_DOWN,
    NOR_IGNORE
};

struct nor_op {
    mm_u8 code;
    enum nor_fn fn;
    mm_u8 addr_lines;
    mm_u8 data_lines;
    mm_u8 addr_bytes;
    mm_bool only_4b;    /* 32 MB part only */
};

static const struct nor_op nor_ops[] = {
    { 0x03u, NOR_READ, 1u, 1u, NOR_CUR, MM_FALSE },
    { 0x0Bu, NOR_READ, 1u, 1u, NOR_CUR, MM_FALSE },
    { 0x3Bu, NOR_READ, 1u, 2u, NOR_CUR, MM_FALSE },
    { 0xBBu, NOR_READ, 2u, 2u, NOR_CUR, MM_FALSE },
    { 0x6Bu, NOR_READ, 1u, 4u, NOR_CUR, MM_FALSE },
    { 0xEBu, NOR_READ, 4u, 4u, NOR_CUR, MM_FALSE },
    { 0x13u, NOR_READ, 1u, 1u, 4u, MM_TRUE },
    { 0x0Cu, NOR_READ, 1u, 1u, 4u, MM_TRUE },
    { 0x3Cu, NOR_READ, 1u, 2u, 4u, MM_TRUE },
    { 0xBCu, NOR_READ, 2u, 2u, 4u, MM_TRUE },
    { 0x6Cu, NOR_READ, 1u, 4u, 4u, MM_TRUE },
    { 0xECu, NOR_READ, 4u, 4u, 4u, MM_TRUE },
    { 0x02u, NOR_PROGRAM, 1u, 1u, NOR_CUR, MM_FALSE },
    { 0x32u, NOR_PROGRAM, 1u, 4u, NOR_CUR, MM_FALSE },
    { 0x38u, NOR_PROGRAM, 4u, 4u, NOR_CUR, MM_FALSE },
    { 0x12u, NOR_PROGRAM, 1u, 1u, 4u, MM_TRUE },
    { 0x34u, NOR_PROGRAM, 1u, 4u, 4u, MM_TRUE },
    { 0x3Eu, NOR_PROGRAM, 4u, 4u, 4u, MM_TRUE },
    { 0x20u, NOR_ERASE_4K, 1u, NOR_ANY, NOR_CUR, MM_FALSE },
    { 0x52u, NOR_ERASE_32K, 1u, NOR_ANY, NOR_CUR, MM_FALSE },
    { 0xD8u, NOR_ERASE_64K, 1u, NOR_ANY, NOR_CUR, MM_FALSE },
    { 0x21u, NOR_ERASE_4K, 1u, NOR_ANY, 4u, MM_TRUE },
    { 0xDCu, NOR_ERASE_64K, 1u, NOR_ANY, 4u, MM_TRUE },
    { 0xC7u, NOR_ERASE_CHIP, 0u, NOR_ANY, 0u, MM_FALSE },
    { 0x60u, NOR_ERASE_CHIP, 0u, NOR_ANY, 0u, MM_FALSE },
    { 0x06u, NOR_WREN, 0u, 0u, 0u, MM_FALSE },
    { 0x04u, NOR_WRDI, 0u, 0u, 0u, MM_FALSE },
    { 0x50u, NOR_WREN_VOLATILE, 0u, 0u, 0u, MM_FALSE },
    { 0x05u, NOR_READ_SR1, NOR_ANY, 1u, NOR_ANY, MM_FALSE },
    { 0x35u, NOR_READ_SR2, NOR_ANY, 1u, NOR_ANY, MM_FALSE },
    { 0x15u, NOR_READ_SR3, NOR_ANY, 1u, NOR_ANY, MM_FALSE },
    { 0x01u, NOR_WRITE_SR1, 0u, 1u, 0u, MM_FALSE },
    { 0x31u, NOR_WRITE_SR2, 0u, 1u, 0u, MM_FALSE },
    { 0x11u, NOR_WRITE_SR3, 0u, 1u, 0u, MM_FALSE },
    { 0x9Fu, NOR_JEDEC_ID, 0u, 1u, 0u, MM_FALSE },
    { 0x90u, NOR_DEVICE_ID, 1u, 1u, 3u, MM_FALSE },
    { 0xABu, NOR_WAKE, NOR_ANY, NOR_ANY, NOR_ANY, MM_FALSE },
    { 0x5Au, NOR_SFDP, 1u, 1u, 3u, MM_FALSE },
    { 0x66u, NOR_RESET_ENABLE, 0u, 0u, 0u, MM_FALSE },
    { 0x99u, NOR_RESET, 0u, 0u, 0u, MM_FALSE },
    { 0xB7u, NOR_ENTER_4B, 0u, 0u, 0u, MM_TRUE },
    { 0xE9u, NOR_EXIT_4B, 0u, 0u, 0u, MM_TRUE },
    { 0xB9u, NOR_POWER_DOWN, 0u, 0u, 0u, MM_FALSE },
    { 0x77u, NOR_IGNORE, NOR_ANY, NOR_ANY, NOR_ANY, MM_FALSE }
};

/* Synthetic SFDP; the density DWORD at 0x84 is filled in at open. */
static const mm_u8 sfdp_head_3b[] = {
    0x53, 0x46, 0x44, 0x50, 0x00, 0x01, 0x00, 0xFF,
    0x00, 0x00, 0x01, 0x09, 0x80, 0x00, 0x00, 0xFF
};

static const mm_u8 sfdp_table_3b[] = {
    0xE5, 0x20, 0xF1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x44, 0xEB, 0x08, 0x6B, 0x08, 0x3B, 0x42, 0xBB,
    0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00,
    0xFF, 0xFF, 0x21, 0xEB, 0x0C, 0x20, 0x0F, 0x52,
    0x10, 0xD8, 0x00, 0x00
};

static const mm_u8 sfdp_head_4b[] = {
    0x53, 0x46, 0x44, 0x50, 0x06, 0x01, 0x01, 0xFF,
    0x00, 0x06, 0x01, 0x10, 0x80, 0x00, 0x00, 0xFF,
    0x84, 0x00, 0x01, 0x02, 0xD0, 0x00, 0x00, 0xFF,
    0x03, 0x00, 0x01, 0x02, 0xF0, 0x00, 0x00, 0xFF
};

static const mm_u8 sfdp_table_4b[] = {
    0xE5, 0x20, 0xFB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x44, 0xEB, 0x08, 0x6B, 0x08, 0x3B, 0x42, 0xBB,
    0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00,
    0xFF, 0xFF, 0x40, 0xEB, 0x0C, 0x20, 0x0F, 0x52,
    0x10, 0xD8, 0x00, 0x00, 0x36, 0x02, 0xA6, 0x00,
    0x82, 0xEA, 0x14, 0xE2, 0xE9, 0x63, 0x76, 0x33,
    0x7A, 0x75, 0x7A, 0x75, 0xF7, 0xA2, 0xD5, 0x5C,
    0x19, 0xF7, 0x4D, 0xFF, 0xE9, 0x70, 0xF9, 0xA5
};

static const mm_u8 sfdp_instr_4b[] = {
    0xFF, 0x0A, 0xF0, 0xFF, 0x21, 0xFF, 0xDC, 0xFF
};

struct octospi_nor {
    struct mm_nor_array array;
    int port;
    mm_u32 busy_pct;
    mm_u64 busy;            /* CPU cycles left */
    mm_u8 sr1;
    mm_u8 sr2;
    mm_u8 sr3;
    mm_bool wel;
    mm_bool wel_volatile;
    mm_bool addr_4b;
    mm_bool power_down;
    mm_bool reset_armed;
    enum nor_fn fn;         /* of the open transaction */
    mm_u32 addr;
    mm_u32 count;           /* data bytes moved so far */
    mm_u8 latch[NOR_PAGE];
    mm_u8 sfdp[NOR_SFDP_SIZE];
    mm_u32 warned;
};

static struct octospi_nor g_nor[MM_OCTOSPI_PORTS];

static const struct nor_op *nor_find(const struct octospi_nor *n, mm_u8 code)
{
    size_t i;

    for (i = 0u; i < sizeof(nor_ops) / sizeof(nor_ops[0]); ++i) {
        if (nor_ops[i].code == code) {
            if (nor_ops[i].only_4b && n->array.size != NOR_SIZE_4B) {
                return 0;
            }
            return &nor_ops[i];
        }
    }
    return 0;
}

static mm_bool nor_allowed_while_busy(mm_u8 code)
{
    return (code == 0x05u || code == 0x35u || code == 0x15u ||
            code == 0x66u || code == 0x99u) ? MM_TRUE : MM_FALSE;
}

static void nor_warn_phases(struct octospi_nor *n, const struct mm_octospi_cmd *cmd,
                            const struct mm_octospi_phases *want)
{
    if ((n->warned & NOR_WARN_PHASES) == 0u) {
        n->warned |= NOR_WARN_PHASES;
        mm_octospi_warn_ignored(n->port, cmd, want);
    }
}

static mm_bool nor_accept(struct octospi_nor *n, const struct mm_octospi_cmd *cmd,
                          const struct nor_op *op)
{
    struct mm_octospi_phases want;

    if (op == 0) {
        nor_warn_phases(n, cmd, 0);
        return MM_FALSE;
    }
    want.instr_lines = 1u;
    want.instr_bytes = 1u;
    want.addr_lines = op->addr_lines;
    want.addr_bytes = op->addr_bytes;
    want.data_lines = op->data_lines;
    want.dtr_ok = MM_FALSE;
    if (op->addr_lines != 0u && op->addr_bytes == NOR_CUR) {
        want.addr_bytes = n->addr_4b ? 4u : 3u;
    }
    if (!mm_octospi_phases_match(cmd, &want)) {
        nor_warn_phases(n, cmd, &want);
        return MM_FALSE;
    }
    return MM_TRUE;
}

static void nor_reset(struct octospi_nor *n)
{
    n->busy = 0u;
    n->wel = MM_FALSE;
    n->wel_volatile = MM_FALSE;
    n->addr_4b = MM_FALSE;
}

static void nor_begin(void *ctx, const struct mm_octospi_cmd *cmd)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;
    const struct nor_op *op;
    mm_bool reset_armed = n->reset_armed;
    mm_u8 code = (mm_u8)cmd->instr;

    n->fn = NOR_NONE;
    n->count = 0u;
    n->reset_armed = MM_FALSE;
    if (n->array.data == 0 || (n->power_down && code != 0xABu)) {
        return;
    }
    if (n->busy != 0u && !nor_allowed_while_busy(code)) {
        if ((n->warned & NOR_WARN_BUSY) == 0u) {
            n->warned |= NOR_WARN_BUSY;
            fprintf(stderr, "[OCTOSPI] port %d: warning: command 0x%02x ignored: NOR busy\n",
                    n->port, (unsigned)code);
        }
        return;
    }
    op = nor_find(n, code);
    if (!nor_accept(n, cmd, op)) {
        return;
    }
    n->addr = (cmd->addr_bytes < 4u) ? (cmd->addr & 0xFFFFFFu) : cmd->addr;

    switch (op->fn) {
    case NOR_PROGRAM:
        if (n->wel) {
            n->fn = NOR_PROGRAM;
            memset(n->latch, 0xFF, sizeof(n->latch));
        }
        break;
    case NOR_ERASE_4K:
    case NOR_ERASE_32K:
    case NOR_ERASE_64K:
    case NOR_ERASE_CHIP:
        if (n->wel) {
            n->fn = op->fn;
        }
        break;
    case NOR_WRITE_SR1:
    case NOR_WRITE_SR2:
    case NOR_WRITE_SR3:
        if (n->wel || n->wel_volatile) {
            n->fn = op->fn;
        }
        break;
    case NOR_WREN:
        n->wel = MM_TRUE;
        break;
    case NOR_WRDI:
        n->wel = MM_FALSE;
        n->wel_volatile = MM_FALSE;
        break;
    case NOR_WREN_VOLATILE:
        n->wel_volatile = MM_TRUE;
        break;
    case NOR_RESET_ENABLE:
        n->reset_armed = MM_TRUE;
        break;
    case NOR_RESET:
        if (reset_armed) {
            nor_reset(n);
        }
        break;
    case NOR_ENTER_4B:
        n->addr_4b = MM_TRUE;
        break;
    case NOR_EXIT_4B:
        n->addr_4b = MM_FALSE;
        break;
    case NOR_POWER_DOWN:
        n->power_down = MM_TRUE;
        break;
    case NOR_WAKE:
        n->power_down = MM_FALSE;
        n->fn = NOR_WAKE;
        break;
    default:
        n->fn = op->fn;
        break;
    }
}

static mm_u8 nor_status1(const struct octospi_nor *n)
{
    mm_u8 v = n->sr1;

    if (n->busy != 0u) {
        v = (mm_u8)(v | NOR_SR1_BUSY);
    }
    if (n->wel) {
        v = (mm_u8)(v | NOR_SR1_WEL);
    }
    return v;
}

static mm_u8 nor_read(void *ctx)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;
    mm_u32 pos = n->count++;
    mm_u8 log2_size = mm_nor_array_log2(n->array.size);

    if (n->array.data == 0) {
        return 0xFFu;
    }
    switch (n->fn) {
    case NOR_READ:
        return mm_nor_array_read(&n->array, n->addr + pos);
    case NOR_READ_SR1:
        return nor_status1(n);
    case NOR_READ_SR2:
        return (mm_u8)(n->sr2 | NOR_SR2_QE);
    case NOR_READ_SR3:
        return (mm_u8)(n->sr3 | (n->addr_4b ? NOR_SR3_ADS : 0u));
    case NOR_JEDEC_ID:
        pos %= 3u;
        return (pos == 0u) ? 0xEFu : ((pos == 1u) ? 0x40u : log2_size);
    case NOR_DEVICE_ID:
        return ((pos & 1u) == 0u) ? 0xEFu : (mm_u8)(log2_size - 1u);
    case NOR_WAKE:
        return (mm_u8)(log2_size - 1u);
    case NOR_SFDP:
        pos += n->addr;
        return (pos < NOR_SFDP_SIZE) ? n->sfdp[pos] : 0xFFu;
    default:
        return 0xFFu;
    }
}

static void nor_write(void *ctx, mm_u8 value)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;

    switch (n->fn) {
    case NOR_PROGRAM:
        n->latch[(n->addr + n->count) % NOR_PAGE] = value;
        n->count++;
        break;
    case NOR_WRITE_SR1:
    case NOR_WRITE_SR2:
    case NOR_WRITE_SR3:
        if (n->count < 2u) {
            n->latch[n->count++] = value;
        }
        break;
    default:
        break;
    }
}

static void nor_start_busy(struct octospi_nor *n, mm_u64 us)
{
    if (n->busy_pct != 0u) {
        n->busy = mm_octospi_us_to_cycles(us * n->busy_pct / 100u);
        if (n->busy == 0u) {
            n->busy = 1u;
        }
    } else {
        n->wel = MM_FALSE;
    }
}

static mm_bool nor_protected(struct octospi_nor *n)
{
    if ((n->sr1 & NOR_SR1_BP) == 0u) {
        return MM_FALSE;
    }
    n->wel = MM_FALSE;
    return MM_TRUE;
}

static void nor_program(struct octospi_nor *n)
{
    mm_u32 page = n->addr & ~(NOR_PAGE - 1u);
    mm_u32 i;

    if (n->count == 0u || nor_protected(n)) {
        return;
    }
    for (i = 0u; i < NOR_PAGE; ++i) {
        mm_nor_array_program(&n->array, page + i, n->latch[i]);
    }
    mm_nor_array_sync(&n->array);
    nor_start_busy(n, NOR_US_PROGRAM);
}

static void nor_erase(struct octospi_nor *n, mm_u32 len, mm_u64 us)
{
    if (nor_protected(n)) {
        return;
    }
    mm_nor_array_erase(&n->array, n->addr & (n->array.size - 1u) & ~(len - 1u), len);
    mm_nor_array_sync(&n->array);
    nor_start_busy(n, us);
}

static void nor_write_status(struct octospi_nor *n, enum nor_fn fn)
{
    if (n->count == 0u) {
        return;
    }
    if (fn == NOR_WRITE_SR1) {
        n->sr1 = (mm_u8)(n->latch[0] & NOR_SR1_MASK);
        if (n->count > 1u) {
            n->sr2 = (mm_u8)(n->latch[1] & NOR_SR2_MASK);
        }
    } else if (fn == NOR_WRITE_SR2) {
        n->sr2 = (mm_u8)(n->latch[0] & NOR_SR2_MASK);
    } else {
        n->sr3 = (mm_u8)(n->latch[0] & NOR_SR3_MASK);
    }
    n->wel_volatile = MM_FALSE;
    if (n->wel) {
        nor_start_busy(n, NOR_US_STATUS);
    }
}

static void nor_end(void *ctx)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;
    enum nor_fn fn = n->fn;

    n->fn = NOR_NONE;
    switch (fn) {
    case NOR_PROGRAM:
        nor_program(n);
        break;
    case NOR_ERASE_4K:
        nor_erase(n, 0x1000u, NOR_US_ERASE_4K);
        break;
    case NOR_ERASE_32K:
        nor_erase(n, 0x8000u, NOR_US_ERASE_32K);
        break;
    case NOR_ERASE_64K:
        nor_erase(n, 0x10000u, NOR_US_ERASE_64K);
        break;
    case NOR_ERASE_CHIP:
        nor_erase(n, n->array.size, (mm_u64)(n->array.size >> 20) * NOR_US_CHIP_PER_MB);
        break;
    case NOR_WRITE_SR1:
    case NOR_WRITE_SR2:
    case NOR_WRITE_SR3:
        nor_write_status(n, fn);
        break;
    default:
        break;
    }
}

static mm_u8 nor_peek(void *ctx, mm_u32 addr)
{
    const struct octospi_nor *n = (const struct octospi_nor *)ctx;

    return mm_nor_array_read(&n->array, addr);
}

static void nor_tick(void *ctx, mm_u64 cycles)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;

    if (n->busy == 0u) {
        return;
    }
    if (n->busy > cycles) {
        n->busy -= cycles;
        return;
    }
    n->busy = 0u;
    n->wel = MM_FALSE;
}

static mm_u64 nor_busy_cycles(void *ctx)
{
    const struct octospi_nor *n = (const struct octospi_nor *)ctx;

    return n->busy;
}

static void nor_shutdown(void *ctx)
{
    struct octospi_nor *n = (struct octospi_nor *)ctx;

    mm_nor_array_close(&n->array);
    n->fn = NOR_NONE;
    n->busy = 0u;
}

static const struct mm_octospi_dev_ops nor_dev_ops = {
    nor_begin,
    nor_read,
    nor_write,
    nor_end,
    nor_peek,
    nor_tick,
    nor_busy_cycles,
    nor_shutdown
};

static void nor_build_sfdp(struct octospi_nor *n)
{
    mm_u32 density = n->array.size * 8u - 1u;
    mm_u32 i;

    memset(n->sfdp, 0xFF, sizeof(n->sfdp));
    if (n->array.size == NOR_SIZE_4B) {
        memcpy(&n->sfdp[0x00], sfdp_head_4b, sizeof(sfdp_head_4b));
        memcpy(&n->sfdp[0x80], sfdp_table_4b, sizeof(sfdp_table_4b));
        memcpy(&n->sfdp[0xD0], sfdp_instr_4b, sizeof(sfdp_instr_4b));
    } else {
        memcpy(&n->sfdp[0x00], sfdp_head_3b, sizeof(sfdp_head_3b));
        memcpy(&n->sfdp[0x80], sfdp_table_3b, sizeof(sfdp_table_3b));
    }
    for (i = 0u; i < 4u; ++i) {
        n->sfdp[0x84u + i] = (mm_u8)(density >> (8u * i));
    }
}

mm_bool mm_octospi_nor_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out)
{
    struct octospi_nor *n = &g_nor[cfg->port - 1];

    memset(n, 0, sizeof(*n));
    if (!mm_nor_array_open(&n->array, cfg->path, cfg->size, "octospi")) {
        return MM_FALSE;
    }
    n->port = cfg->port;
    n->busy_pct = cfg->busy_pct;
    n->sr3 = NOR_SR3_INIT;
    nor_build_sfdp(n);
    out->ops = &nor_dev_ops;
    out->ctx = n;
    return MM_TRUE;
}
