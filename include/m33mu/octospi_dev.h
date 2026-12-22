/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_OCTOSPI_DEV_H
#define M33MU_OCTOSPI_DEV_H

#include "m33mu/types.h"

#define MM_OCTOSPI_PORTS 2

/* One command as sent on the wire. Line counts are 0 (phase absent), 1, 2, 4 or 8. */
struct mm_octospi_cmd {
    mm_u32 instr;
    mm_u32 addr;
    mm_u32 alt;
    mm_u8 instr_lines;
    mm_u8 instr_bytes;
    mm_u8 addr_lines;
    mm_u8 addr_bytes;
    mm_u8 alt_lines;
    mm_u8 alt_bytes;
    mm_u8 data_lines;
    mm_u8 dummy;
    mm_bool data_dtr;
};

/* begin: NCS falls, phases up to the dummies. read/write: one data byte.
 * end: NCS rises. peek: array byte without side effects. busy_cycles: CPU
 * cycles until the device is ready, 0 when it is. */
struct mm_octospi_dev_ops {
    void (*begin)(void *ctx, const struct mm_octospi_cmd *cmd);
    mm_u8 (*read)(void *ctx);
    void (*write)(void *ctx, mm_u8 value);
    void (*end)(void *ctx);
    mm_u8 (*peek)(void *ctx, mm_u32 addr);
    void (*tick)(void *ctx, mm_u64 cycles);
    mm_u64 (*busy_cycles)(void *ctx);
    void (*shutdown)(void *ctx);
};

struct mm_octospi_dev {
    const struct mm_octospi_dev_ops *ops;
    void *ctx;
};

enum mm_octospi_kind {
    MM_OCTOSPI_NOR = 0,
    MM_OCTOSPI_PSRAM = 1
};

struct mm_octospi_cfg {
    int port;               /* 1-based */
    enum mm_octospi_kind kind;
    mm_u32 size;            /* bytes, power of two */
    mm_bool octal;          /* PSRAM only */
    mm_u32 busy_pct;        /* NOR only: percent of the typical busy times */
    char path[256];         /* NOR only: "" = not saved */
};

/* spec is the text after "--octospi:". On failure *err names the reason. */
mm_bool mm_octospi_dev_parse_spec(const char *spec, struct mm_octospi_cfg *out,
                                  const char **err);
mm_bool mm_octospi_dev_register_cfg(const struct mm_octospi_cfg *cfg);
const struct mm_octospi_dev *mm_octospi_dev_get(int port);
const struct mm_octospi_cfg *mm_octospi_dev_info(int port);
mm_u32 mm_octospi_dev_count(void);
/* Converts busy times to CPU cycles when an operation starts. */
void mm_octospi_dev_set_clock(mm_u64 (*cpu_hz)(void));
void mm_octospi_dev_tick_all(mm_u64 cycles);
void mm_octospi_dev_shutdown_all(void);

#endif /* M33MU_OCTOSPI_DEV_H */
