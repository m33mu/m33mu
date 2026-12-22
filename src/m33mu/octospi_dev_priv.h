/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_OCTOSPI_DEV_PRIV_H
#define M33MU_OCTOSPI_DEV_PRIV_H

#include "m33mu/octospi_dev.h"

#define MM_OCTOSPI_PHASE_ANY 0xFFu

/* Phases a device expects for an opcode; MM_OCTOSPI_PHASE_ANY skips a check. */
struct mm_octospi_phases {
    mm_u8 instr_lines;
    mm_u8 instr_bytes;
    mm_u8 addr_lines;
    mm_u8 addr_bytes;
    mm_u8 data_lines;
    mm_bool dtr_ok;
};

mm_bool mm_octospi_nor_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out);
mm_bool mm_octospi_psram_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out);
mm_u64 mm_octospi_us_to_cycles(mm_u64 us);
mm_bool mm_octospi_phases_match(const struct mm_octospi_cmd *cmd,
                                const struct mm_octospi_phases *want);
/* want = 0: the device does not know the opcode in its current mode. */
void mm_octospi_warn_ignored(int port, const struct mm_octospi_cmd *cmd,
                             const struct mm_octospi_phases *want);

#endif /* M33MU_OCTOSPI_DEV_PRIV_H */
