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

#ifndef M33MU_STM32_TAMP_H
#define M33MU_STM32_TAMP_H

#include "m33mu/mmio.h"
#include "m33mu/snapshot.h"
#include "m33mu/types.h"

#define STM32_TAMP_BKP_COUNT 32u

struct stm32_tamp_soc {
    const char *name;
    mm_u32 base;
    mm_bool (*clock_enabled)(void);
    mm_bool (*write_enabled)(void);
    enum mm_sec_state (*access_sec)(mm_u32 addr);
    mm_bool (*trustzone)(void);             /* TZEN */
    void (*erase_sram)(void);               /* BKERASE with RPCFG0 = 1 */
    mm_bool bkp_priv_secure_only;           /* PRIVCFGR 30:29: MM_TRUE on H563 and H533 */
};

struct stm32_tamp_state;

struct stm32_tamp_alias {
    struct stm32_tamp_state *s;
    mm_u32 base;
};

struct stm32_tamp_state {
    const struct stm32_tamp_soc *soc;
    struct stm32_tamp_alias alias[2];
    mm_u32 regs[0x58u / 4u];                /* 0x00 to 0x54 */
    mm_u32 bkp[STM32_TAMP_BKP_COUNT];
    mm_u32 warned;
    void (*illegal_access)(void); /* optional: a Non-secure access was refused */
};

mm_bool stm32_tamp_init(struct stm32_tamp_state *s, const struct stm32_tamp_soc *soc,
                        struct mmio_bus *bus);
void stm32_tamp_backup_reset(struct stm32_tamp_state *s);
/* From SECCFGR alone; the caller checks TrustZone. */
mm_bool stm32_tamp_any_secure(const struct stm32_tamp_state *s);
/* BKBLOCK = 1 and RPCFG0 = 1. */
mm_bool stm32_tamp_sram_blocked(const struct stm32_tamp_state *s);
mm_bool stm32_tamp_save(struct stm32_tamp_state *s, struct mm_snapshot_writer *w);
mm_bool stm32_tamp_load(struct stm32_tamp_state *s, struct mm_snapshot_reader *r);

#endif /* M33MU_STM32_TAMP_H */
