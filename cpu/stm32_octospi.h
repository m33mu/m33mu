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

#ifndef M33MU_STM32_OCTOSPI_H
#define M33MU_STM32_OCTOSPI_H

#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/octospi_dev.h"
#include "m33mu/types.h"
#include "stm32_dma_req.h"

#define STM32_OCTOSPI_FIFO     32u
#define STM32_OCTOSPI_REGS     (0x204u / 4u)
#define STM32_OCTOSPI_WINDOW   0x10000000u
#define STM32_OCTOSPI_NO_EVENT ((mm_u64)-1)

struct stm32_octospi_soc {
    mm_u32 index;           /* 0 = OCTOSPI1; passed to every callback */
    const char *name;       /* snapshot region and message prefix */
    mm_u32 base;            /* non-secure; the secure alias is + 0x10000000 */
    mm_u32 window;
    int irq;
    mm_u32 dma_line;
    mm_u32 cr_mask;
    mm_u32 cr_lock;         /* CR bits that BUSY locks */
    mm_u32 dcr1_mask;
    mm_u32 dcr3_mask;
    mm_bool (*clock_enabled)(mm_u32 index);
    mm_bool (*access_allowed)(mm_u32 index);            /* register security gate */
    /* Device on chip select ncs (0 = NCS1); 0: nothing answers. No side effects. */
    const struct mm_octospi_dev *(*device)(mm_u32 index, mm_u32 ncs);
    void (*acquire)(mm_u32 index, mm_u32 ncs);          /* before each begin; may be 0 */
    /* MM_FALSE: read 0, ignore the write; may be 0. */
    mm_bool (*window_allowed)(mm_u32 index, mm_u32 offset, mm_u32 size_bytes);
    enum stm32_dma_req_result (*dma_request)(mm_u32 line);  /* 0: no requests */
};

enum stm32_octospi_open {
    STM32_OCTOSPI_CLOSED = 0,
    STM32_OCTOSPI_INDIRECT,
    STM32_OCTOSPI_MM_READ,
    STM32_OCTOSPI_MM_WRITE
};

struct stm32_octospi_state {
    const struct stm32_octospi_soc *soc;
    struct mm_nvic *nvic;
    const struct mm_octospi_dev *dev;   /* device of the open transaction */
    mm_u32 regs[STM32_OCTOSPI_REGS];
    mm_u32 flags;           /* TEF, TCF, SMF, TOF and the polling FTF, at SR positions */
    mm_u8 fifo[STM32_OCTOSPI_FIFO];
    mm_u32 fifo_count;
    enum stm32_octospi_open open;
    mm_bool released;       /* indirect: send begin again before the next byte */
    mm_bool endless;
    mm_u64 remaining;
    mm_u32 cur_addr;
    mm_bool polling;
    mm_bool poll_saw_busy;
    mm_u32 poll_data;
    mm_u64 next_poll;
    mm_bool mm_busy;
    mm_bool frck_busy;
    mm_u64 to_deadline;
    mm_u64 now;
    mm_u32 dr_count;
    mm_bool dma_busy;
    mm_bool dma_rerun;
    mm_bool dma_more;
    mm_bool irq_held;
    mm_u32 warned;
};

/* Registers both register aliases, and the window when map_window is set. */
void stm32_octospi_init(struct stm32_octospi_state *s, const struct stm32_octospi_soc *soc,
                        struct mmio_bus *bus, struct mm_nvic *nvic, mm_bool map_window);
void stm32_octospi_reset(struct stm32_octospi_state *s);
void stm32_octospi_tick(struct stm32_octospi_state *s, mm_u64 cycles);
mm_u64 stm32_octospi_cycles_until_event(const struct stm32_octospi_state *s);
void stm32_octospi_dma_ready(struct stm32_octospi_state *s);
/* Ends the open transaction on the device; the transfer goes on later. */
void stm32_octospi_release(struct stm32_octospi_state *s);

#endif /* M33MU_STM32_OCTOSPI_H */
