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

#ifndef M33MU_STM32H563_TIMERS_H
#define M33MU_STM32H563_TIMERS_H

#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/types.h"

void mm_stm32h563_timers_init(struct mmio_bus *bus, struct mm_nvic *nvic);
void mm_stm32h563_timers_reset(void);
void mm_stm32h563_timers_tick(mm_u64 cycles);
mm_u64 mm_stm32h563_timers_cycles_until_event(void);
void mm_stm32h563_timers_input_edge(mm_u32 tim, int ti, mm_bool rising, mm_u64 late_cycles);

#endif /* M33MU_STM32H563_TIMERS_H */
