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

#ifndef M33MU_STM32H5_BACKUP_H
#define M33MU_STM32H5_BACKUP_H

#include "m33mu/target.h"
#include "m33mu/types.h"

extern const struct mm_target_backup_ops stm32h5_backup_h563;
extern const struct mm_target_backup_ops stm32h5_backup_h533;
extern const struct mm_target_backup_ops stm32h5_backup_h5f4;

/* Word at RCC offset 0xF0, for both RCC aliases. addr is the bus address of the
 * access. lanes has 0xFF in each byte the access writes. */
mm_u32 stm32h5_backup_bdcr_read(mm_u32 addr);
void stm32h5_backup_bdcr_write(mm_u32 addr, mm_u32 value, mm_u32 lanes);
/* Words at PWR offsets 0x20, 0x24 and 0x28. */
mm_u32 stm32h5_backup_pwr_read(mm_u32 addr, mm_u32 offset);
void stm32h5_backup_pwr_write(mm_u32 addr, mm_u32 offset, mm_u32 value, mm_u32 lanes);
/* Bits of an RCC word that only Secure accesses see, because RTC or TAMP is secure.
 * 0 with TrustZone off. */
mm_u32 stm32h5_backup_rcc_secure_bits(mm_u32 offset);
/* After a write to RCC_CR or RCC_CFGR1: HSE as RTC clock. */
void stm32h5_backup_clock_changed(void);

#endif /* M33MU_STM32H5_BACKUP_H */
