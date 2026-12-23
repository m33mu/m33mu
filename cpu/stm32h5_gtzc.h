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

#ifndef M33MU_STM32H5_GTZC_H
#define M33MU_STM32H5_GTZC_H

#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/types.h"

struct stm32h5_mmio_variant;

/* Bit of TZIC_IERn, SRn and FCRn, n = reg (1..4). */
#define STM32H5_GTZC_EVENT(reg, bit)   ((((mm_u32)(reg) - 1u) * 32u) + (mm_u32)(bit))

#define STM32H5_GTZC_EVENT_GPDMA1      STM32H5_GTZC_EVENT(4, 0)
#define STM32H5_GTZC_EVENT_GPDMA2      STM32H5_GTZC_EVENT(4, 1)
/* As in CMSIS; both manuals have these two the other way round. */
#define STM32H5_GTZC_EVENT_FLASH       STM32H5_GTZC_EVENT(4, 2)
#define STM32H5_GTZC_EVENT_FLASH_REG   STM32H5_GTZC_EVENT(4, 3)
#define STM32H5_GTZC_EVENT_OTFDEC1     STM32H5_GTZC_EVENT(4, 4)
#define STM32H5_GTZC_EVENT_SBS         STM32H5_GTZC_EVENT(4, 6)
#define STM32H5_GTZC_EVENT_RTC         STM32H5_GTZC_EVENT(4, 7)
#define STM32H5_GTZC_EVENT_TAMP        STM32H5_GTZC_EVENT(4, 8)
#define STM32H5_GTZC_EVENT_PWR         STM32H5_GTZC_EVENT(4, 9)
#define STM32H5_GTZC_EVENT_RCC         STM32H5_GTZC_EVENT(4, 10)
#define STM32H5_GTZC_EVENT_EXTI        STM32H5_GTZC_EVENT(4, 11)
#define STM32H5_GTZC_EVENT_TZSC        STM32H5_GTZC_EVENT(4, 16)
#define STM32H5_GTZC_EVENT_TZIC        STM32H5_GTZC_EVENT(4, 17)
#define STM32H5_GTZC_EVENT_BKPSRAM     STM32H5_GTZC_EVENT(4, 20)
#define STM32H5_GTZC_EVENT_SRAM4       STM32H5_GTZC_EVENT(4, 22)
#define STM32H5_GTZC_EVENT_MPCBB4_REG  STM32H5_GTZC_EVENT(4, 23)
#define STM32H5_GTZC_EVENT_SRAM1       STM32H5_GTZC_EVENT(4, 24)
#define STM32H5_GTZC_EVENT_MPCBB1_REG  STM32H5_GTZC_EVENT(4, 25)
#define STM32H5_GTZC_EVENT_SRAM2       STM32H5_GTZC_EVENT(4, 26)
#define STM32H5_GTZC_EVENT_MPCBB2_REG  STM32H5_GTZC_EVENT(4, 27)
#define STM32H5_GTZC_EVENT_SRAM3       STM32H5_GTZC_EVENT(4, 28)
#define STM32H5_GTZC_EVENT_MPCBB3_REG  STM32H5_GTZC_EVENT(4, 29)
#define STM32H5_GTZC_EVENT_SRAM5       STM32H5_GTZC_EVENT(4, 30)
#define STM32H5_GTZC_EVENT_MPCBB5_REG  STM32H5_GTZC_EVENT(4, 31)

#define STM32H5_GTZC_IRQ 8u

/* Latches the event, unless the part lacks it, TrustZone is disabled or the
 * access is speculative or from a debugger. */
void stm32h5_gtzc_illegal_access(mm_u32 event);
/* The MMIO access in progress is Non-secure, and TrustZone is enabled. */
mm_bool stm32h5_nonsecure_access(void);
/* The same test for a secure register. Reports a refusal. */
mm_bool stm32h5_gtzc_refuses(mm_u32 event);

void stm32h5_gtzc_reset(const struct stm32h5_mmio_variant *v);
/* Also installs the bus filter for SRAM and the peripherals behind TZSC. */
mm_bool stm32h5_gtzc_register_mmio(struct mmio_bus *bus);
void stm32h5_gtzc_set_nvic(struct mm_nvic *nvic);
void stm32h5_gtzc_tick(void);
/* The next tick pends the interrupt again. */
mm_bool stm32h5_gtzc_irq_due(void);

#endif /* M33MU_STM32H5_GTZC_H */
