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

/* GTZC illegal accesses from Non-secure code, see docs/gtzc-illegal-access.md.
 * The breakpoint code of a failure is the number of the failed STEP. */

#include <stdint.h>
#include "signal_test.h"

#define POLL_MAX            2000000u

#define RCC_AHB1ENR         REG32(0x54020C88u)
#define AHB1ENR_GTZC1EN     (1u << 24)
#define APB1ENR_TIM2EN      (1u << 0)
#define RCC_APB2ENR         REG32(0x54020CA4u)
#define APB2ENR_SPI1EN      (1u << 12)

#define SCB_SHCSR           REG32(0xE000ED24u)
#define SCB_CFSR            REG32(0xE000ED28u)
#define SHCSR_BUSFAULTENA   (1u << 17)
#define CFSR_IBUSERR        (1u << 8)

#define SAU_CTRL            REG32(0xE000EDD0u)
#define SAU_RNR             REG32(0xE000EDD8u)
#define SAU_RBAR            REG32(0xE000EDDCu)
#define SAU_RLAR            REG32(0xE000EDE0u)

#define TZSC_CR             REG32(0x50032400u)
#define TZSC_SECCFGR1       REG32(0x50032410u)
#define TZSC_LCK            (1u << 0)
#define TIM2SEC             (1u << 0)
#define TZSC_SECCFGR2       REG32(0x50032414u)
#define SPI1SEC             (1u << 9)

#define TZIC_IER(n)         REG32(0x50032800u + 4u * ((n) - 1u))
#define TZIC_SR(n)          REG32(0x50032810u + 4u * ((n) - 1u))
#define TZIC_FCR(n)         REG32(0x50032820u + 4u * ((n) - 1u))
#define TZIC_REGS           4u
#define GTZC_IRQN           8

/* Event register and bit */
#define EVENT_TIM2          1u, 0u
#define EVENT_SPI1          2u, 9u
#define EVENT_FLASH_REG     4u, 3u
#define EVENT_SRAM1         4u, 24u
#define EVENT_MPCBB1_REG    4u, 25u

#define MPCBB1_NS_BASE      0x40032C00u
#define MPCBB1_CFGLOCK1     REG32(0x50032C10u)

#define TIM2_NS_BASE        0x40000000u
#define TIM2_ARR_NS_ADDR    (TIM2_NS_BASE + 0x2Cu)
#define TIM2_ARR            REG32(0x5000002Cu)

#define SPI1_NS_BASE        0x40013000u
#define SPI1_CFG1_NS_ADDR   (SPI1_NS_BASE + 0x08u)
#define SPI1_CFG1           REG32(0x50013008u)
#define FLASH_NS_BASE       0x40022000u
#define FLASH_SECCR_NS_ADDR (FLASH_NS_BASE + 0x2Cu)
#define FLASH_SECCR         REG32(0x5002202Cu)
#define FLASH_CR_LOCK       (1u << 0)

/* Three 512-byte blocks of SRAM1, clear of .bss and the stack: Non-secure code,
 * Non-secure stack, Secure data. The SAU makes them all Non-secure. */
#define PART_OFFSET         0x10000u
#define PART_WORD           (PART_OFFSET / 0x4000u)
#define PART_S              (0x30000000u + PART_OFFSET)
#define PART_NS             (0x20000000u + PART_OFFSET)
#define PART_SIZE           0x600u
#define PART_SECCFGR        REG32(0x50032D00u + 4u * PART_WORD)
#define PART_SECCFGR_NS     (MPCBB1_NS_BASE + 0x100u + 4u * PART_WORD)
#define PART_CLOSED         0xFFFFFFFCu
#define PART_OPEN           0xFFFFFFF8u
#define NS_LOAD             PART_NS
#define NS_STORE            (PART_NS + 4u)
#define NS_CALL             (PART_NS + 8u)
#define NS_STACK_TOP        (PART_NS + 0x400u)
#define SECRET              REG32(PART_S + 0x400u)
#define SECRET_NS           (PART_NS + 0x400u)
#define SECRET_CODE         REG32(PART_S + 0x404u)
#define SECRET_CODE_NS      (PART_NS + 0x404u)

#define CODE_LOAD           0x47706800u     /* ldr r0, [r0]; bx lr */
#define CODE_STORE          0x47706001u     /* str r1, [r0]; bx lr */
#define CODE_CALL           0x478046F4u     /* mov r12, lr; blx r0 */
#define CODE_CALL_END       0xBF004760u     /* bx r12; nop */
#define CODE_RETURN_5       0x47702005u     /* movs r0, #5; bx lr */

#define SECRET_DATA         0xC0DE5EC2u
#define ARR_DATA            0x00001234u
#define CFG1_DATA           0x00000007u
#define INTRUDER            0x55667788u
#define FAULT_RESULT        0x0BADFE7Cu

/* Exception frame, as word index */
#define FRAME_R0            0u
#define FRAME_LR            5u
#define FRAME_PC            6u

/* The code must be a literal: BKPT takes an immediate. */
#define STOP(code)                              \
    do {                                        \
        __asm volatile("bkpt #" #code);         \
        while (1) {                             \
            __asm volatile("wfi");              \
        }                                       \
    } while (0)

#define STEP(code, ok)                          \
    do {                                        \
        if (!(ok)) {                            \
            STOP(code);                         \
        }                                       \
    } while (0)

static volatile uint32_t g_irqs;
static volatile uint32_t g_flags[TZIC_REGS];
static volatile uint32_t g_faults;
static volatile uint32_t g_fault_status;

void GTZC_Handler(void)
{
    uint32_t n;

    for (n = 1u; n <= TZIC_REGS; ++n) {
        uint32_t flags = TZIC_SR(n);

        TZIC_FCR(n) = flags;
        g_flags[n - 1u] |= flags;
    }
    (void)TZIC_SR(TZIC_REGS);
    __asm volatile("dsb");
    g_irqs++;
}

/* Turns the blocked call into a return to its Non-secure caller. The frame is
 * on the Non-secure main stack, whose block only a Non-secure address reaches. */
void BusFault_Handler(void)
{
    volatile uint32_t *frame;

    __asm volatile("mrs %0, msp_ns" : "=r"(frame));
    STEP(0x02, (uint32_t)frame < NS_STACK_TOP && frame[FRAME_PC] == SECRET_CODE_NS);
    g_fault_status = SCB_CFSR;
    SCB_CFSR = g_fault_status;
    g_faults++;
    frame[FRAME_R0] = FAULT_RESULT;
    frame[FRAME_PC] = frame[FRAME_LR] & ~1u;
    __asm volatile("dsb");
}

void HardFault_Handler(void)
{
    STOP(0x03);
}

void SecureFault_Handler(void)
{
    STOP(0x04);
}

static int only_event(uint32_t reg, uint32_t bit)
{
    uint32_t n;
    int ok;

    for (n = 0; g_irqs == 0u && n < POLL_MAX; ++n) {
    }
    ok = g_irqs == 1u;
    for (n = 1u; n <= TZIC_REGS; ++n) {
        ok = ok && g_flags[n - 1u] == (n == reg ? 1u << bit : 0u) && TZIC_SR(n) == 0u;
        g_flags[n - 1u] = 0u;
    }
    g_irqs = 0u;
    return ok;
}

static int no_event(void)
{
    uint32_t n;

    __asm volatile("dsb\n isb");
    for (n = 1u; n <= TZIC_REGS; ++n) {
        if (TZIC_SR(n) != 0u) return 0;
    }
    return g_irqs == 0u;
}

static int only_bus_fault(void)
{
    int ok = g_faults == 1u && g_fault_status == CFSR_IBUSERR && SCB_CFSR == 0u;

    g_faults = 0u;
    g_fault_status = 0u;
    return ok;
}

static uint32_t ns_call(uint32_t entry, uint32_t arg0, uint32_t arg1)
{
    register uint32_t r0 __asm("r0") = arg0;
    register uint32_t r1 __asm("r1") = arg1;
    register uint32_t r3 __asm("r3") = entry;

    __asm volatile("dsb\n isb\n blxns r3\n dsb"
                   : "+r"(r0), "+r"(r1), "+r"(r3) : : "r2", "r12", "lr", "cc", "memory");
    return r0;
}

static uint32_t ns_load(uint32_t addr)
{
    return ns_call(NS_LOAD, addr, 0u);
}

static void ns_store(uint32_t addr, uint32_t value)
{
    (void)ns_call(NS_STORE, addr, value);
}

static uint32_t ns_run_secret_code(void)
{
    return ns_call(NS_CALL, SECRET_CODE_NS | 1u, 0u);
}

static void sau_region(uint32_t index, uint32_t base, uint32_t size)
{
    SAU_RNR = index;
    SAU_RBAR = base;
    SAU_RLAR = (base + size - 0x20u) | 1u;
}

static void partition_set(uint32_t seccfgr)
{
    PART_SECCFGR = seccfgr;
    (void)PART_SECCFGR;
    __asm volatile("dsb\n isb");
}

static void setup(void)
{
    uint32_t n;

    RCC_AHB1ENR |= AHB1ENR_GTZC1EN;
    RCC_APB1ENR_TIM |= APB1ENR_TIM2EN;
    RCC_APB2ENR |= APB2ENR_SPI1EN;
    (void)RCC_APB2ENR;

    REG32(PART_S) = CODE_LOAD;
    REG32(PART_S + 4u) = CODE_STORE;
    REG32(PART_S + 8u) = CODE_CALL;
    REG32(PART_S + 12u) = CODE_CALL_END;
    SECRET = SECRET_DATA;
    SECRET_CODE = CODE_RETURN_5;
    TIM2_ARR = ARR_DATA;
    partition_set(PART_CLOSED);
    TZSC_SECCFGR1 |= TIM2SEC;
    SPI1_CFG1 = CFG1_DATA;
    TZSC_SECCFGR2 |= SPI1SEC;

    sau_region(0u, PART_NS, PART_SIZE);
    sau_region(1u, TIM2_NS_BASE, 0x400u);
    sau_region(2u, MPCBB1_NS_BASE, 0x400u);
    sau_region(3u, SPI1_NS_BASE, 0x400u);
    sau_region(4u, FLASH_NS_BASE, 0x400u);
    SAU_CTRL = 1u;
    __asm volatile("msr msp_ns, %0\n dsb\n isb" : : "r"(NS_STACK_TOP));

    SCB_SHCSR |= SHCSR_BUSFAULTENA;
    for (n = 1u; n <= TZIC_REGS; ++n) {
        TZIC_FCR(n) = 0xFFFFFFFFu;
        TZIC_IER(n) = 0xFFFFFFFFu;
    }
    nvic_enable_irq(GTZC_IRQN);
    enable_irqs();
}

static void blocked_data(void)
{
    STEP(0x10, ns_load(PART_NS) == CODE_LOAD && no_event());

    STEP(0x11, ns_load(SECRET_NS) == 0u);
    STEP(0x12, only_event(EVENT_SRAM1));
    ns_store(SECRET_NS, INTRUDER);
    STEP(0x13, only_event(EVENT_SRAM1));
    STEP(0x14, SECRET == SECRET_DATA);

    STEP(0x15, ns_load(TIM2_ARR_NS_ADDR) == 0u);
    STEP(0x16, only_event(EVENT_TIM2));
    ns_store(TIM2_ARR_NS_ADDR, INTRUDER);
    STEP(0x17, only_event(EVENT_TIM2));
    STEP(0x18, TIM2_ARR == ARR_DATA);

    STEP(0x19, ns_load(PART_SECCFGR_NS) == PART_CLOSED && no_event());
    ns_store(PART_SECCFGR_NS, 0u);
    STEP(0x1a, only_event(EVENT_MPCBB1_REG));
    STEP(0x1b, PART_SECCFGR == PART_CLOSED && no_event());

    STEP(0x1c, ns_load(SPI1_CFG1_NS_ADDR) == 0u && only_event(EVENT_SPI1));
    ns_store(SPI1_CFG1_NS_ADDR, INTRUDER);
    STEP(0x1d, only_event(EVENT_SPI1) && SPI1_CFG1 == CFG1_DATA);
    STEP(0x1e, ns_load(FLASH_SECCR_NS_ADDR) == 0u && only_event(EVENT_FLASH_REG));
    STEP(0x1f, (FLASH_SECCR & FLASH_CR_LOCK) != 0u && no_event());
}

static void blocked_fetch(void)
{
    STEP(0x20, ns_run_secret_code() == FAULT_RESULT);
    STEP(0x21, only_bus_fault());
    STEP(0x22, only_event(EVENT_SRAM1));

    partition_set(PART_OPEN);
    STEP(0x23, ns_run_secret_code() == 5u);
    STEP(0x24, ns_load(SECRET_NS) == SECRET_DATA);
    STEP(0x25, g_faults == 0u && no_event());

    partition_set(PART_CLOSED);
    STEP(0x26, ns_run_secret_code() == FAULT_RESULT);
    STEP(0x27, only_bus_fault());
    STEP(0x28, only_event(EVENT_SRAM1));
}

static void locked_partition(void)
{
    MPCBB1_CFGLOCK1 = 1u << PART_WORD;
    TZSC_CR = TZSC_LCK;
    STEP(0x30, MPCBB1_CFGLOCK1 == 1u << PART_WORD && TZSC_CR == TZSC_LCK);

    partition_set(0u);
    TZSC_SECCFGR1 = 0u;
    STEP(0x31, PART_SECCFGR == PART_CLOSED);
    STEP(0x32, TZSC_SECCFGR1 == TIM2SEC);
    MPCBB1_CFGLOCK1 = 0u;
    TZSC_CR = 0u;
    STEP(0x33, MPCBB1_CFGLOCK1 == 1u << PART_WORD && TZSC_CR == TZSC_LCK);
    STEP(0x34, no_event());

    STEP(0x35, ns_load(SECRET_NS) == 0u && only_event(EVENT_SRAM1));
    STEP(0x36, ns_load(TIM2_ARR_NS_ADDR) == 0u && only_event(EVENT_TIM2));
    STEP(0x37, SECRET == SECRET_DATA && TIM2_ARR == ARR_DATA);
}

void Reset_Handler(void)
{
    crt_init();
    setup();
    blocked_data();
    blocked_fetch();
    locked_partition();
    STEP(0x40, g_faults == 0u && no_event());
    test_pass();
}
