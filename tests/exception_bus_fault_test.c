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

/* The BusFault of a refused fetch, and the SecureFault of a refused state change. */

#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>
#define main m33mu_cli_main
#include "../src/main.c"
#undef main

#define RAM           0x20000000u
#define HANDLER(n)    (0x101u + 4u * (n))
#define BUSFAULTENA   (1u << 17)
#define BUSFAULTACT   (1u << 1)
#define IBUSERR       (1u << 8)

#define CHECK(c) \
    do { \
        if (!(c)) { \
            printf("  line %d: %s\n", __LINE__, #c); \
            return 1; \
        } \
    } while (0)

static struct mm_cpu cpu;
static struct mm_memmap map;
static struct mm_scs scs;
static struct mm_nvic nvic;
static struct mmio_region regions[4];
static struct mm_target_cfg cfg;
static mm_u8 flash[0x400];
static mm_u8 ram[0x1000];

static enum mm_bus_verdict refuse_fetch(void *opaque, enum mm_access_type type,
                                        enum mm_sec_state sec, mm_u32 addr, mm_u32 size)
{
    (void)opaque;
    (void)sec;
    (void)addr;
    (void)size;
    return type == MM_ACCESS_EXEC ? MM_BUS_ERROR : MM_BUS_OK;
}

static enum mm_sec_state same_state(void *opaque, mm_u32 addr)
{
    (void)opaque;
    (void)addr;
    return MM_SECURE;
}

static void setup(enum mm_sec_state sec)
{
    mm_u32 i;

    memset(&cpu, 0, sizeof(cpu));
    memset(&cfg, 0, sizeof(cfg));
    memset(regions, 0, sizeof(regions));
    memset(ram, 0, sizeof(ram));
    for (i = 0u; i < 32u; ++i) {
        mm_u32 v = HANDLER(i);
        flash[4u * i] = (mm_u8)v;
        flash[4u * i + 1u] = (mm_u8)(v >> 8);
        flash[4u * i + 2u] = 0u;
        flash[4u * i + 3u] = 0u;
    }
    cfg.flash_size_s = sizeof(flash);
    cfg.flash_size_ns = sizeof(flash);
    cfg.ram_base_s = RAM;
    cfg.ram_size_s = sizeof(ram);
    cfg.ram_base_ns = RAM;
    cfg.ram_size_ns = sizeof(ram);
    mm_memmap_init(&map, regions, 4u);
    (void)mm_memmap_configure_flash(&map, &cfg, flash, MM_TRUE);
    (void)mm_memmap_configure_flash(&map, &cfg, flash, MM_FALSE);
    (void)mm_memmap_configure_ram(&map, &cfg, ram, MM_TRUE);
    (void)mm_memmap_configure_ram(&map, &cfg, ram, MM_FALSE);
    mm_memmap_set_bus_attr(&map, same_state, 0);
    mm_memmap_set_bus_filter(&map, refuse_fetch, 0);
    memset(&scs, 0, sizeof(scs));
    mm_scs_init(&scs, 0u);
    mm_nvic_init(&nvic);
    g_nvic0 = &nvic;
    cpu.sec_state = sec;
    cpu.mode = MM_THREAD;
    cpu.msp_s = RAM + 0x800u;
    cpu.msp_ns = RAM + 0x1000u;
    cpu.r[13] = mm_cpu_get_active_sp(&cpu);
    cpu.r[15] = 0x41u;
    cpu.xpsr = 0x01000000u;
}

/* A refused fetch at 0x40 enters exception exc in state sec. */
static mm_bool fetch_enters(mm_u32 exc, enum mm_sec_state sec)
{
    mm_u32 v;

    if (mm_memmap_fetch_read16(&map, cpu.sec_state, 0x40u, &v) ||
        !raise_mem_fault(&cpu, &map, &scs, 0x40u, cpu.xpsr, 0x40u, MM_TRUE)) {
        return MM_FALSE;
    }
    if (cpu.sec_state != sec || (cpu.xpsr & 0x1FFu) != exc || (cpu.r[15] | 1u) != HANDLER(exc)) {
        printf("  exception %lu, state %d, pc 0x%08lx\n", (unsigned long)(cpu.xpsr & 0x1FFu),
               (int)cpu.sec_state, (unsigned long)cpu.r[15]);
        return MM_FALSE;
    }
    return MM_TRUE;
}

static int test_bus_fault_target(void)
{
    int s;

    for (s = 0; s < 2; ++s) {
        enum mm_sec_state from = s == 0 ? MM_SECURE : MM_NONSECURE;

        setup(from);
        scs.shcsr_s = BUSFAULTENA;
        CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_SECURE));
        CHECK((scs.cfsr_s & 0xFF00u) == IBUSERR && scs.cfsr_ns == 0u && scs.hfsr == 0u);
        CHECK((scs.shcsr_s & BUSFAULTACT) != 0u);

        setup(from);
        scs.aircr_s |= AIRCR_BFHFNMINS;
        scs.shcsr_ns = BUSFAULTENA;
        CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_NONSECURE));
        CHECK((scs.cfsr_ns & 0xFF00u) == IBUSERR && scs.cfsr_s == 0u);
        CHECK((scs.shcsr_ns & BUSFAULTACT) != 0u);

        /* The bit that Secure code sees is the same one. */
        setup(from);
        scs.aircr_s |= AIRCR_BFHFNMINS;
        scs.shcsr_s = BUSFAULTENA;
        CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_NONSECURE));

        /* Non-secure code cannot enable it while the fault is Secure. */
        setup(from);
        scs.shcsr_ns = BUSFAULTENA;
        CHECK(fetch_enters(MM_VECT_HARDFAULT, MM_SECURE));
        CHECK((scs.cfsr_s & 0xFF00u) == IBUSERR && (scs.hfsr & (1u << 30)) != 0u);

        setup(from);
        scs.aircr_s |= AIRCR_BFHFNMINS;
        CHECK(fetch_enters(MM_VECT_HARDFAULT, MM_NONSECURE));
    }
    return 0;
}

static int test_bus_fault_escalation(void)
{
    size_t i;

    setup(MM_SECURE);
    CHECK(!mm_execution_irq_fault_can_preempt(0, &scs, &nvic, MM_SECURE, MM_VECT_BUSFAULT));
    CHECK(mm_execution_irq_fault_can_preempt(&cpu, &scs, &nvic, MM_SECURE, MM_VECT_BUSFAULT));
    /* Only the mask bank of the BusFault target security domain applies. */
    for (i = 0u; i < 4u; ++i) {
        mm_bool same_domain_masked;

        setup(MM_NONSECURE);
        scs.shcsr_s = BUSFAULTENA;
        cpu.primask_s = i == 0u;
        cpu.primask_ns = i == 1u;
        cpu.faultmask_s = i == 2u;
        cpu.faultmask_ns = i == 3u;
        same_domain_masked = (i == 0u || i == 2u);
        CHECK(fetch_enters(same_domain_masked ? MM_VECT_HARDFAULT : MM_VECT_BUSFAULT, MM_SECURE));

        setup(MM_SECURE);
        scs.aircr_s |= AIRCR_BFHFNMINS;
        scs.shcsr_ns = BUSFAULTENA;
        cpu.primask_s = i == 0u;
        cpu.primask_ns = i == 1u;
        cpu.faultmask_s = i == 2u;
        cpu.faultmask_ns = i == 3u;
        same_domain_masked = (i == 1u || i == 3u);
        CHECK(fetch_enters(same_domain_masked ? MM_VECT_HARDFAULT : MM_VECT_BUSFAULT, MM_NONSECURE));
    }

    setup(MM_SECURE);
    scs.shcsr_s = BUSFAULTENA;
    scs.shpr1_s = 0x8000u;
    cpu.basepri_s = 0x40u;
    CHECK(fetch_enters(MM_VECT_HARDFAULT, MM_SECURE));
    setup(MM_SECURE);
    scs.shcsr_s = BUSFAULTENA;
    scs.shpr1_s = 0x2000u;
    cpu.basepri_s = 0x40u;
    CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_SECURE));

    /* In the handler of interrupt 3: the priority decides. */
    for (i = 0u; i < 2u; ++i) {
        setup(MM_SECURE);
        scs.shcsr_s = BUSFAULTENA;
        scs.shpr1_s = i == 0u ? 0x2000u : 0x8000u;
        cpu.mode = MM_HANDLER;
        cpu.xpsr |= 16u + 3u;
        nvic.priority[3] = 0x40u;
        CHECK(fetch_enters(i == 0u ? MM_VECT_BUSFAULT : MM_VECT_HARDFAULT, MM_SECURE));
    }

    /* Cross-domain priority grouping: pending BusFault uses target domain's PRIGROUP. */
    for (i = 0u; i < 2u; ++i) {
        setup(MM_NONSECURE);
        scs.shcsr_s = BUSFAULTENA;
        scs.shpr1_s = 0x5000u;
        scs.aircr_ns = (5u << 8); /* current preempt: 0x50 & 0xC0 = 0x40 */
        scs.aircr_s = ((i == 0u ? 6u : 5u) << 8); /* pending preempt: 0x00 vs 0x40 */
        cpu.mode = MM_HANDLER;
        cpu.xpsr |= 16u + 3u;
        nvic.priority[3] = 0x50u;
        CHECK(fetch_enters(i == 0u ? MM_VECT_BUSFAULT : MM_VECT_HARDFAULT, MM_SECURE));
    }
    return 0;
}

/* The marker of a refused fetch does not outlive the fault. */
static int test_marker(void)
{
    setup(MM_SECURE);
    scs.shcsr_s = BUSFAULTENA;
    CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_SECURE));
    CHECK(!mm_memmap_take_bus_error());
    setup(MM_SECURE);
    scs.shcsr_s = BUSFAULTENA | (1u << 16);
    CHECK(raise_mem_fault(&cpu, &map, &scs, 0x40u, cpu.xpsr, 0x40u, MM_TRUE));
    CHECK((cpu.xpsr & 0x1FFu) == MM_VECT_MEMMANAGE && (scs.cfsr_s & 0xFF00u) == 0u);
    setup(MM_SECURE);
    scs.shcsr_s = BUSFAULTENA;
    scs.securefault_pending = MM_TRUE;
    CHECK(fetch_enters(MM_VECT_BUSFAULT, MM_SECURE));
    return 0;
}

/* SPSEL of the state that does not take the HardFault belongs to its thread. */
static int test_hard_fault_spsel(void)
{
    setup(MM_NONSECURE);
    cpu.control_s = 2u;
    CHECK(fetch_enters(MM_VECT_HARDFAULT, MM_SECURE) && cpu.control_s == 2u);
    setup(MM_SECURE);
    cpu.control_s = 2u;
    cpu.psp_s = RAM + 0x400u;
    cpu.r[13] = cpu.psp_s;
    CHECK(fetch_enters(MM_VECT_HARDFAULT, MM_SECURE) && cpu.control_s == 0u);
    return 0;
}

static enum mm_exec_status execute(mm_u32 insn, mm_u8 len)
{
    struct mm_gdb_stub gdb;
    struct mm_execute_ctx ctx;
    struct mm_fetch_result fetch;
    struct mm_decoded dec;
    mm_u8 it[3] = { 0u, 0u, 0u };
    mm_bool done = MM_FALSE;

    memset(&gdb, 0, sizeof(gdb));
    memset(&ctx, 0, sizeof(ctx));
    memset(&fetch, 0, sizeof(fetch));
    fetch.pc_fetch = cpu.r[15] & ~1u;
    fetch.insn = insn;
    fetch.len = len;
    dec = mm_decode_t32(&fetch);
    cpu.r[15] = (fetch.pc_fetch + len) | 1u;
    ctx.cpu = &cpu;
    ctx.map = &map;
    ctx.scs = &scs;
    ctx.gdb = &gdb;
    ctx.fetch = &fetch;
    ctx.dec = &dec;
    ctx.it_pattern = &it[0];
    ctx.it_remaining = &it[1];
    ctx.it_cond = &it[2];
    ctx.done = &done;
    ctx.raise_mem_fault = raise_mem_fault;
    return mm_execute_decoded(&ctx);
}

static mm_u32 stacked_pc(void)
{
    mm_u32 v = 0u;

    (void)mm_memmap_read(&map, MM_SECURE, cpu.msp_s + 24u, 4u, &v);
    return v;
}

/* bxns r3 and blxns r3 to an address that the SAU calls Secure. */
static int test_refused_state_change(void)
{
    static const mm_u32 insns[] = { 0x471Cu, 0x479Cu };
    size_t i;

    for (i = 0u; i < 2u; ++i) {
        setup(MM_SECURE);
        cpu.r[3] = 0x80u;
        cpu.r[14] = 0x55u;
        CHECK(execute(insns[i], 2u) == MM_EXEC_CONTINUE);
        CHECK((cpu.xpsr & 0x1FFu) == MM_VECT_SECUREFAULT && cpu.sec_state == MM_SECURE);
        CHECK(!scs.securefault_pending && scs.sau_sfsr != 0u && stacked_pc() == 0x40u);

        setup(MM_SECURE);
        scs.sau_ctrl = 3u;
        cpu.r[3] = 0x80u;
        CHECK(execute(insns[i], 2u) == MM_EXEC_OK);
        CHECK(cpu.sec_state == MM_NONSECURE && cpu.mode == MM_THREAD && scs.sau_sfsr == 0u);
    }
    return 0;
}

int main(void)
{
    static int (*const tests[])(void) = {
        test_bus_fault_target, test_bus_fault_escalation, test_marker, test_hard_fault_spsel,
        test_refused_state_change
    };
    int failures = 0;
    size_t i;

    for (i = 0u; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (tests[i]() != 0) {
            printf("FAIL: test %u\n", (unsigned)i);
            failures++;
        }
    }
    if (failures == 0) {
        printf("exception_bus_fault_test: ok\n");
    }
    return failures != 0;
}
