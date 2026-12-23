/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

/* A flash erase or program drops the translated code of the range, in both aliases. */

#include <stdio.h>
#include <string.h>
#include "m33mu/code_cache.h"
#include "m33mu/execution_state.h"
#include "m33mu/memmap.h"

#define CHECK(cond) do { if (!(cond)) { \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); return 1; } } while (0)

#define KEY1       0x45670123u
#define KEY2       0xCDEF89ABu

/* Offsets in a sector that keep the blocks in different cache slots. */
#define AT_S       0x00u
#define AT_NS      0x40u
#define AT_KEPT    0x80u

struct part {
    const char *cpu;
    mm_u32 sector;
    mm_u32 keyr;
    mm_u32 cr;
    mm_u32 program;
    mm_u32 erase;               /* sector or page 1 */
};

static const struct part g_parts[] = {
    { "stm32h563", 0x2000u, 0x50022008u, 0x5002202Cu, 1u << 1, (1u << 2) | (1u << 5) | (1u << 6) },
    { "stm32h533", 0x2000u, 0x50022008u, 0x5002202Cu, 1u << 1, (1u << 2) | (1u << 5) | (1u << 6) },
    { "stm32h5f4", 0x2000u, 0x50022008u, 0x5002202Cu, 1u << 1, (1u << 2) | (1u << 5) | (1u << 6) },
    { "stm32l552", 0x800u, 0x5002200Cu, 0x5002202Cu, 1u << 0, (1u << 1) | (1u << 3) | (1u << 16) },
    { "stm32u585", 0x2000u, 0x5002200Cu, 0x5002202Cu, 1u << 0, (1u << 1) | (1u << 3) | (1u << 16) }
};

static struct mm_execution_state g_st;

static struct mm_tb *translate(mm_u32 addr, enum mm_sec_state sec)
{
    return mm_tb_build(&g_st.code_cache, &g_st.cores[0].cpu, &g_st.map, &g_st.cores[0].scs,
                       addr, sec, MM_FALSE);
}

static int part_checks(const struct part *p)
{
    struct mm_code_cache *cc = &g_st.code_cache;
    mm_u8 *flash;
    mm_u32 s;
    mm_u32 ns;
    mm_u32 i;

    CHECK(mm_execution_state_select_target(&g_st, p->cpu));
    CHECK(mm_execution_state_allocate_storage(&g_st));
    flash = g_st.storage.flash;
    memset(flash, 0xFF, 4u * p->sector);
    for (i = 0u; i < 256u; i += 2u) {
        flash[p->sector + i] = 0x00u;
        flash[p->sector + i + 1u] = 0xBFu;
        flash[3u * p->sector + i] = 0x00u;
        flash[3u * p->sector + i + 1u] = 0xBFu;
    }
    mm_execution_state_init_memory_map(&g_st);
    CHECK(mm_execution_state_configure_memory(&g_st));
    mm_execution_state_reset_soc(&g_st);
    CHECK(mm_execution_state_register_target_mmio(&g_st));
    CHECK(mm_execution_state_bind_target_flash(&g_st, flash, g_st.target.flash_size_s, 0));
    mm_execution_state_init_code_cache(&g_st);
    s = g_st.target.flash_base_s;
    ns = g_st.target.flash_base_ns;

    CHECK(translate(s + p->sector + AT_S, MM_SECURE) != 0);
    CHECK(translate(ns + p->sector + AT_NS, MM_NONSECURE) != 0);
    CHECK(translate(s + 3u * p->sector + AT_KEPT, MM_SECURE) != 0);
    CHECK(mm_tb_lookup(cc, s + p->sector + AT_S, MM_SECURE) != 0);
    CHECK(mm_tb_lookup(cc, ns + p->sector + AT_NS, MM_NONSECURE) != 0);
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, p->keyr, 4u, KEY1));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, p->keyr, 4u, KEY2));
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, p->cr, 4u, p->erase));
    CHECK(flash[p->sector] == 0xFFu && flash[3u * p->sector] == 0x00u);
    CHECK(mm_tb_lookup(cc, s + p->sector + AT_S, MM_SECURE) == 0);
    CHECK(mm_tb_lookup(cc, ns + p->sector + AT_NS, MM_NONSECURE) == 0);
    CHECK(mm_tb_lookup(cc, s + 3u * p->sector + AT_KEPT, MM_SECURE) != 0);

    CHECK(translate(ns + p->sector + AT_NS, MM_NONSECURE) != 0);
    CHECK(mm_memmap_write(&g_st.map, MM_SECURE, p->cr, 4u, p->program));
    for (i = 0u; i < 16u; i += 4u) {
        CHECK(mm_memmap_write(&g_st.map, MM_SECURE, s + p->sector + i, 4u, 0xBF00BF00u));
    }
    CHECK(flash[p->sector + 1u] == 0xBFu);
    CHECK(mm_tb_lookup(cc, ns + p->sector + AT_NS, MM_NONSECURE) == 0);
    return 0;
}

int main(void)
{
    int failures = 0;
    size_t i;

    for (i = 0u; i < sizeof(g_parts) / sizeof(g_parts[0]); ++i) {
        memset(&g_st, 0, sizeof(g_st));
        if (!mm_execution_state_init(&g_st) || part_checks(&g_parts[i]) != 0) {
            printf("  %s\n", g_parts[i].cpu);
            failures++;
        }
        mm_execution_state_destroy(&g_st);
    }
    if (failures == 0) {
        printf("flash_erase_code_cache_test: ok\n");
    }
    return failures != 0;
}
