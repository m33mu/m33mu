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

#include <stdio.h>
#include <string.h>
#include "m33mu/mem_prot.h"
#include "m33mu/memmap.h"
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/octospi_dev.h"
#include "stm32_octospi.h"
#include "stm32h5_mmio.h"
#include "stm32h5_octospi.h"

#define SEC_ALIAS          0x10000000u
#define OSPIM_BASE         0x47003400u
#define OSPIM_SIZE         0x400u
#define DLYB1_BASE         0x4600F000u
#define DLYB_STRIDE        0x400u
#define WINDOW1            0x90000000u
#define WINDOW2            0x70000000u

#define RCC_AHB4ENR        0x94u
#define AHB4_OCTOSPI1      (1u << 20)   /* same position in AHB4RSTR */
#define AHB4_OSPIM         (1u << 22)
#define TZSC_SECCFGR3      0x18u
#define TZSC_OCTOSPI1SEC   (1u << 24)
#define TZSC_OSPIMSEC      (1u << 5)

#define TZSC_MPCWM1        0x40u
#define TZSC_MPCWM5        0x80u
#define MPCWM_CFGR_SREN    (1u << 0)
#define MPCWM_CFGR_SEC     (1u << 8)
#define MPCWM_GRANULE      0x20000u

#define OSPIM_CR_MUXEN     (1u << 0)
#define OSPIM_CR_MODE      (1u << 1)
#define OSPIM_CR_OVR_EN    (1u << 4)
#define OSPIM_CR_OVR_O1    (1u << 5)
#define OSPIM_CR_MASK      0x00FF0073u

#define DLYB_CR            0x0u
#define DLYB_CFGR          0x4u
#define DLYB_CR_SEN        (1u << 1)
#define DLYB_CR_MASK       0x3u
#define DLYB_CFGR_MASK     0x00007F0Fu
#define DLYB_LOCKED        0x83FF0000u  /* LNGF = 1, LNG = 0x3FF */

#define WARN_MPCWM_NS      (1u << 0)
#define WARN_NCS2          (1u << 1)
#define WARN_MPCWM_S       (1u << 2)

struct dlyb_state {
    mm_u32 cr;
    mm_u32 cfgr;
};

static struct stm32_octospi_state g_inst[2];
static mm_u32 g_count;
static mm_u32 g_ospim_cr;
static struct dlyb_state g_dlyb[2];
static mm_u32 g_warned[2];

static mm_bool ahb4_clock_on(mm_u32 bit)
{
    mm_u32 enr = stm32h5_rcc_regs()[RCC_AHB4ENR / 4u] |
                 stm32h5_rcc_secure_regs()[RCC_AHB4ENR / 4u];
    return (enr & bit) != 0u ? MM_TRUE : MM_FALSE;
}

static mm_bool tzsc_allows(mm_u32 bit)
{
    if ((stm32h5_tzsc_regs()[TZSC_SECCFGR3 / 4u] & bit) != 0u &&
        mmio_active_sec() == MM_NONSECURE) {
        return MM_FALSE;
    }
    return MM_TRUE;
}

static mm_bool octospi_clock_enabled(mm_u32 index)
{
    return ahb4_clock_on(AHB4_OCTOSPI1 << index);
}

static mm_bool octospi_access_allowed(mm_u32 index)
{
    return tzsc_allows(TZSC_OCTOSPI1SEC << index);
}

static mm_u32 octospi_routed_ncs(mm_u32 index, mm_u32 ncs)
{
    if ((g_ospim_cr & OSPIM_CR_OVR_EN) == 0u) {
        return ncs;
    }
    return (g_ospim_cr & (OSPIM_CR_OVR_O1 << index)) != 0u ? 1u : 0u;
}

static int octospi_port(mm_u32 index)
{
    mm_u32 mode = (g_ospim_cr & OSPIM_CR_MODE) != 0u ? 1u : 0u;

    if ((g_ospim_cr & OSPIM_CR_MUXEN) != 0u) {
        return (int)mode + 1;
    }
    return (int)(index ^ mode) + 1;
}

static const struct mm_octospi_dev *octospi_device(mm_u32 index, mm_u32 ncs)
{
    if (octospi_routed_ncs(index, ncs) != 0u) {
        return 0;
    }
    return mm_octospi_dev_get(octospi_port(index));
}

static void octospi_acquire(mm_u32 index, mm_u32 ncs)
{
    if ((g_ospim_cr & OSPIM_CR_MUXEN) != 0u && g_count > 1u) {
        stm32_octospi_release(&g_inst[index ^ 1u]);
    }
    if (octospi_routed_ncs(index, ncs) != 0u && (g_warned[index] & WARN_NCS2) == 0u) {
        g_warned[index] |= WARN_NCS2;
        fprintf(stderr, "[OCTOSPI%u] warning: NCS2 selected, but devices are on NCS1\n",
                (unsigned)index + 1u);
    }
}

static void warn_window(mm_u32 index, mm_u32 bit, mm_u32 mpcwm, const char *text)
{
    if ((g_warned[index] & bit) != 0u) {
        return;
    }
    g_warned[index] |= bit;
    fprintf(stderr, "[OCTOSPI%u] warning: GTZC MPCWM%u %s\n", (unsigned)index + 1u,
            (unsigned)mpcwm, text);
}

static mm_bool mpcwm_opens(mm_u32 index, mm_u32 offset)
{
    const mm_u32 *wm = stm32h5_tzsc_regs() + (index == 0u ? TZSC_MPCWM1 : TZSC_MPCWM5) / 4u;
    mm_u32 z;

    for (z = 0; z < 2u; ++z) {
        mm_u32 cfgr = wm[z * 2u];
        mm_u32 range = wm[z * 2u + 1u];
        mm_u32 start = (range & 0x7FFu) * MPCWM_GRANULE;
        mm_u32 length = ((range >> 16) & 0xFFFu) * MPCWM_GRANULE;
        if ((cfgr & (MPCWM_CFGR_SREN | MPCWM_CFGR_SEC)) == MPCWM_CFGR_SREN &&
            offset >= start && offset - start < length) {
            return MM_TRUE;
        }
    }
    return MM_FALSE;
}

/* A closed MPCWM blocks Non-secure transactions. A Non-secure MPCBB block tells
 * TZEN = 1 firmware from a --no-tz image. */
static mm_bool octospi_window_allowed(mm_u32 index, mm_u32 offset, mm_u32 size_bytes)
{
    mm_bool nonsecure = mm_memmap_bus_sec((index == 0u ? WINDOW1 : WINDOW2) + offset) ==
                        MM_NONSECURE;
    mm_bool first = mpcwm_opens(index, offset);
    mm_bool last = mpcwm_opens(index, offset + size_bytes - 1u);
    mm_u32 mpcwm = index == 0u ? 1u : 5u;

    if (!nonsecure) {
        if (first || last) {
            warn_window(index, WARN_MPCWM_S, mpcwm,
                        "opens the range to non-secure: this secure access is illegal on hardware");
        }
        return MM_TRUE;
    }
    if ((first && last) || !stm32h5_mpcbb_any_nonsecure()) {
        return MM_TRUE;
    }
    warn_window(index, WARN_MPCWM_NS, mpcwm,
                "does not open the range: non-secure access blocked");
    return MM_FALSE;
}

static void octospi_dma_ready(void *ctx)
{
    stm32_octospi_dma_ready((struct stm32_octospi_state *)ctx);
}

static const struct stm32_octospi_soc g_soc_1port[1] = {
    {
        0u, "OCTOSPI1", 0x47001400u, WINDOW1, 78, 57u,
        0x30DF1FCFu, 0x30C000C8u, 0x071F3F0Bu, 0x001F0000u,
        octospi_clock_enabled, octospi_access_allowed, octospi_device,
        octospi_acquire, octospi_window_allowed, stm32h5_dma_request
    }
};

static const struct stm32_octospi_soc g_soc_2port[2] = {
    {
        0u, "OCTOSPI1", 0x47001400u, WINDOW1, 78, 57u,
        0x73DF1F4Fu, 0x71C00048u, 0x073F3F0Bu, 0x001F00FFu,
        octospi_clock_enabled, octospi_access_allowed, octospi_device,
        octospi_acquire, octospi_window_allowed, stm32h5_dma_request
    },
    {
        1u, "OCTOSPI2", 0x47002400u, WINDOW2, 150, 143u,
        0x73DF1F4Fu, 0x71C00048u, 0x073F3F0Bu, 0x001F00FFu,
        octospi_clock_enabled, octospi_access_allowed, octospi_device,
        octospi_acquire, octospi_window_allowed, stm32h5_dma_request
    }
};

static mm_u32 lane_mask(mm_u32 size_bytes)
{
    return size_bytes >= 4u ? 0xFFFFFFFFu : (1u << (size_bytes * 8u)) - 1u;
}

static mm_u32 lane_read(mm_u32 reg, mm_u32 offset, mm_u32 size_bytes)
{
    return (reg >> ((offset & 3u) * 8u)) & lane_mask(size_bytes);
}

static mm_u32 lane_merge(mm_u32 reg, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    mm_u32 shift = (offset & 3u) * 8u;
    mm_u32 mask = lane_mask(size_bytes) << shift;
    return (reg & ~mask) | ((value << shift) & mask);
}

static void ospim_write_cr(mm_u32 value)
{
    mm_u32 i;
    for (i = 0; i < g_count; ++i) {
        stm32_octospi_release(&g_inst[i]);
    }
    g_ospim_cr = value & OSPIM_CR_MASK;
}

static mm_bool ospim_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    (void)opaque;
    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    *value_out = 0u;
    if (offset + size_bytes <= 4u && ahb4_clock_on(AHB4_OSPIM) && tzsc_allows(TZSC_OSPIMSEC)) {
        *value_out = lane_read(g_ospim_cr, offset, size_bytes);
    }
    return MM_TRUE;
}

static mm_bool ospim_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    (void)opaque;
    if (size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if (offset + size_bytes <= 4u && ahb4_clock_on(AHB4_OSPIM) && tzsc_allows(TZSC_OSPIMSEC)) {
        ospim_write_cr(lane_merge(g_ospim_cr, offset, size_bytes, value));
    }
    return MM_TRUE;
}

static mm_bool dlyb_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    const struct dlyb_state *d = (const struct dlyb_state *)opaque;
    mm_u32 reg = 0u;

    if (value_out == 0 || size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if ((offset & ~3u) == DLYB_CR) {
        reg = d->cr;
    } else if ((offset & ~3u) == DLYB_CFGR) {
        reg = d->cfgr | ((d->cr & DLYB_CR_SEN) != 0u ? DLYB_LOCKED : 0u);
    }
    *value_out = (offset & 3u) + size_bytes > 4u ? 0u : lane_read(reg, offset, size_bytes);
    return MM_TRUE;
}

static mm_bool dlyb_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    struct dlyb_state *d = (struct dlyb_state *)opaque;

    if (size_bytes == 0u || size_bytes > 4u) {
        return MM_FALSE;
    }
    if ((offset & 3u) + size_bytes > 4u) {
        return MM_TRUE;
    }
    if ((offset & ~3u) == DLYB_CR) {
        d->cr = lane_merge(d->cr, offset, size_bytes, value) & DLYB_CR_MASK;
    } else if ((offset & ~3u) == DLYB_CFGR && (d->cr & DLYB_CR_SEN) != 0u) {
        d->cfgr = lane_merge(d->cfgr, offset, size_bytes, value) & DLYB_CFGR_MASK;
    }
    return MM_TRUE;
}

static void register_both_aliases(struct mmio_bus *bus, mm_u32 base, void *opaque,
                                  mmio_read_fn read, mmio_write_fn write)
{
    struct mmio_region reg;

    memset(&reg, 0, sizeof(reg));
    reg.base = base;
    reg.size = OSPIM_SIZE;
    reg.opaque = opaque;
    reg.read = read;
    reg.write = write;
    (void)mmio_bus_register_region(bus, &reg);
    reg.base = base + SEC_ALIAS;
    (void)mmio_bus_register_region(bus, &reg);
}

static void octospi_reset(void)
{
    mm_u32 i;
    for (i = 0; i < g_count; ++i) {
        stm32_octospi_reset(&g_inst[i]);
    }
    g_ospim_cr = 0u;
    memset(g_dlyb, 0, sizeof(g_dlyb));
    memset(g_warned, 0, sizeof(g_warned));
}

/* Runs after stm32h5_register_mmio, which resets the DMA request router. */
static void octospi_init(struct mmio_bus *bus, struct mm_nvic *nvic,
                         const struct stm32_octospi_soc *socs, mm_u32 count)
{
    mm_bool map_window = mm_octospi_dev_count() > 0u ? MM_TRUE : MM_FALSE;
    mm_u32 i;

    octospi_reset();
    g_count = count;
    mm_octospi_dev_set_clock(stm32h5_cpu_hz);
    for (i = 0; i < count; ++i) {
        stm32_octospi_init(&g_inst[i], &socs[i], bus, nvic, map_window);
        stm32h5_dma_bind(socs[i].dma_line, octospi_dma_ready, &g_inst[i]);
        register_both_aliases(bus, DLYB1_BASE + i * DLYB_STRIDE, &g_dlyb[i], dlyb_read, dlyb_write);
    }
    if (count > 1u) {
        register_both_aliases(bus, OSPIM_BASE, 0, ospim_read, ospim_write);
    }
}

static void octospi_init_1port(struct mmio_bus *bus, struct mm_nvic *nvic)
{
    octospi_init(bus, nvic, g_soc_1port, 1u);
}

static void octospi_init_2port(struct mmio_bus *bus, struct mm_nvic *nvic)
{
    octospi_init(bus, nvic, g_soc_2port, 2u);
}

/* Devices first, so that a poll sees the elapsed busy time. */
static void octospi_tick(mm_u64 cycles)
{
    mm_u32 i;
    mm_octospi_dev_tick_all(cycles);
    for (i = 0; i < g_count; ++i) {
        stm32_octospi_tick(&g_inst[i], cycles);
    }
}

static mm_u64 octospi_cycles_until_event(void)
{
    mm_u64 best = STM32_OCTOSPI_NO_EVENT;
    mm_u32 i;
    for (i = 0; i < g_count; ++i) {
        mm_u64 t = stm32_octospi_cycles_until_event(&g_inst[i]);
        if (t < best) {
            best = t;
        }
    }
    return best;
}

static mm_bool octospi_add_window(struct mm_prot_ctx *prot, mm_u32 base)
{
    const mm_u8 rw = MM_PROT_PERM_READ | MM_PROT_PERM_WRITE;
    return mm_prot_add_region(prot, base, MM_OCTOSPI_WINDOW_SIZE, rw, MM_SECURE) &&
           mm_prot_add_region(prot, base, MM_OCTOSPI_WINDOW_SIZE, rw, MM_NONSECURE);
}

static mm_bool octospi_prot_1port(struct mm_prot_ctx *prot)
{
    return octospi_add_window(prot, WINDOW1);
}

static mm_bool octospi_prot_2port(struct mm_prot_ctx *prot)
{
    return octospi_add_window(prot, WINDOW1) && octospi_add_window(prot, WINDOW2);
}

const struct mm_target_octospi_ops stm32h5_octospi_1port = {
    1u,
    { WINDOW1, 0u },
    octospi_init_1port,
    octospi_reset,
    octospi_tick,
    octospi_cycles_until_event,
    octospi_prot_1port
};

const struct mm_target_octospi_ops stm32h5_octospi_2port = {
    2u,
    { WINDOW1, WINDOW2 },
    octospi_init_2port,
    octospi_reset,
    octospi_tick,
    octospi_cycles_until_event,
    octospi_prot_2port
};

void stm32h5_octospi_rcc_reset(mm_u32 ahb4rstr)
{
    mm_u32 i;
    for (i = 0; i < g_count; ++i) {
        if ((ahb4rstr & (AHB4_OCTOSPI1 << i)) != 0u) {
            stm32_octospi_reset(&g_inst[i]);
        }
    }
    if (g_count > 1u && (ahb4rstr & AHB4_OSPIM) != 0u) {
        ospim_write_cr(0u);
    }
}
