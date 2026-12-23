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

#ifndef M33MU_STM32_RTC_H
#define M33MU_STM32_RTC_H

#include "m33mu/backup.h"
#include "m33mu/cpu.h"
#include "m33mu/mmio.h"
#include "m33mu/nvic.h"
#include "m33mu/snapshot.h"
#include "m33mu/types.h"

#define STM32_RTC_NO_EVENT ((mm_u64)-1)

struct stm32_rtc_soc {
    const char *name;                       /* snapshot region and message prefix */
    mm_u32 base;                            /* non-secure; the secure alias is + 0x10000000 */
    int irq_ns;
    int irq_s;
    mm_u64 (*cpu_hz)(void);
    mm_bool (*clock_enabled)(void);         /* bus clock */
    mm_bool (*write_enabled)(void);         /* DBP, and the domain not held in reset */
    enum mm_sec_state (*access_sec)(mm_u32 addr);
};

struct stm32_rtc_state;

struct stm32_rtc_alias {
    struct stm32_rtc_state *s;
    mm_u32 base;
};

struct stm32_rtc_state {
    const struct stm32_rtc_soc *soc;
    struct mm_nvic *nvic;
    struct stm32_rtc_alias alias[2];

    /* Saved in snapshots and in the backup file. */
    mm_u32 tr;
    mm_u32 dr;
    mm_u32 ss;
    mm_u32 apre;                /* pulses since the last ck_apre edge */
    mm_u32 cal_acc;             /* fraction of a calibrated pulse, in 1/2^20 */
    mm_u32 icsr;                /* INIT, INITF, RSF, BIN, BCDU */
    mm_u32 prer;
    mm_u32 wutr;
    mm_u32 cr;
    mm_u32 privcfgr;
    mm_u32 seccfgr;
    mm_u32 calr;
    mm_u32 shiftr;              /* pending shift */
    mm_u32 alrmr[2];
    mm_u32 alrmssr[2];          /* SSCLR and MASKSS only */
    mm_u32 alrbinr[2];
    mm_u32 sr;
    mm_u32 or_reg;
    mm_u32 wut_count;           /* ck_wut periods left */
    mm_u32 wut_div;             /* RTCCLK pulses left in the current ck_wut period */
    mm_u32 hour_adj;            /* pending ADD1H or SUB1H, at CR positions */
    mm_u32 wait_init;           /* RTCCLK pulses left, 0 = idle; the same for each wait_ */
    mm_u32 wait_restart;
    mm_u32 wait_rsf;
    mm_u32 wait_wutwf;
    mm_u32 wait_shift;
    mm_u32 wait_recal;
    mm_u32 wpr_step[2];         /* 0: initialisation group, 1: calibration group */
    mm_u32 wpr_open[2];
    mm_u32 shadow_tr;
    mm_u32 shadow_dr;
    mm_u32 shadow_lock;         /* bit 0: TR locked, bit 1: DR locked */
    mm_u32 shadow_reset;        /* 1 from a system reset until RSF */
    mm_u32 rtc_hz;              /* 0 = stopped */

    /* Not saved. */
    mm_u64 cpu_hz;
    mm_u64 acc;                 /* fraction of an RTCCLK pulse, in 1/cpu_hz */
    mm_u64 pending;             /* CPU cycles not flushed yet */
    mm_u64 due;                 /* cycles from the last flush to the next event */
    mm_bool irq_held[2];
    mm_u32 warned;
    void (*illegal_access)(void); /* optional: a Non-secure access was refused */
};

/* Clears the whole state, sets soc and does a backup-domain reset. Comes before any
 * other call; nvic stays 0 until init. Clears illegal_access too. */
void stm32_rtc_power_on(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc);
/* Registers both aliases. Keeps the saved state. */
mm_bool stm32_rtc_init(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc,
                       struct mmio_bus *bus, struct mm_nvic *nvic);
/* VSWRST: resets the saved fields only. */
void stm32_rtc_backup_reset(struct stm32_rtc_state *s);
void stm32_rtc_system_reset(struct stm32_rtc_state *s);
/* Frequency of RTCCLK, 0 = stopped. Flushes at the old rate first. */
void stm32_rtc_set_clock(struct stm32_rtc_state *s, mm_u32 rtc_hz);
void stm32_rtc_tick(struct stm32_rtc_state *s, mm_u64 cycles);
mm_u64 stm32_rtc_cycles_until_event(const struct stm32_rtc_state *s);
/* Lets the clock run for a power-off time. */
void stm32_rtc_advance_seconds(struct stm32_rtc_state *s, mm_u64 seconds);
void stm32_rtc_set_time(struct stm32_rtc_state *s, const struct mm_rtc_time *t);
mm_bool stm32_rtc_any_secure(const struct stm32_rtc_state *s);
mm_bool stm32_rtc_save(struct stm32_rtc_state *s, struct mm_snapshot_writer *w);
/* Checks everything before it changes the state. */
mm_bool stm32_rtc_load(struct stm32_rtc_state *s, struct mm_snapshot_reader *r);

#endif /* M33MU_STM32_RTC_H */
