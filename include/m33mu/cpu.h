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

#ifndef M33MU_CPU_H
#define M33MU_CPU_H

#include "m33mu/types.h"

enum mm_sec_state {
    /* Keep numeric values aligned with common debug expectations:
     *  - 0 => Non-secure
     *  - 1 => Secure
     */
    MM_NONSECURE = 0,
    MM_SECURE = 1
};

enum mm_mode {
    MM_THREAD = 0,
    MM_HANDLER = 1
};

/*
 * CPU state with banked special registers and stack pointers for Secure/Non-secure.
 * PC is r[15] and should keep bit0 set for Thumb state.
 */
struct mm_cpu {
    mm_u32 r[16];  /* r0-r15 */
    mm_u32 xpsr;

    /* DSP flags in APSR (ARMv7-M with DSP extension) */
    mm_u8 ge_flags;   /* GE[3:0] - APSR bits 19:16 for SIMD >= comparisons */
    mm_bool q_flag;   /* Q - APSR bit 27 - sticky saturation overflow */

    mm_u32 s[32];  /* s0-s31 */
    mm_u32 q[32][4];  /* MVE vector registers q0-q31, 4 x 32-bit lanes; separate from s[] */
    mm_u32 fpscr;
    mm_bool fp_active;

    enum mm_sec_state sec_state;
    enum mm_mode mode;
    mm_bool priv_s;   /* 0 = privileged, 1 = unprivileged (CONTROL.nPRIV) */
    mm_bool priv_ns;

    /* Banked stack pointers */
    mm_u32 msp_s;
    mm_u32 psp_s;
    mm_u32 msp_ns;
    mm_u32 psp_ns;

    /* MSP stack usage tracking */
    mm_u32 msp_top_s;
    mm_u32 msp_min_s;
    mm_u32 msp_top_ns;
    mm_u32 msp_min_ns;
    mm_bool msp_top_s_valid;
    mm_bool msp_top_ns_valid;

    /* PSP stack usage tracking */
    mm_u32 psp_top_s;
    mm_u32 psp_min_s;
    mm_u32 psp_top_ns;
    mm_u32 psp_min_ns;
    mm_bool psp_top_s_valid;
    mm_bool psp_top_ns_valid;

    /* Banked stack limits */
    mm_u32 msplim_s;
    mm_u32 psplim_s;
    mm_u32 msplim_ns;
    mm_u32 psplim_ns;

    /* Banked special registers */
    mm_u32 control_s;
    mm_u32 control_ns;
    mm_u32 primask_s;
    mm_u32 primask_ns;
    mm_u32 basepri_s;
    mm_u32 basepri_ns;
    mm_u32 faultmask_s;
    mm_u32 faultmask_ns;

    /* Banked vector table bases */
    mm_u32 vtor_s;
    mm_u32 vtor_ns;

    /* Exception nesting stack: record which stack pointer was used on entry
     * and its value after hardware stacking so EXC_RETURN can unstack from
     * the exact frame without guessing, even if PSP is later adjusted.
     */
#define MM_EXC_STACK_MAX 64
    mm_u32 exc_sp[MM_EXC_STACK_MAX];
    mm_bool exc_use_psp[MM_EXC_STACK_MAX];
    enum mm_sec_state exc_sec[MM_EXC_STACK_MAX];
    mm_u16 exc_num[MM_EXC_STACK_MAX];
    mm_bool exc_fp_reserved[MM_EXC_STACK_MAX];
    mm_bool exc_fp_saved[MM_EXC_STACK_MAX];
    mm_bool exc_cross_domain[MM_EXC_STACK_MAX];
    mm_u32 exc_callee_saved[MM_EXC_STACK_MAX][8];
    int exc_depth;

    /* TrustZone call stack for Secure->Non-secure BLXNS callbacks.
     * This tracks the return target security/mode and address so BX LR
     * in Non-secure state can return back to Secure deterministically.
     */
#define MM_TZ_STACK_MAX 32
    mm_u32 tz_ret_pc[MM_TZ_STACK_MAX];
    enum mm_sec_state tz_ret_sec[MM_TZ_STACK_MAX];
    enum mm_mode tz_ret_mode[MM_TZ_STACK_MAX];
    int tz_depth;

    /* Low-power hint state */
    mm_bool sleeping;   /* WFI/WFE entered */
    mm_bool sleep_wfe;  /* MM_TRUE if the last sleep hint was WFE */
    mm_bool event_reg;  /* Event register for WFE/SEV */

    /* Local exclusive monitor (LDREX/STREX pairing).
     * Minimal model: remembers the last exclusive address/size/security and
     * validates the next STREX against it. CLREX clears this state.
     */
    mm_bool excl_valid;
    enum mm_sec_state excl_sec;
    mm_u32 excl_addr;
    mm_u32 excl_size;

    /* One bit per nested VLSTM: 1 when it saved (and cleared) the Secure
     * FP context, so the matching VLLDM knows whether to restore it. */
    mm_u32 vlstm_stack;
};

/* Reset all architectural CPU state. Vector-table loading and target-specific
 * boot register seeds are applied by the caller after this base reset. */
void mm_cpu_reset(struct mm_cpu *cpu,
                  mm_u32 vtor_s,
                  mm_u32 vtor_ns,
                  mm_bool sleeping,
                  mm_bool sleep_wfe);

/* Accessors for banked SP and SPLIM based on mode and security. */
mm_u32 mm_cpu_get_active_sp(const struct mm_cpu *cpu);
void mm_cpu_set_active_sp(struct mm_cpu *cpu, mm_u32 value);
mm_u32 mm_cpu_get_active_splim(const struct mm_cpu *cpu);

mm_u32 mm_cpu_get_msp(const struct mm_cpu *cpu, enum mm_sec_state sec);
void mm_cpu_set_msp(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 value);
mm_u32 mm_cpu_get_psp(const struct mm_cpu *cpu, enum mm_sec_state sec);
void mm_cpu_set_psp(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 value);

void mm_cpu_note_msp_top(struct mm_cpu *cpu, enum mm_sec_state sec);
void mm_cpu_note_psp_top(struct mm_cpu *cpu, enum mm_sec_state sec);

mm_u32 mm_cpu_get_control(const struct mm_cpu *cpu, enum mm_sec_state sec);
void mm_cpu_set_control(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 value);

mm_u32 mm_cpu_get_vtor(const struct mm_cpu *cpu, enum mm_sec_state sec);
void mm_cpu_set_vtor(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 value);

void mm_cpu_set_mode(struct mm_cpu *cpu, enum mm_mode mode);
enum mm_mode mm_cpu_get_mode(const struct mm_cpu *cpu);
void mm_cpu_set_security(struct mm_cpu *cpu, enum mm_sec_state sec);
enum mm_sec_state mm_cpu_get_security(const struct mm_cpu *cpu);

mm_bool mm_cpu_get_privileged(const struct mm_cpu *cpu);
void mm_cpu_set_privileged(struct mm_cpu *cpu, mm_bool unprivileged);

/* Exclusive monitor helpers. */
void mm_cpu_excl_set(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 addr, mm_u32 size);
void mm_cpu_excl_clear(struct mm_cpu *cpu);
mm_bool mm_cpu_excl_check_and_clear(struct mm_cpu *cpu, enum mm_sec_state sec, mm_u32 addr, mm_u32 size);

#endif /* M33MU_CPU_H */
