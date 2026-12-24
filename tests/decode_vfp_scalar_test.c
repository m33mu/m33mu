/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

/* Single-precision VFP instructions on the S registers.  The words are the
 * same for -mcpu=cortex-m33 and cortex-m55. */

#include <stdio.h>
#include <string.h>
#include "m33mu/cpu.h"
#include "m33mu/decode.h"
#include "m33mu/fetch.h"
#include "m33mu/mem.h"

static int failures;

#define ANY 0xffu  /* field not used by the instruction */

static void check(const char *text, mm_u16 hw1, mm_u16 hw2, enum mm_op_kind want, mm_u8 rd, mm_u8 rn, mm_u8 rm)
{
    mm_u8 bytes[4];
    struct mm_mem mem;
    struct mm_cpu cpu;
    struct mm_fetch_result fetch;
    struct mm_decoded dec;

    bytes[0] = (mm_u8)(hw1 & 0xffu);
    bytes[1] = (mm_u8)(hw1 >> 8);
    bytes[2] = (mm_u8)(hw2 & 0xffu);
    bytes[3] = (mm_u8)(hw2 >> 8);
    memset(&cpu, 0, sizeof(cpu));
    cpu.r[15] = 1u;
    mem.buffer = bytes;
    mem.length = sizeof(bytes);
    mem.base = 0u;
    fetch = mm_fetch_t32(&cpu, &mem);
    dec = mm_decode_t32(&fetch);
    if (fetch.fault || dec.undefined || dec.kind != want || dec.rd != rd || (rn != ANY && dec.rn != rn) ||
        (rm != ANY && dec.rm != rm)) {
        printf("decode_vfp_scalar_test: %-30s kind %d rd %u rn %u rm %u, want kind %d rd %u\n", text, (int)dec.kind,
               (unsigned)dec.rd, (unsigned)dec.rn, (unsigned)dec.rm, (int)want, (unsigned)rd);
        failures++;
    }
}

int main(void)
{
    check("vcvt.u32.f32 s15, s15", 0xeefcu, 0x7ae7u, MM_OP_VCVT_U32_F32, 15u, ANY, 15u);
    check("vcvt.s32.f32 s15, s15", 0xeefdu, 0x7ae7u, MM_OP_VCVT_S32_F32, 15u, ANY, 15u);
    check("vcvt.f32.s32 s15, s15", 0xeef8u, 0x7ae7u, MM_OP_VCVT_F32_S32, 15u, ANY, 15u);
    check("vcvt.f32.u32 s15, s15", 0xeef8u, 0x7a67u, MM_OP_VCVT_F32_U32, 15u, ANY, 15u);
    check("vcvt.u32.f32 s0, s0", 0xeebcu, 0x0ac0u, MM_OP_VCVT_U32_F32, 0u, ANY, 0u);
    check("vadd.f32 s14, s14, s15", 0xee37u, 0x7a27u, MM_OP_VADD, 14u, 14u, 15u);
    check("vadd.f32 s15, s14, s15", 0xee77u, 0x7a27u, MM_OP_VADD, 15u, 14u, 15u);
    check("vadd.f32 s14, s14, s3", 0xee37u, 0x7a21u, MM_OP_VADD, 14u, 14u, 3u);
    check("vsub.f32 s14, s14, s15", 0xee37u, 0x7a67u, MM_OP_VSUB, 14u, 14u, 15u);
    check("vsub.f32 s14, s15, s14", 0xee37u, 0x7ac7u, MM_OP_VSUB, 14u, 15u, 14u);
    check("vmul.f32 s14, s14, s15", 0xee27u, 0x7a27u, MM_OP_VMUL, 14u, 14u, 15u);
    check("vnmul.f32 s14, s14, s15", 0xee27u, 0x7a67u, MM_OP_VNMUL_F32, 14u, 14u, 15u);
    check("vcvt.f32.s32 s15, s15, #24", 0xeefau, 0x7ac4u, MM_OP_VCVT_FIXED, 15u, ANY, ANY);
    check("vcmpe.f32 s15, #0.0", 0xeef5u, 0x7ac0u, MM_OP_VCMPE, 15u, ANY, ANY);
    if (failures == 0) printf("decode_vfp_scalar_test: ok\n");
    return failures != 0;
}
