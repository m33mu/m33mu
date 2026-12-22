/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_NOR_ARRAY_H
#define M33MU_NOR_ARRAY_H

#include "m33mu/types.h"

/* NOR storage: erased = 0xFF, programming only clears bits, optional file. */
struct mm_nor_array {
    mm_u8 *data;
    mm_u32 size;
    mm_u32 dirty_lo;        /* dirty range [lo, hi), empty when lo >= hi */
    mm_u32 dirty_hi;
    mm_bool whole_image;    /* sync rewrites the whole file; open clears it */
    const char *tag;        /* prefix of error messages */
    char path[256];         /* "" = memory only */
};

mm_bool mm_nor_array_open(struct mm_nor_array *a, const char *path, mm_u32 size,
                          const char *tag);
void mm_nor_array_close(struct mm_nor_array *a);      /* sync, then free */
void mm_nor_array_sync(struct mm_nor_array *a);
mm_u8 mm_nor_array_read(const struct mm_nor_array *a, mm_u32 addr);  /* addr % size */
void mm_nor_array_program(struct mm_nor_array *a, mm_u32 addr, mm_u8 value);
void mm_nor_array_erase(struct mm_nor_array *a, mm_u32 addr, mm_u32 len);
mm_u8 mm_nor_array_log2(mm_u32 size);

#endif /* M33MU_NOR_ARRAY_H */
