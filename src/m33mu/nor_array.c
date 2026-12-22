/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m33mu/nor_array.h"

static void nor_array_mark(struct mm_nor_array *a, mm_u32 lo, mm_u32 hi)
{
    if (a->dirty_lo >= a->dirty_hi) {
        a->dirty_lo = lo;
        a->dirty_hi = hi;
        return;
    }
    if (lo < a->dirty_lo) {
        a->dirty_lo = lo;
    }
    if (hi > a->dirty_hi) {
        a->dirty_hi = hi;
    }
}

mm_bool mm_nor_array_open(struct mm_nor_array *a, const char *path, mm_u32 size,
                          const char *tag)
{
    FILE *f;
    size_t len;
    size_t got = 0;

    if (a == 0) {
        return MM_FALSE;
    }
    memset(a, 0, sizeof(*a));
    a->tag = (tag != 0) ? tag : "nor";
    a->size = size;
    if (path != 0) {
        len = strlen(path);
        if (len >= sizeof(a->path)) {
            len = sizeof(a->path) - 1u;
        }
        memcpy(a->path, path, len);
    }
    if (size == 0u) {
        return MM_FALSE;
    }
    a->data = (mm_u8 *)malloc((size_t)size);
    if (a->data == 0) {
        fprintf(stderr, "%s: out of memory\n", a->tag);
        return MM_FALSE;
    }
    memset(a->data, 0xFF, (size_t)size);
    if (a->path[0] == '\0') {
        return MM_TRUE;
    }
    f = fopen(a->path, "rb");
    if (f != 0) {
        got = fread(a->data, 1u, (size_t)size, f);
        fclose(f);
    }
    if (got < (size_t)size) {
        nor_array_mark(a, 0u, size);
        a->whole_image = MM_TRUE;
        mm_nor_array_sync(a);
        a->whole_image = MM_FALSE;
    }
    return MM_TRUE;
}

void mm_nor_array_close(struct mm_nor_array *a)
{
    if (a == 0) {
        return;
    }
    mm_nor_array_sync(a);
    free(a->data);
    a->data = 0;
}

void mm_nor_array_sync(struct mm_nor_array *a)
{
    FILE *f = 0;
    mm_u32 lo = 0u;
    mm_u32 hi;

    if (a == 0 || a->data == 0 || a->dirty_lo >= a->dirty_hi) {
        return;
    }
    if (a->path[0] != '\0') {
        hi = a->size;
        if (!a->whole_image) {
            f = fopen(a->path, "r+b");
        }
        if (f != 0) {
            lo = a->dirty_lo;
            hi = a->dirty_hi;
        } else {
            f = fopen(a->path, "wb");
        }
        if (f == 0) {
            fprintf(stderr, "%s: failed to open %s for write\n", a->tag, a->path);
            return;
        }
        if (fseek(f, (long)lo, SEEK_SET) != 0 ||
            fwrite(a->data + lo, 1u, (size_t)(hi - lo), f) != (size_t)(hi - lo)) {
            fprintf(stderr, "%s: short write for %s\n", a->tag, a->path);
        }
        fclose(f);
    }
    a->dirty_lo = 0u;
    a->dirty_hi = 0u;
}

mm_u8 mm_nor_array_read(const struct mm_nor_array *a, mm_u32 addr)
{
    if (a == 0 || a->data == 0 || a->size == 0u) {
        return 0xFFu;
    }
    return a->data[addr % a->size];
}

void mm_nor_array_program(struct mm_nor_array *a, mm_u32 addr, mm_u8 value)
{
    mm_u32 idx;
    mm_u8 next;

    if (a == 0 || a->data == 0 || a->size == 0u) {
        return;
    }
    idx = addr % a->size;
    next = (mm_u8)(a->data[idx] & value);
    if (next != a->data[idx]) {
        a->data[idx] = next;
        nor_array_mark(a, idx, idx + 1u);
    }
}

void mm_nor_array_erase(struct mm_nor_array *a, mm_u32 addr, mm_u32 len)
{
    mm_u32 end;

    if (a == 0 || a->data == 0 || len == 0u) {
        return;
    }
    end = addr + len;
    if (end < addr || addr >= a->size) {
        return;
    }
    if (end > a->size) {
        end = a->size;
    }
    memset(a->data + addr, 0xFF, (size_t)(end - addr));
    nor_array_mark(a, addr, end);
}

/* log2 rounded down, 0 for size 0; the JEDEC capacity byte. */
mm_u8 mm_nor_array_log2(mm_u32 size)
{
    mm_u8 code = 0u;

    while (size > 1u) {
        size >>= 1;
        code++;
    }
    return code;
}
