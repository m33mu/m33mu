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

#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "m33mu/backup.h"

#define FILE_MAGIC       "M33MUBKP"
#define FILE_MAGIC_LEN   8u
#define FILE_VERSION     1u
#define FILE_VERSION_OFF 8u
#define FILE_CPU_OFF     12u
#define FILE_CPU_LEN     16u
#define FILE_LEN_OFF     28u
#define FILE_CRC_OFF     32u
#define FILE_HEADER_LEN  36u

#define OFF_SECONDS_MAX 315360000u

#define TIME_PATTERN     "dddd-dd-ddTdd:dd:dd"
#define TIME_PATTERN_LEN 19u

static const char g_cannot_read[] = "cannot be read";
static const char g_truncated[] = "truncated";
static const char g_invalid[] = "invalid contents";

static mm_bool parse_fail(const char **err, const char *reason)
{
    if (err != 0) {
        *err = reason;
    }
    return MM_FALSE;
}

static mm_bool is_digit(char c)
{
    return (c >= '0' && c <= '9') ? MM_TRUE : MM_FALSE;
}

static mm_u32 digits_value(const char *text, mm_u32 count)
{
    mm_u32 v = 0u;
    mm_u32 i;
    for (i = 0; i < count; ++i) {
        v = v * 10u + (mm_u32)(text[i] - '0');
    }
    return v;
}

static mm_u32 days_in_month(mm_u32 year, mm_u32 month)
{
    static const mm_u8 days[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    if (month == 2u && (year % 4u) == 0u) {
        return 29u;
    }
    return days[month - 1u];
}

mm_bool mm_rtc_parse_time(const char *text, struct mm_rtc_time *out, const char **err)
{
    static const char format[] = "expected YYYY-MM-DDThh:mm:ss";
    struct mm_rtc_time t;
    const char *tail;
    mm_u32 i;

    if (text == 0 || out == 0) {
        return parse_fail(err, format);
    }
    for (i = 0; i < TIME_PATTERN_LEN; ++i) {
        if (TIME_PATTERN[i] == 'd' ? !is_digit(text[i]) : text[i] != TIME_PATTERN[i]) {
            return parse_fail(err, format);
        }
    }
    tail = text + TIME_PATTERN_LEN;
    if (tail[0] == '+' || tail[0] == '-') {
        return parse_fail(err, "time zone offsets are not supported");
    }
    if (strcmp(tail, "") != 0 && strcmp(tail, "Z") != 0) {
        return parse_fail(err, format);
    }

    t.year = digits_value(text, 4u);
    t.month = digits_value(text + 5, 2u);
    t.day = digits_value(text + 8, 2u);
    t.hour = digits_value(text + 11, 2u);
    t.minute = digits_value(text + 14, 2u);
    t.second = digits_value(text + 17, 2u);
    if (t.year < 2001u || t.year > 2099u) {
        return parse_fail(err, "year must be 2001 to 2099");
    }
    if (t.month < 1u || t.month > 12u || t.day < 1u || t.day > days_in_month(t.year, t.month)) {
        return parse_fail(err, "no such date");
    }
    if (t.hour > 23u || t.minute > 59u || t.second > 59u) {
        return parse_fail(err, "no such time");
    }
    *out = t;
    return MM_TRUE;
}

/* Sakamoto's method, 0 = Sunday. */
mm_u32 mm_rtc_weekday(const struct mm_rtc_time *t)
{
    static const mm_u8 month_offset[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    mm_u32 y = t->month < 3u ? t->year - 1u : t->year;
    mm_u32 wd = (y + y / 4u - y / 100u + y / 400u + month_offset[t->month - 1u] + t->day) % 7u;
    return wd == 0u ? 7u : wd;
}

static mm_bool all_digits(const char *text)
{
    if (*text == '\0') {
        return MM_FALSE;
    }
    for (; *text != '\0'; ++text) {
        if (!is_digit(*text)) {
            return MM_FALSE;
        }
    }
    return MM_TRUE;
}

mm_bool mm_backup_parse_spec(const char *spec, struct mm_backup_cfg *out, const char **err)
{
    static const char key[] = "file=";
    static const char off_key[] = ":off=";
    const char *path;
    const char *last = 0;
    const char *p;
    size_t path_len;
    mm_u64 off = 0u;

    if (spec == 0 || out == 0 || strncmp(spec, key, sizeof(key) - 1u) != 0) {
        return parse_fail(err, "unknown key");
    }
    path = spec + sizeof(key) - 1u;
    path_len = strlen(path);
    for (p = strstr(path, off_key); p != 0; p = strstr(p + 1, off_key)) {
        last = p;
    }
    if (last != 0 && strchr(last, '/') == 0) {
        if (!all_digits(last + sizeof(off_key) - 1u)) {
            return parse_fail(err, "bad off value");
        }
        path_len = (size_t)(last - path);
        for (p = last + sizeof(off_key) - 1u; *p != '\0'; ++p) {
            off = off * 10u + (mm_u64)(*p - '0');
            if (off > OFF_SECONDS_MAX) {
                return parse_fail(err, "bad off value");
            }
        }
    }
    if (path_len == 0u) {
        return parse_fail(err, "empty path");
    }
    if (path_len >= sizeof(out->path)) {
        return parse_fail(err, "path too long");
    }
    memcpy(out->path, path, path_len);
    out->path[path_len] = '\0';
    out->off_seconds = off;
    return MM_TRUE;
}

static mm_u32 get_u32(const mm_u8 *b)
{
    return (mm_u32)b[0] | ((mm_u32)b[1] << 8) | ((mm_u32)b[2] << 16) | ((mm_u32)b[3] << 24);
}

static void put_u32(mm_u8 *b, mm_u32 v)
{
    b[0] = (mm_u8)v;
    b[1] = (mm_u8)(v >> 8);
    b[2] = (mm_u8)(v >> 16);
    b[3] = (mm_u8)(v >> 24);
}

static mm_u32 crc32_update(mm_u32 crc, const mm_u8 *data, mm_u32 len)
{
    mm_u32 i;
    mm_u32 bit;
    for (i = 0; i < len; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8u; ++bit) {
            crc = (crc & 1u) != 0u ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        }
    }
    return crc;
}

static mm_u32 file_crc(const mm_u8 *header, const void *payload, mm_u32 len)
{
    mm_u32 crc = crc32_update(0xFFFFFFFFu, header, FILE_CRC_OFF);
    return ~crc32_update(crc, (const mm_u8 *)payload, len);
}

static void put_cpu(mm_u8 *field, const char *cpu)
{
    size_t len = strlen(cpu);
    memset(field, 0, FILE_CPU_LEN);
    memcpy(field, cpu, len < FILE_CPU_LEN ? len : FILE_CPU_LEN);
}

static const char *wrong_cpu_reason(const mm_u8 *field)
{
    static char reason[sizeof("made for CPU ") + FILE_CPU_LEN];
    char name[FILE_CPU_LEN + 1u];
    mm_u32 i;
    for (i = 0; i < FILE_CPU_LEN && field[i] != 0u; ++i) {
        name[i] = (field[i] >= 0x20u && field[i] < 0x7Fu) ? (char)field[i] : '?';
    }
    name[i] = '\0';
    (void)snprintf(reason, sizeof(reason), "made for CPU %s", name);
    return reason;
}

/* Returns the reject reason, or 0 for a good file. */
static const char *read_open_file(FILE *f, const char *cpu, void *payload, mm_u32 capacity,
                                  mm_u32 *len_out)
{
    mm_u8 header[FILE_HEADER_LEN];
    mm_u8 cpu_field[FILE_CPU_LEN];
    size_t got = fread(header, 1u, sizeof(header), f);
    mm_u32 len;

    if (ferror(f)) {
        return g_cannot_read;
    }
    if (got < FILE_MAGIC_LEN || memcmp(header, FILE_MAGIC, FILE_MAGIC_LEN) != 0) {
        return "not a backup file";
    }
    if (got >= FILE_CPU_OFF && get_u32(header + FILE_VERSION_OFF) != FILE_VERSION) {
        return "unsupported version";
    }
    if (got < sizeof(header)) {
        return g_truncated;
    }
    put_cpu(cpu_field, cpu);
    if (memcmp(header + FILE_CPU_OFF, cpu_field, FILE_CPU_LEN) != 0) {
        return wrong_cpu_reason(header + FILE_CPU_OFF);
    }
    len = get_u32(header + FILE_LEN_OFF);
    if (len > capacity) {
        return g_invalid;
    }
    if (fread(payload, 1u, len, f) != len) {
        return ferror(f) ? g_cannot_read : g_truncated;
    }
    if (fgetc(f) != EOF) {
        return g_invalid;
    }
    if (file_crc(header, payload, len) != get_u32(header + FILE_CRC_OFF)) {
        return "checksum mismatch";
    }
    *len_out = len;
    return 0;
}

enum mm_backup_read_result mm_backup_file_read(const char *path, const char *cpu,
                                               void *payload, mm_u32 capacity,
                                               mm_u32 *len_out, const char **err)
{
    const char *reason;
    FILE *f = fopen(path, "rb");

    if (f == 0) {
        if (errno == ENOENT) {
            return MM_BACKUP_READ_MISSING;
        }
        (void)parse_fail(err, g_cannot_read);
        return MM_BACKUP_READ_REJECTED;
    }
    reason = read_open_file(f, cpu, payload, capacity, len_out);
    (void)fclose(f);
    if (reason != 0) {
        (void)parse_fail(err, reason);
        return MM_BACKUP_READ_REJECTED;
    }
    return MM_BACKUP_READ_OK;
}

static mm_bool write_synced(const char *path, const mm_u8 *header, const void *payload, mm_u32 len)
{
    FILE *f = fopen(path, "wb");
    mm_bool ok;
    int saved;

    if (f == 0) {
        return MM_FALSE;
    }
    ok = (fwrite(header, 1u, FILE_HEADER_LEN, f) == FILE_HEADER_LEN &&
          fwrite(payload, 1u, len, f) == len &&
          fflush(f) == 0 && fsync(fileno(f)) == 0) ? MM_TRUE : MM_FALSE;
    saved = errno;
    if (fclose(f) != 0 && ok) {
        ok = MM_FALSE;
        saved = errno;
    }
    if (!ok) {
        (void)unlink(path);
        errno = saved;
    }
    return ok;
}

mm_bool mm_backup_file_write(const char *path, const char *cpu,
                             const void *payload, mm_u32 len)
{
    static const char suffix[] = ".tmp";
    mm_u8 header[FILE_HEADER_LEN];
    size_t path_len = strlen(path);
    char *tmp = (char *)malloc(path_len + sizeof(suffix));
    mm_bool ok = MM_FALSE;

    if (tmp != 0) {
        memcpy(tmp, path, path_len);
        memcpy(tmp + path_len, suffix, sizeof(suffix));

        memcpy(header, FILE_MAGIC, FILE_MAGIC_LEN);
        put_u32(header + FILE_VERSION_OFF, FILE_VERSION);
        put_cpu(header + FILE_CPU_OFF, cpu);
        put_u32(header + FILE_LEN_OFF, len);
        put_u32(header + FILE_CRC_OFF, file_crc(header, payload, len));

        ok = write_synced(tmp, header, payload, len);
        if (ok && rename(tmp, path) != 0) {
            int saved = errno;
            (void)unlink(tmp);
            errno = saved;
            ok = MM_FALSE;
        }
    }
    if (!ok) {
        fprintf(stderr, "[BACKUP] cannot write %s: %s\n", path, strerror(errno));
    }
    free(tmp);
    return ok;
}
