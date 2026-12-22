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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "m33mu/backup.h"

#define HEADER_LEN  36u
#define PAYLOAD_LEN 9u
#define FILE_LEN    (HEADER_LEN + PAYLOAD_LEN)

static const char g_cpu[] = "stm32h5f4";
static const mm_u8 g_payload[] = "123456789";
static const mm_u8 g_image[FILE_LEN] = {
    'M', '3', '3', 'M', 'U', 'B', 'K', 'P', 1, 0, 0, 0,
    's', 't', 'm', '3', '2', 'h', '5', 'f', '4', 0, 0, 0, 0, 0, 0, 0,
    9, 0, 0, 0, 0x29, 0x73, 0xC5, 0xFE,
    '1', '2', '3', '4', '5', '6', '7', '8', '9'
};

static char g_dir[] = "/tmp/m33mu_backup_XXXXXX";
static char g_path[64];
static char g_tmp_path[72];

static int time_rejected(const char *text, const char *reason)
{
    struct mm_rtc_time t;
    const char *err = 0;
    if (mm_rtc_parse_time(text, &t, &err) || err == 0 || strcmp(err, reason) != 0) {
        printf("time \"%s\": %s\n", text, err != 0 ? err : "accepted");
        return 1;
    }
    return 0;
}

static int time_accepted(const char *text, mm_u32 year, mm_u32 month, mm_u32 day,
                         mm_u32 hour, mm_u32 minute, mm_u32 second)
{
    struct mm_rtc_time t;
    const char *err = 0;
    if (!mm_rtc_parse_time(text, &t, &err)) return 1;
    return (t.year == year && t.month == month && t.day == day &&
            t.hour == hour && t.minute == minute && t.second == second) ? 0 : 1;
}

static int test_time_parser(void)
{
    static const char format[] = "expected YYYY-MM-DDThh:mm:ss";
    static const char zone[] = "time zone offsets are not supported";
    static const char year[] = "year must be 2001 to 2099";
    static const char date[] = "no such date";
    static const char clock[] = "no such time";

    if (time_accepted("2026-03-01T12:34:56", 2026u, 3u, 1u, 12u, 34u, 56u)) return 1;
    if (time_accepted("2026-03-01T12:34:56Z", 2026u, 3u, 1u, 12u, 34u, 56u)) return 1;
    if (time_accepted("2001-01-01T00:00:00", 2001u, 1u, 1u, 0u, 0u, 0u)) return 1;
    if (time_accepted("2099-12-31T23:59:59", 2099u, 12u, 31u, 23u, 59u, 59u)) return 1;
    if (time_accepted("2028-02-29T00:00:00", 2028u, 2u, 29u, 0u, 0u, 0u)) return 1;

    if (time_rejected("", format)) return 1;
    if (time_rejected("2026-03-01", format)) return 1;
    if (time_rejected("2026-03-01 12:34:56", format)) return 1;
    if (time_rejected("2026-3-01T12:34:56", format)) return 1;
    if (time_rejected("2026-03-01T12:34:5", format)) return 1;
    if (time_rejected("2026-03-01T12:34:56.5", format)) return 1;
    if (time_rejected("2026-03-01T12:34:56ZZ", format)) return 1;
    if (time_rejected(" 2026-03-01T12:34:56", format)) return 1;
    if (time_rejected("2026-03-01T12:34:56+02:00", zone)) return 1;
    if (time_rejected("2026-03-01T12:34:56-05:00", zone)) return 1;
    if (time_rejected("2000-03-01T12:34:56", year)) return 1;
    if (time_rejected("2100-03-01T12:34:56", year)) return 1;
    if (time_rejected("2026-00-01T12:34:56", date)) return 1;
    if (time_rejected("2026-13-01T12:34:56", date)) return 1;
    if (time_rejected("2026-03-00T12:34:56", date)) return 1;
    if (time_rejected("2026-04-31T12:34:56", date)) return 1;
    if (time_rejected("2026-02-29T12:34:56", date)) return 1;
    if (time_rejected("2026-03-01T24:00:00", clock)) return 1;
    if (time_rejected("2026-03-01T12:60:00", clock)) return 1;
    if (time_rejected("2026-03-01T12:34:60", clock)) return 1;
    return 0;
}

static mm_u32 weekday(mm_u32 year, mm_u32 month, mm_u32 day)
{
    struct mm_rtc_time t;
    memset(&t, 0, sizeof(t));
    t.year = year;
    t.month = month;
    t.day = day;
    return mm_rtc_weekday(&t);
}

static int test_weekday(void)
{
    if (weekday(2001u, 1u, 1u) != 1u) return 1;
    if (weekday(2024u, 2u, 29u) != 4u) return 1;
    if (weekday(2024u, 3u, 1u) != 5u) return 1;
    if (weekday(2026u, 3u, 1u) != 7u) return 1;
    if (weekday(2026u, 12u, 22u) != 2u) return 1;
    if (weekday(2099u, 12u, 31u) != 4u) return 1;
    return 0;
}

static int spec_rejected(const char *spec, const char *reason)
{
    static struct mm_backup_cfg cfg;
    const char *err = 0;
    if (mm_backup_parse_spec(spec, &cfg, &err) || err == 0 || strcmp(err, reason) != 0) {
        printf("spec \"%.40s\": %s\n", spec, err != 0 ? err : "accepted");
        return 1;
    }
    return 0;
}

static int spec_accepted(const char *spec, const char *path, mm_u64 off)
{
    static struct mm_backup_cfg cfg;
    const char *err = 0;
    if (!mm_backup_parse_spec(spec, &cfg, &err)) return 1;
    return (strcmp(cfg.path, path) == 0 && cfg.off_seconds == off) ? 0 : 1;
}

static int test_spec_parser(void)
{
    static char longest[5u + 1024u + 1u];

    if (spec_accepted("file=a.bkp", "a.bkp", 0u)) return 1;
    if (spec_accepted("file=a.bkp:off=3600", "a.bkp", 3600u)) return 1;
    if (spec_accepted("file=C:/x/a:b.bkp:off=0", "C:/x/a:b.bkp", 0u)) return 1;
    if (spec_accepted("file=a:off=1:off=2", "a:off=1", 2u)) return 1;
    if (spec_accepted("file=a:off=1/b", "a:off=1/b", 0u)) return 1;
    if (spec_accepted("file=a:off=315360000", "a", 315360000u)) return 1;

    if (spec_rejected("", "unknown key")) return 1;
    if (spec_rejected("path=a", "unknown key")) return 1;
    if (spec_rejected("off=5", "unknown key")) return 1;
    if (spec_rejected("file=", "empty path")) return 1;
    if (spec_rejected("file=:off=5", "empty path")) return 1;
    if (spec_rejected("file=a:off=315360001", "bad off value")) return 1;
    if (spec_rejected("file=a:off=", "bad off value")) return 1;
    if (spec_rejected("file=a:off=1h", "bad off value")) return 1;
    if (spec_rejected("file=a:off=-1", "bad off value")) return 1;
    if (spec_rejected("file=a:off=99999999999999999999999", "bad off value")) return 1;

    memset(longest, 'x', sizeof(longest));
    memcpy(longest, "file=", 5u);
    longest[sizeof(longest) - 1u] = '\0';
    if (spec_rejected(longest, "path too long")) return 1;
    longest[sizeof(longest) - 2u] = '\0';
    if (spec_accepted(longest, longest + 5, 0u)) return 1;
    return 0;
}

static int put_file(const char *path, const mm_u8 *data, size_t len)
{
    FILE *f = fopen(path, "wb");
    size_t put;
    if (f == 0) return 1;
    put = fwrite(data, 1u, len, f);
    if (fclose(f) != 0) return 1;
    return put == len ? 0 : 1;
}

static int file_is(const char *path, const mm_u8 *data, size_t len)
{
    mm_u8 buf[128];
    FILE *f = fopen(path, "rb");
    size_t got;
    if (f == 0) return 0;
    got = fread(buf, 1u, sizeof(buf), f);
    (void)fclose(f);
    return (got == len && memcmp(buf, data, len) == 0) ? 1 : 0;
}

static int exists(const char *path)
{
    struct stat st;
    return stat(path, &st) == 0 ? 1 : 0;
}

static int file_rejected(const mm_u8 *data, size_t len, mm_u32 capacity, const char *reason)
{
    mm_u8 out[64];
    mm_u32 out_len = 0u;
    const char *err = 0;
    if (put_file(g_path, data, len)) return 1;
    if (mm_backup_file_read(g_path, g_cpu, out, capacity, &out_len, &err) !=
        MM_BACKUP_READ_REJECTED || err == 0 || strcmp(err, reason) != 0) {
        printf("expected \"%s\", got \"%s\"\n", reason, err != 0 ? err : "accepted");
        return 1;
    }
    return file_is(g_path, data, len) ? 0 : 1;
}

static int byte_rejected(mm_u32 off, mm_u8 value, const char *reason)
{
    mm_u8 bad[FILE_LEN];
    memcpy(bad, g_image, sizeof(bad));
    bad[off] = value;
    return file_rejected(bad, sizeof(bad), 64u, reason);
}

static int test_file_roundtrip(void)
{
    mm_u8 out[64];
    mm_u32 len = 0u;
    const char *err = 0;

    (void)unlink(g_path);
    if (mm_backup_file_read(g_path, g_cpu, out, sizeof(out), &len, &err) !=
        MM_BACKUP_READ_MISSING) return 1;
    if (!mm_backup_file_write(g_path, g_cpu, g_payload, PAYLOAD_LEN)) return 1;
    if (!file_is(g_path, g_image, sizeof(g_image)) || exists(g_tmp_path)) return 1;
    if (mm_backup_file_read(g_path, g_cpu, out, PAYLOAD_LEN, &len, &err) !=
        MM_BACKUP_READ_OK) return 1;
    if (len != PAYLOAD_LEN || memcmp(out, g_payload, PAYLOAD_LEN) != 0) return 1;
    return 0;
}

static int test_file_rejects(void)
{
    mm_u8 longer[FILE_LEN + 1u];

    if (file_rejected(g_image, 0u, 64u, "not a backup file")) return 1;
    if (file_rejected(g_image, 7u, 64u, "not a backup file")) return 1;
    if (file_rejected(g_image, 8u, 64u, "truncated")) return 1;
    if (file_rejected(g_image, HEADER_LEN - 1u, 64u, "truncated")) return 1;
    if (file_rejected(g_image, HEADER_LEN, 64u, "truncated")) return 1;
    if (file_rejected(g_image, FILE_LEN - 1u, 64u, "truncated")) return 1;
    if (file_rejected(g_image, FILE_LEN, PAYLOAD_LEN - 1u, "invalid contents")) return 1;
    memcpy(longer, g_image, FILE_LEN);
    longer[FILE_LEN] = 0u;
    if (file_rejected(longer, sizeof(longer), 64u, "invalid contents")) return 1;

    if (byte_rejected(0u, 'X', "not a backup file")) return 1;
    if (byte_rejected(8u, 2u, "unsupported version")) return 1;
    if (byte_rejected(20u, '5', "made for CPU stm32h5f5")) return 1;
    if (byte_rejected(32u, 0u, "checksum mismatch")) return 1;
    if (byte_rejected(FILE_LEN - 1u, '8', "checksum mismatch")) return 1;
    return 0;
}

static int test_file_unreadable(void)
{
    mm_u8 out[64];
    mm_u32 len = 0u;
    const char *err = 0;

    if (mm_backup_file_read(g_dir, g_cpu, out, sizeof(out), &len, &err) !=
        MM_BACKUP_READ_REJECTED) return 1;
    return (err != 0 && strcmp(err, "cannot be read") == 0) ? 0 : 1;
}

static int test_file_write_errors(void)
{
    static const mm_u8 stale[] = "stale";
    char nodir[96];
    int rc;

    if (put_file(g_path, stale, sizeof(stale)) || put_file(g_tmp_path, g_image, 40u)) return 1;
    if (!mm_backup_file_write(g_path, g_cpu, g_payload, PAYLOAD_LEN)) return 1;
    if (!file_is(g_path, g_image, sizeof(g_image)) || exists(g_tmp_path)) return 1;

    (void)snprintf(nodir, sizeof(nodir), "%s/none/a.bkp", g_dir);
    if (mm_backup_file_write(nodir, g_cpu, g_payload, PAYLOAD_LEN) || exists(nodir)) return 1;

    if (mkdir(g_tmp_path, 0700) != 0) return 1;
    rc = mm_backup_file_write(g_path, g_cpu, stale, (mm_u32)sizeof(stale)) ? 1 : 0;
    if (!file_is(g_path, g_image, sizeof(g_image))) rc = 1;
    if (rmdir(g_tmp_path) != 0) return 1;
    return rc;
}

int main(void)
{
    static const struct {
        const char *name;
        int (*fn)(void);
    } tests[] = {
        { "time_parser", test_time_parser },
        { "weekday", test_weekday },
        { "spec_parser", test_spec_parser },
        { "file_roundtrip", test_file_roundtrip },
        { "file_rejects", test_file_rejects },
        { "file_unreadable", test_file_unreadable },
        { "file_write_errors", test_file_write_errors },
    };
    size_t i;
    int failures = 0;

    if (mkdtemp(g_dir) == 0) {
        perror("mkdtemp");
        return 1;
    }
    (void)snprintf(g_path, sizeof(g_path), "%s/a.bkp", g_dir);
    (void)snprintf(g_tmp_path, sizeof(g_tmp_path), "%s.tmp", g_path);
    for (i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        int rc = tests[i].fn();
        printf("%-45s %s\n", tests[i].name, rc == 0 ? "PASS" : "FAIL");
        if (rc != 0) failures++;
    }
    (void)unlink(g_path);
    (void)unlink(g_tmp_path);
    (void)rmdir(g_dir);
    return (failures == 0) ? 0 : 1;
}
