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

#ifndef M33MU_BACKUP_H
#define M33MU_BACKUP_H

#include "m33mu/types.h"

#define MM_BACKUP_PAYLOAD_MAX 8192u

struct mm_rtc_time {
    mm_u32 year;            /* 2001 to 2099 */
    mm_u32 month;
    mm_u32 day;
    mm_u32 hour;
    mm_u32 minute;
    mm_u32 second;
};

struct mm_backup_cfg {
    char path[1024];
    mm_u64 off_seconds;
};

enum mm_backup_read_result {
    MM_BACKUP_READ_OK = 0,
    MM_BACKUP_READ_MISSING,         /* the file does not exist */
    MM_BACKUP_READ_REJECTED
};

/* text is what follows "--rtc:start=". On failure *err names the reason. */
mm_bool mm_rtc_parse_time(const char *text, struct mm_rtc_time *out, const char **err);
/* spec is what follows "--backup:". */
mm_bool mm_backup_parse_spec(const char *spec, struct mm_backup_cfg *out, const char **err);
/* 1 = Monday to 7 = Sunday. */
mm_u32 mm_rtc_weekday(const struct mm_rtc_time *t);

enum mm_backup_read_result mm_backup_file_read(const char *path, const char *cpu,
                                               void *payload, mm_u32 capacity,
                                               mm_u32 *len_out, const char **err);
mm_bool mm_backup_file_write(const char *path, const char *cpu,
                             const void *payload, mm_u32 len);

#endif /* M33MU_BACKUP_H */
