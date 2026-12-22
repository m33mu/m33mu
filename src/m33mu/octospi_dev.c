/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>
#include "m33mu/octospi_dev.h"
#include "octospi_dev_priv.h"

#define OCTOSPI_KB 1024u
#define OCTOSPI_MB (1024u * 1024u)
#define OCTOSPI_DEFAULT_HZ 64000000u
#define OCTOSPI_BUSY_MAX 1000u
#define OCTOSPI_NUMBER_MAX 0x100000000ull

static struct mm_octospi_dev g_dev[MM_OCTOSPI_PORTS];
static struct mm_octospi_cfg g_cfg[MM_OCTOSPI_PORTS];
static mm_bool g_present[MM_OCTOSPI_PORTS];
static mm_u64 (*g_cpu_hz)(void) = 0;

struct spec_field {
    const char *text;
    size_t len;
};

/* Returns MM_FALSE at the end of the spec. */
static mm_bool spec_next(const char **cursor, struct spec_field *out)
{
    const char *p = *cursor;

    if (p == 0) {
        return MM_FALSE;
    }
    out->text = p;
    out->len = strcspn(p, ":");
    *cursor = (p[out->len] == ':') ? p + out->len + 1 : 0;
    return MM_TRUE;
}

static mm_bool spec_is(const struct spec_field *f, const char *word)
{
    size_t n = strlen(word);

    return (f->len == n && memcmp(f->text, word, n) == 0) ? MM_TRUE : MM_FALSE;
}

/* Strips "key=" from the field when it matches. */
static mm_bool spec_key(struct spec_field *f, const char *key)
{
    size_t n = strlen(key);

    if (f->len < n || memcmp(f->text, key, n) != 0) {
        return MM_FALSE;
    }
    f->text += n;
    f->len -= n;
    return MM_TRUE;
}

static int digit_value(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Values above 32 bits saturate at OCTOSPI_NUMBER_MAX. */
static mm_bool parse_number(const char *s, size_t len, mm_u32 base, mm_u64 *out)
{
    mm_u64 v = 0u;
    size_t i;

    if (len == 0u) {
        return MM_FALSE;
    }
    for (i = 0u; i < len; ++i) {
        int d = digit_value(s[i]);
        if (d < 0 || (mm_u32)d >= base) {
            return MM_FALSE;
        }
        v = v * base + (mm_u32)d;
        if (v > OCTOSPI_NUMBER_MAX) {
            v = OCTOSPI_NUMBER_MAX;
        }
    }
    *out = v;
    return MM_TRUE;
}

static mm_bool parse_size(const struct spec_field *f, mm_u64 *out)
{
    const char *s = f->text;
    size_t len = f->len;
    mm_u32 base = 10u;
    mm_u32 unit = 1u;

    if (len > 0u && (s[len - 1u] == 'K' || s[len - 1u] == 'k')) {
        unit = OCTOSPI_KB;
        len--;
    } else if (len > 0u && (s[len - 1u] == 'M' || s[len - 1u] == 'm')) {
        unit = OCTOSPI_MB;
        len--;
    }
    if (len > 2u && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16u;
        s += 2;
        len -= 2u;
    }
    if (!parse_number(s, len, base, out)) {
        return MM_FALSE;
    }
    *out *= unit;
    return MM_TRUE;
}

/* Returns 0 when the size suits the device. */
static const char *size_error(enum mm_octospi_kind kind, mm_bool octal, mm_u64 size)
{
    mm_u32 lo = OCTOSPI_MB;
    mm_u32 hi = 32u * OCTOSPI_MB;

    if (kind == MM_OCTOSPI_PSRAM) {
        lo = octal ? 4u * OCTOSPI_MB : OCTOSPI_MB;
        hi = octal ? 64u * OCTOSPI_MB : 16u * OCTOSPI_MB;
    }
    if (size < lo || size > hi) {
        return "size out of range for this device";
    }
    if ((size & (size - 1u)) != 0u) {
        return "size must be a power of two";
    }
    return 0;
}

static const char *parse_spec(const char *spec, struct mm_octospi_cfg *out)
{
    const char *cursor = spec;
    const char *reason;
    struct spec_field f;
    mm_bool have_size = MM_FALSE;
    mm_bool have_file = MM_FALSE;
    mm_bool have_busy = MM_FALSE;
    mm_bool have_type = MM_FALSE;
    mm_u64 size = 0u;
    mm_u64 busy = 100u;

    if (!spec_next(&cursor, &f)) {
        return "port must be 1 or 2";
    }
    if (spec_is(&f, "1")) {
        out->port = 1;
    } else if (spec_is(&f, "2")) {
        out->port = 2;
    } else {
        return "port must be 1 or 2";
    }
    if (!spec_next(&cursor, &f)) {
        return "device must be nor or psram";
    }
    if (spec_is(&f, "nor")) {
        out->kind = MM_OCTOSPI_NOR;
    } else if (spec_is(&f, "psram")) {
        out->kind = MM_OCTOSPI_PSRAM;
    } else {
        return "device must be nor or psram";
    }

    while (spec_next(&cursor, &f)) {
        if (spec_key(&f, "size=")) {
            if (have_size) {
                return "key given twice";
            }
            have_size = MM_TRUE;
            if (!parse_size(&f, &size)) {
                return "bad size";
            }
        } else if (out->kind == MM_OCTOSPI_NOR && spec_key(&f, "file=")) {
            if (have_file) {
                return "key given twice";
            }
            have_file = MM_TRUE;
            if (f.len == 0u || f.len >= sizeof(out->path)) {
                return "bad path";
            }
            memcpy(out->path, f.text, f.len);
        } else if (out->kind == MM_OCTOSPI_NOR && spec_key(&f, "busy=")) {
            if (have_busy) {
                return "key given twice";
            }
            have_busy = MM_TRUE;
            if (!parse_number(f.text, f.len, 10u, &busy) || busy > OCTOSPI_BUSY_MAX) {
                return "bad busy value";
            }
        } else if (out->kind == MM_OCTOSPI_PSRAM && spec_key(&f, "type=")) {
            if (have_type) {
                return "key given twice";
            }
            have_type = MM_TRUE;
            if (spec_is(&f, "octal")) {
                out->octal = MM_TRUE;
            } else if (!spec_is(&f, "quad")) {
                return "bad type";
            }
        } else {
            return "unknown key";
        }
    }

    if (!have_size) {
        size = 16u * OCTOSPI_MB;
        if (out->kind == MM_OCTOSPI_PSRAM) {
            size = out->octal ? 32u * OCTOSPI_MB : 8u * OCTOSPI_MB;
        }
    }
    reason = size_error(out->kind, out->octal, size);
    if (reason != 0) {
        return reason;
    }
    out->size = (mm_u32)size;
    out->busy_pct = (out->kind == MM_OCTOSPI_NOR) ? (mm_u32)busy : 0u;
    return 0;
}

mm_bool mm_octospi_dev_parse_spec(const char *spec, struct mm_octospi_cfg *out,
                                  const char **err)
{
    const char *reason;

    if (out == 0) {
        return MM_FALSE;
    }
    memset(out, 0, sizeof(*out));
    reason = parse_spec(spec, out);
    if (err != 0) {
        *err = reason;
    }
    return (reason == 0) ? MM_TRUE : MM_FALSE;
}

static mm_bool port_valid(int port)
{
    return (port >= 1 && port <= MM_OCTOSPI_PORTS) ? MM_TRUE : MM_FALSE;
}

mm_bool mm_octospi_dev_register_cfg(const struct mm_octospi_cfg *cfg)
{
    mm_bool ok;
    int i;

    if (cfg == 0 || !port_valid(cfg->port) || g_present[cfg->port - 1]) {
        return MM_FALSE;
    }
    if (size_error(cfg->kind, cfg->octal, cfg->size) != 0 ||
        cfg->busy_pct > OCTOSPI_BUSY_MAX) {
        return MM_FALSE;
    }
    i = cfg->port - 1;
    if (cfg->kind == MM_OCTOSPI_NOR) {
        ok = mm_octospi_nor_open(cfg, &g_dev[i]);
    } else {
        ok = mm_octospi_psram_open(cfg, &g_dev[i]);
    }
    if (!ok) {
        return MM_FALSE;
    }
    g_cfg[i] = *cfg;
    g_present[i] = MM_TRUE;
    printf("[OCTOSPI] port %d attached %s size=%luM%s%s\n",
           cfg->port,
           (cfg->kind == MM_OCTOSPI_NOR) ? "NOR" : (cfg->octal ? "octal PSRAM" : "quad PSRAM"),
           (unsigned long)(cfg->size / OCTOSPI_MB),
           (cfg->path[0] != '\0') ? " file=" : "",
           cfg->path);
    return MM_TRUE;
}

const struct mm_octospi_dev *mm_octospi_dev_get(int port)
{
    if (!port_valid(port) || !g_present[port - 1]) {
        return 0;
    }
    return &g_dev[port - 1];
}

const struct mm_octospi_cfg *mm_octospi_dev_info(int port)
{
    if (!port_valid(port) || !g_present[port - 1]) {
        return 0;
    }
    return &g_cfg[port - 1];
}

mm_u32 mm_octospi_dev_count(void)
{
    mm_u32 n = 0u;
    int i;

    for (i = 0; i < MM_OCTOSPI_PORTS; ++i) {
        if (g_present[i]) {
            n++;
        }
    }
    return n;
}

void mm_octospi_dev_set_clock(mm_u64 (*cpu_hz)(void))
{
    g_cpu_hz = cpu_hz;
}

mm_u64 mm_octospi_us_to_cycles(mm_u64 us)
{
    mm_u64 hz = (g_cpu_hz != 0) ? g_cpu_hz() : 0u;

    if (hz == 0u) {
        hz = OCTOSPI_DEFAULT_HZ;
    }
    return us * hz / 1000000u;
}

void mm_octospi_dev_tick_all(mm_u64 cycles)
{
    int i;

    for (i = 0; i < MM_OCTOSPI_PORTS; ++i) {
        if (g_present[i]) {
            g_dev[i].ops->tick(g_dev[i].ctx, cycles);
        }
    }
}

/* g_dev keeps its ops: a controller may still hold an open transaction. */
void mm_octospi_dev_shutdown_all(void)
{
    int i;

    for (i = 0; i < MM_OCTOSPI_PORTS; ++i) {
        if (!g_present[i]) {
            continue;
        }
        printf("[OCTOSPI] port %d disconnected\n", i + 1);
        g_dev[i].ops->shutdown(g_dev[i].ctx);
        g_present[i] = MM_FALSE;
    }
}

mm_bool mm_octospi_phases_match(const struct mm_octospi_cmd *cmd,
                                const struct mm_octospi_phases *want)
{
    if (cmd->instr_lines != want->instr_lines) {
        return MM_FALSE;
    }
    if (want->instr_bytes != MM_OCTOSPI_PHASE_ANY && cmd->instr_bytes != want->instr_bytes) {
        return MM_FALSE;
    }
    if (want->addr_lines != MM_OCTOSPI_PHASE_ANY) {
        if (cmd->addr_lines != want->addr_lines) {
            return MM_FALSE;
        }
        if (cmd->addr_lines != 0u && cmd->addr_bytes != want->addr_bytes) {
            return MM_FALSE;
        }
    }
    if (want->data_lines != MM_OCTOSPI_PHASE_ANY && cmd->data_lines != want->data_lines) {
        return MM_FALSE;
    }
    if (cmd->data_lines != 0u && cmd->data_dtr && !want->dtr_ok) {
        return MM_FALSE;
    }
    return MM_TRUE;
}

static char phase_char(mm_u8 v)
{
    return (v <= 9u) ? (char)('0' + v) : 'x';
}

void mm_octospi_warn_ignored(int port, const struct mm_octospi_cmd *cmd,
                             const struct mm_octospi_phases *want)
{
    fprintf(stderr, "[OCTOSPI] port %d: warning: command 0x%02lx ignored: ",
            port, (unsigned long)cmd->instr);
    if (want == 0) {
        fprintf(stderr, "unknown in this device mode, ");
    } else {
        fprintf(stderr, "expected lines %c-%c-%c, %c address bytes, ",
                phase_char(want->instr_lines),
                phase_char(want->addr_lines),
                phase_char(want->data_lines),
                phase_char((want->addr_lines != 0u) ? want->addr_bytes : 0u));
    }
    fprintf(stderr, "received lines %c-%c-%c%s, %c address bytes, %c instruction bytes\n",
            phase_char(cmd->instr_lines),
            phase_char(cmd->addr_lines),
            phase_char(cmd->data_lines),
            (cmd->data_lines != 0u && cmd->data_dtr) ? " DTR" : "",
            phase_char((cmd->addr_lines != 0u) ? cmd->addr_bytes : 0u),
            phase_char(cmd->instr_bytes));
}
