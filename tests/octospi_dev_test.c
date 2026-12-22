/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "m33mu/octospi_dev.h"

#define MB (1024u * 1024u)
#define NO_ADDR 0u, 0u

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static mm_u64 clock_100mhz(void)
{
    return 100000000u;
}

static mm_bool attach(const char *spec)
{
    struct mm_octospi_cfg cfg;
    const char *err = 0;

    if (!mm_octospi_dev_parse_spec(spec, &cfg, &err)) {
        fprintf(stderr, "%s: %s\n", spec, err);
        return MM_FALSE;
    }
    return mm_octospi_dev_register_cfg(&cfg);
}

/* lines is written as in the datasheets: 144 means 1-4-4. */
static void start(int port, mm_u32 instr, unsigned lines, mm_u32 addr, mm_u8 addr_bytes)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);
    struct mm_octospi_cmd cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.instr = instr;
    cmd.instr_lines = (mm_u8)(lines / 100u);
    cmd.instr_bytes = (instr > 0xFFu) ? 2u : 1u;
    cmd.addr = addr;
    cmd.addr_lines = (mm_u8)((lines / 10u) % 10u);
    cmd.addr_bytes = addr_bytes;
    cmd.data_lines = (mm_u8)(lines % 10u);
    dev->ops->begin(dev->ctx, &cmd);
}

static void stop(int port)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);

    dev->ops->end(dev->ctx);
}

static void command(int port, mm_u32 instr, unsigned lines, mm_u32 addr, mm_u8 addr_bytes)
{
    start(port, instr, lines, addr, addr_bytes);
    stop(port);
}

static void read_data(int port, mm_u32 instr, unsigned lines, mm_u32 addr, mm_u8 addr_bytes,
                      mm_u8 *rx, size_t len)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);
    size_t i;

    start(port, instr, lines, addr, addr_bytes);
    for (i = 0u; i < len; ++i) {
        rx[i] = dev->ops->read(dev->ctx);
    }
    stop(port);
}

static mm_u8 read_one(int port, mm_u32 instr, unsigned lines, mm_u32 addr, mm_u8 addr_bytes)
{
    mm_u8 v = 0u;

    read_data(port, instr, lines, addr, addr_bytes, &v, 1u);
    return v;
}

static void write_data(int port, mm_u32 instr, unsigned lines, mm_u32 addr, mm_u8 addr_bytes,
                       const mm_u8 *tx, size_t len)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);
    size_t i;

    start(port, instr, lines, addr, addr_bytes);
    for (i = 0u; i < len; ++i) {
        dev->ops->write(dev->ctx, tx[i]);
    }
    stop(port);
}

static void wren(int port)
{
    command(port, 0x06u, 100u, NO_ADDR);
}

static mm_u8 status1(int port)
{
    return read_one(port, 0x05u, 101u, NO_ADDR);
}

static mm_u8 peek(int port, mm_u32 addr)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);

    return dev->ops->peek(dev->ctx, addr);
}

static mm_u64 busy(int port)
{
    const struct mm_octospi_dev *dev = mm_octospi_dev_get(port);

    return dev->ops->busy_cycles(dev->ctx);
}

static void wait_ready(int port)
{
    mm_octospi_dev_tick_all(busy(port));
}

static void program_byte(int port, mm_u32 addr, mm_u8 value)
{
    wren(port);
    write_data(port, 0x02u, 111u, addr, 3u, &value, 1u);
    wait_ready(port);
}

static int expect_error(const char *spec, const char *reason)
{
    struct mm_octospi_cfg cfg;
    const char *err = 0;

    if (mm_octospi_dev_parse_spec(spec, &cfg, &err) || err == 0 || strcmp(err, reason) != 0) {
        fprintf(stderr, "spec '%s': got '%s', want '%s'\n", spec,
                (err != 0) ? err : "accepted", reason);
        return 1;
    }
    return 0;
}

static int test_parser(void)
{
    static const char *const bad[][2] = {
        { "", "port must be 1 or 2" },
        { "3:nor", "port must be 1 or 2" },
        { "12:nor", "port must be 1 or 2" },
        { "1", "device must be nor or psram" },
        { "1:flash", "device must be nor or psram" },
        { "1:nor:", "unknown key" },
        { "1:nor:speed=1", "unknown key" },
        { "1:nor:type=quad", "unknown key" },
        { "1:psram:file=a", "unknown key" },
        { "1:psram:busy=1", "unknown key" },
        { "1:nor:size=1M:size=2M", "key given twice" },
        { "1:nor:file=a:file=b", "key given twice" },
        { "1:nor:busy=1:busy=1", "key given twice" },
        { "1:psram:type=quad:type=quad", "key given twice" },
        { "1:nor:size=", "bad size" },
        { "1:nor:size=M", "bad size" },
        { "1:nor:size=16G", "bad size" },
        { "1:nor:size=0x", "bad size" },
        { "1:nor:size=-1", "bad size" },
        { "1:nor:size=512K", "size out of range for this device" },
        { "1:nor:size=64M", "size out of range for this device" },
        { "1:nor:size=99999999999999999999M", "size out of range for this device" },
        { "1:psram:size=32M", "size out of range for this device" },
        { "1:psram:type=octal:size=2M", "size out of range for this device" },
        { "1:nor:size=3M", "size must be a power of two" },
        { "1:nor:busy=", "bad busy value" },
        { "1:nor:busy=1001", "bad busy value" },
        { "1:nor:busy=10%", "bad busy value" },
        { "1:psram:type=hex", "bad type" },
        { "1:nor:file=", "bad path" }
    };
    struct mm_octospi_cfg cfg;
    const char *err = 0;
    char spec[320];
    size_t i;

    for (i = 0u; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        CHECK(expect_error(bad[i][0], bad[i][1]) == 0);
    }

    CHECK(mm_octospi_dev_parse_spec("1:nor", &cfg, &err));
    CHECK(err == 0);
    CHECK(cfg.port == 1 && cfg.kind == MM_OCTOSPI_NOR && cfg.size == 16u * MB);
    CHECK(cfg.busy_pct == 100u && cfg.path[0] == '\0');
    CHECK(mm_octospi_dev_parse_spec("2:psram", &cfg, &err));
    CHECK(cfg.port == 2 && cfg.kind == MM_OCTOSPI_PSRAM && cfg.size == 8u * MB && !cfg.octal);
    CHECK(mm_octospi_dev_parse_spec("2:psram:type=octal", &cfg, &err));
    CHECK(cfg.size == 32u * MB && cfg.octal);
    CHECK(mm_octospi_dev_parse_spec("2:psram:size=64m:type=octal", &cfg, &err));
    CHECK(cfg.size == 64u * MB);
    CHECK(mm_octospi_dev_parse_spec("1:nor:busy=0:file=a=b.bin:size=2048k", &cfg, &err));
    CHECK(cfg.size == 2u * MB && cfg.busy_pct == 0u && strcmp(cfg.path, "a=b.bin") == 0);
    CHECK(mm_octospi_dev_parse_spec("1:nor:size=0x100000", &cfg, &err));
    CHECK(cfg.size == MB);
    CHECK(mm_octospi_dev_parse_spec("1:nor:size=0x8M:busy=1000", &cfg, &err));
    CHECK(cfg.size == 8u * MB && cfg.busy_pct == 1000u);

    strcpy(spec, "1:nor:file=");
    i = strlen(spec);
    memset(&spec[i], 'p', 256u);
    spec[i + 256u] = '\0';
    CHECK(expect_error(spec, "bad path") == 0);
    spec[i + 255u] = '\0';
    CHECK(mm_octospi_dev_parse_spec(spec, &cfg, &err));
    CHECK(strlen(cfg.path) == 255u);
    return 0;
}

static int test_registry(void)
{
    const struct mm_octospi_dev *dev;
    struct mm_octospi_cmd cmd;

    CHECK(mm_octospi_dev_count() == 0u);
    CHECK(mm_octospi_dev_get(1) == 0 && mm_octospi_dev_info(1) == 0);
    CHECK(attach("2:nor:size=1M"));
    CHECK(!attach("2:psram"));
    CHECK(mm_octospi_dev_count() == 1u);
    CHECK(mm_octospi_dev_get(0) == 0 && mm_octospi_dev_get(1) == 0 && mm_octospi_dev_get(3) == 0);
    dev = mm_octospi_dev_get(2);
    CHECK(dev != 0);
    CHECK(mm_octospi_dev_info(2)->size == MB);

    memset(&cmd, 0, sizeof(cmd));
    cmd.instr = 0x9Fu;
    cmd.instr_lines = 1u;
    cmd.instr_bytes = 1u;
    cmd.data_lines = 1u;
    dev->ops->begin(dev->ctx, &cmd);
    mm_octospi_dev_shutdown_all();
    CHECK(mm_octospi_dev_count() == 0u && mm_octospi_dev_get(2) == 0);
    CHECK(dev->ops->read(dev->ctx) == 0xFFu);
    dev->ops->write(dev->ctx, 0u);
    dev->ops->end(dev->ctx);
    dev->ops->tick(dev->ctx, 1u);
    CHECK(dev->ops->busy_cycles(dev->ctx) == 0u);
    CHECK(dev->ops->peek(dev->ctx, 0u) == 0xFFu);
    dev->ops->begin(dev->ctx, &cmd);
    CHECK(dev->ops->read(dev->ctx) == 0xFFu);
    dev->ops->end(dev->ctx);
    return 0;
}

static int check_identity(const char *spec, mm_u8 log2_size)
{
    mm_u8 id[4];
    mm_u8 sfdp[256];
    mm_u32 density = (1u << log2_size) * 8u - 1u;
    mm_bool large = (log2_size == 25u) ? MM_TRUE : MM_FALSE;

    CHECK(attach(spec));
    read_data(1, 0x9Fu, 101u, NO_ADDR, id, 4u);
    CHECK(id[0] == 0xEFu && id[1] == 0x40u && id[2] == log2_size && id[3] == 0xEFu);
    read_data(1, 0x90u, 111u, 0u, 3u, id, 2u);
    CHECK(id[0] == 0xEFu && id[1] == log2_size - 1u);
    CHECK(read_one(1, 0xABu, 111u, 0u, 3u) == log2_size - 1u);

    read_data(1, 0x5Au, 111u, 0u, 3u, sfdp, sizeof(sfdp));
    CHECK(memcmp(sfdp, "SFDP", 4u) == 0);
    CHECK(sfdp[0x0B] == (large ? 0x10u : 0x09u) && sfdp[0x0C] == 0x80u);
    CHECK(sfdp[0x10] == (large ? 0x84u : 0xFFu));
    CHECK(sfdp[0x80] == 0xE5u && sfdp[0x82] == (large ? 0xFBu : 0xF1u));
    CHECK(sfdp[0x84] == (mm_u8)density && sfdp[0x85] == (mm_u8)(density >> 8));
    CHECK(sfdp[0x86] == (mm_u8)(density >> 16) && sfdp[0x87] == (mm_u8)(density >> 24));
    CHECK(sfdp[0xA1] == 0xD8u && sfdp[0xA4] == (large ? 0x36u : 0xFFu));
    CHECK(sfdp[0xBF] == (large ? 0xA5u : 0xFFu) && sfdp[0xD1] == (large ? 0x0Au : 0xFFu));
    CHECK(sfdp[0xD6] == (large ? 0xDCu : 0xFFu) && sfdp[0xFF] == 0xFFu);
    CHECK(read_one(1, 0x5Au, 111u, 0x100u, 3u) == 0xFFu);
    mm_octospi_dev_shutdown_all();
    return 0;
}

static int test_nor_identity(void)
{
    CHECK(check_identity("1:nor:size=1M", 20u) == 0);
    CHECK(check_identity("1:nor:size=2M", 21u) == 0);
    CHECK(check_identity("1:nor", 24u) == 0);
    CHECK(check_identity("1:nor:size=32M", 25u) == 0);
    return 0;
}

static int test_nor_read_program(void)
{
    static const struct {
        mm_u8 code;
        mm_u8 lines;
    } reads[] = {
        { 0x03u, 111u }, { 0x0Bu, 111u }, { 0x3Bu, 112u },
        { 0xBBu, 122u }, { 0x6Bu, 114u }, { 0xEBu, 144u }
    };
    mm_u8 tx[300];
    mm_u8 rx[4];
    size_t i;

    CHECK(attach("1:nor:size=1M"));
    for (i = 0u; i < sizeof(tx); ++i) {
        tx[i] = (mm_u8)(i ^ (i >> 8) ^ 0x5Au);
    }

    write_data(1, 0x02u, 111u, 0x1000u, 3u, tx, 4u);
    CHECK(peek(1, 0x1000u) == 0xFFu && busy(1) == 0u);

    wren(1);
    CHECK(status1(1) == 0x02u);
    command(1, 0x02u, 110u, 0x1000u, 3u);
    start(1, 0x02u, 111u, 0x1000u, 3u);
    stop(1);
    CHECK(status1(1) == 0x02u);
    write_data(1, 0x02u, 111u, 0x1000u, 3u, tx, 4u);
    CHECK(status1(1) == 0x03u);
    CHECK(busy(1) == 40000u);
    mm_octospi_dev_tick_all(39999u);
    CHECK(status1(1) == 0x03u && busy(1) == 1u);
    mm_octospi_dev_tick_all(1u);
    CHECK(status1(1) == 0x00u && busy(1) == 0u);

    for (i = 0u; i < sizeof(reads) / sizeof(reads[0]); ++i) {
        read_data(1, reads[i].code, reads[i].lines, 0x1000u, 3u, rx, 4u);
        CHECK(memcmp(rx, tx, 4u) == 0);
    }
    CHECK(read_one(1, 0x03u, 111u, 0x101000u, 3u) == tx[0]);

    program_byte(1, 0x1000u, 0x0Fu);
    CHECK(peek(1, 0x1000u) == (tx[0] & 0x0Fu));

    wren(1);
    write_data(1, 0x32u, 114u, 0x20FEu, 3u, tx, 4u);
    wait_ready(1);
    CHECK(peek(1, 0x20FEu) == tx[0] && peek(1, 0x20FFu) == tx[1]);
    CHECK(peek(1, 0x2000u) == tx[2] && peek(1, 0x2001u) == tx[3]);
    CHECK(peek(1, 0x2100u) == 0xFFu);

    wren(1);
    write_data(1, 0x38u, 144u, 0x3000u, 3u, tx, sizeof(tx));
    wait_ready(1);
    CHECK(peek(1, 0x3000u) == tx[256] && peek(1, 0x302Bu) == tx[299]);
    CHECK(peek(1, 0x302Cu) == tx[44] && peek(1, 0x30FFu) == tx[255]);
    CHECK(peek(1, 0x3100u) == 0xFFu);

    wren(1);
    command(1, 0x04u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x00u);
    return 0;
}

static int check_erase(mm_u8 code, mm_u32 len, mm_u64 cycles)
{
    program_byte(1, 0x20000u - 1u, 0x00u);
    program_byte(1, 0x20000u, 0x00u);
    program_byte(1, 0x20000u + len - 1u, 0x00u);
    program_byte(1, 0x20000u + len, 0x00u);

    command(1, code, 110u, 0x20000u + len / 2u + 3u, 3u);
    CHECK(busy(1) == 0u && peek(1, 0x20000u) == 0x00u);

    wren(1);
    command(1, code, 110u, 0x20000u + len / 2u + 3u, 3u);
    CHECK(busy(1) == cycles && status1(1) == 0x03u);
    wait_ready(1);
    CHECK(status1(1) == 0x00u);
    CHECK(peek(1, 0x20000u - 1u) == 0x00u && peek(1, 0x20000u) == 0xFFu);
    CHECK(peek(1, 0x20000u + len - 1u) == 0xFFu && peek(1, 0x20000u + len) == 0x00u);
    return 0;
}

static int test_nor_erase(void)
{
    CHECK(attach("1:nor:size=1M"));
    CHECK(check_erase(0x20u, 0x1000u, 4500000u) == 0);
    CHECK(check_erase(0x52u, 0x8000u, 12000000u) == 0);
    CHECK(check_erase(0xD8u, 0x10000u, 15000000u) == 0);

    wren(1);
    command(1, 0xC7u, 100u, NO_ADDR);
    CHECK(busy(1) == 250000000u);
    CHECK(peek(1, 0x1FFFFu) == 0xFFu && peek(1, 0x30000u) == 0xFFu);
    wait_ready(1);
    program_byte(1, 0u, 0x00u);
    wren(1);
    command(1, 0x60u, 100u, NO_ADDR);
    CHECK(peek(1, 0u) == 0xFFu);
    return 0;
}

static int test_nor_busy(void)
{
    mm_u8 rx[2];

    CHECK(attach("1:nor:size=1M:busy=0"));
    wren(1);
    command(1, 0x20u, 110u, 0u, 3u);
    CHECK(busy(1) == 0u && status1(1) == 0x00u);
    mm_octospi_dev_shutdown_all();

    CHECK(attach("1:nor:size=1M:busy=200"));
    program_byte(1, 0x10u, 0x12u);
    wren(1);
    command(1, 0x20u, 110u, 0x8000u, 3u);
    CHECK(busy(1) == 9000000u);

    read_data(1, 0x03u, 111u, 0x10u, 3u, rx, 2u);
    CHECK(rx[0] == 0xFFu && rx[1] == 0xFFu);
    CHECK(read_one(1, 0x9Fu, 101u, NO_ADDR) == 0xFFu);
    command(1, 0x04u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x03u);
    CHECK(read_one(1, 0x35u, 101u, NO_ADDR) == 0x02u);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x60u);

    /* An open status read follows the busy time. */
    start(1, 0x05u, 101u, NO_ADDR);
    {
        const struct mm_octospi_dev *dev = mm_octospi_dev_get(1);
        CHECK(dev->ops->read(dev->ctx) == 0x03u);
        mm_octospi_dev_tick_all(9000000u);
        CHECK(dev->ops->read(dev->ctx) == 0x00u);
    }
    stop(1);
    CHECK(read_one(1, 0x03u, 111u, 0x10u, 3u) == 0x12u);
    return 0;
}

static int test_nor_status(void)
{
    static const mm_u8 both[2] = { 0xFFu, 0xFFu };
    static const mm_u8 protect[1] = { 0x04u };
    static const mm_u8 zero[1] = { 0x00u };

    CHECK(attach("1:nor:size=1M"));
    write_data(1, 0x01u, 101u, NO_ADDR, protect, 1u);
    CHECK(status1(1) == 0x00u);

    wren(1);
    write_data(1, 0x01u, 101u, NO_ADDR, both, 2u);
    CHECK(busy(1) == 1000000u && status1(1) == 0x7Fu);
    wait_ready(1);
    CHECK(status1(1) == 0x7Cu);
    CHECK(read_one(1, 0x35u, 101u, NO_ADDR) == 0x42u);

    command(1, 0x50u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x7Cu);
    write_data(1, 0x31u, 101u, NO_ADDR, zero, 1u);
    CHECK(busy(1) == 0u);
    CHECK(read_one(1, 0x35u, 101u, NO_ADDR) == 0x02u);
    command(1, 0x50u, 100u, NO_ADDR);
    write_data(1, 0x11u, 101u, NO_ADDR, both, 1u);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x64u);

    command(1, 0x50u, 100u, NO_ADDR);
    write_data(1, 0x01u, 101u, NO_ADDR, protect, 1u);
    CHECK(status1(1) == 0x04u);
    program_byte(1, 0u, 0x00u);
    CHECK(peek(1, 0u) == 0xFFu && status1(1) == 0x04u);
    wren(1);
    command(1, 0x20u, 110u, 0u, 3u);
    CHECK(busy(1) == 0u && status1(1) == 0x04u);

    command(1, 0x50u, 100u, NO_ADDR);
    write_data(1, 0x01u, 101u, NO_ADDR, zero, 1u);
    program_byte(1, 0u, 0x00u);
    CHECK(peek(1, 0u) == 0x00u);

    wren(1);
    CHECK(read_one(1, 0x05u, 111u, 0u, 3u) == 0x02u);
    CHECK(read_one(1, 0x05u, 144u, 0u, 3u) == 0xFFu);
    return 0;
}

static int test_nor_reset_and_power(void)
{
    CHECK(attach("1:nor:size=1M"));
    program_byte(1, 0x1000u, 0x00u);

    wren(1);
    command(1, 0x99u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x02u);
    command(1, 0x66u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x02u);
    command(1, 0x99u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x02u);
    command(1, 0x66u, 100u, NO_ADDR);
    command(1, 0x99u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x00u);

    wren(1);
    command(1, 0x20u, 110u, 0x1000u, 3u);
    CHECK(status1(1) == 0x03u);
    command(1, 0x66u, 100u, NO_ADDR);
    command(1, 0x99u, 100u, NO_ADDR);
    CHECK(status1(1) == 0x00u && busy(1) == 0u);
    CHECK(read_one(1, 0x03u, 111u, 0x1000u, 3u) == 0xFFu);

    command(1, 0xB9u, 100u, NO_ADDR);
    CHECK(read_one(1, 0x9Fu, 101u, NO_ADDR) == 0xFFu);
    CHECK(status1(1) == 0xFFu);
    command(1, 0xABu, 100u, NO_ADDR);
    CHECK(read_one(1, 0x9Fu, 101u, NO_ADDR) == 0xEFu);
    return 0;
}

struct nor_form {
    mm_u8 code;
    mm_u8 lines;
};

static const struct nor_form reads_4b[] = {
    { 0x13u, 111u }, { 0x0Cu, 111u }, { 0x3Cu, 112u },
    { 0xBCu, 122u }, { 0x6Cu, 114u }, { 0xECu, 144u }
};

static const struct nor_form programs_4b[] = {
    { 0x12u, 111u }, { 0x34u, 114u }, { 0x3Eu, 144u }
};

static int check_4b_opcodes(void)
{
    static const mm_u8 zero[1] = { 0x00u };
    size_t i;
    size_t j;

    for (i = 0u; i < sizeof(programs_4b) / sizeof(programs_4b[0]); ++i) {
        mm_u32 addr = 0x1810000u + 0x100u * (mm_u32)i;
        mm_u8 value = (mm_u8)(0x31u + i);

        wren(1);
        write_data(1, programs_4b[i].code, programs_4b[i].lines, addr, 4u, &value, 1u);
        CHECK(busy(1) == 40000u);
        wait_ready(1);
        CHECK(peek(1, addr) == value && peek(1, addr & 0xFFFFFFu) == 0xFFu);
        for (j = 0u; j < sizeof(reads_4b) / sizeof(reads_4b[0]); ++j) {
            CHECK(read_one(1, reads_4b[j].code, reads_4b[j].lines, addr, 4u) == value);
        }
    }

    wren(1);
    write_data(1, 0x12u, 111u, 0x180FFFFu, 4u, zero, 1u);
    wait_ready(1);
    wren(1);
    write_data(1, 0x12u, 111u, 0x1820000u, 4u, zero, 1u);
    wait_ready(1);
    wren(1);
    command(1, 0xDCu, 110u, 0x1812345u, 4u);
    CHECK(busy(1) == 15000000u && status1(1) == 0x03u);
    wait_ready(1);
    CHECK(peek(1, 0x1810000u) == 0xFFu && peek(1, 0x1810200u) == 0xFFu);
    CHECK(peek(1, 0x180FFFFu) == 0x00u && peek(1, 0x1820000u) == 0x00u);
    return 0;
}

/* The byte at 0x10 holds 0x3C. */
static int check_4b_opcodes_rejected(void)
{
    static const mm_u8 zero[1] = { 0x00u };
    size_t i;

    for (i = 0u; i < sizeof(reads_4b) / sizeof(reads_4b[0]); ++i) {
        CHECK(read_one(1, reads_4b[i].code, reads_4b[i].lines, 0x10u, 4u) == 0xFFu);
    }
    wren(1);
    for (i = 0u; i < sizeof(programs_4b) / sizeof(programs_4b[0]); ++i) {
        write_data(1, programs_4b[i].code, programs_4b[i].lines, 0x10u, 4u, zero, 1u);
        CHECK(status1(1) == 0x02u && peek(1, 0x10u) == 0x3Cu);
    }
    command(1, 0x21u, 110u, 0x10u, 4u);
    command(1, 0xDCu, 110u, 0x10u, 4u);
    CHECK(status1(1) == 0x02u && busy(1) == 0u && peek(1, 0x10u) == 0x3Cu);
    return 0;
}

static int test_nor_address_modes(void)
{
    static const mm_u8 value[1] = { 0x3Cu };

    CHECK(attach("1:nor:size=32M"));
    wren(1);
    write_data(1, 0x34u, 114u, 0x1800010u, 4u, value, 1u);
    CHECK(busy(1) == 40000u);
    wait_ready(1);
    CHECK(peek(1, 0x1800010u) == 0x3Cu);
    CHECK(read_one(1, 0xECu, 144u, 0x1800010u, 4u) == 0x3Cu);
    CHECK(read_one(1, 0x13u, 111u, 0x1800010u, 4u) == 0x3Cu);
    CHECK(read_one(1, 0x03u, 111u, 0x1800010u, 4u) == 0xFFu);
    CHECK(read_one(1, 0x03u, 111u, 0x1800010u, 3u) == 0xFFu);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x60u);
    CHECK(check_4b_opcodes() == 0);

    command(1, 0xB7u, 100u, NO_ADDR);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x61u);
    CHECK(read_one(1, 0xEBu, 144u, 0x1800010u, 4u) == 0x3Cu);
    CHECK(read_one(1, 0xEBu, 144u, 0x1800010u, 3u) == 0xFFu);
    CHECK(read_one(1, 0x5Au, 111u, 0u, 3u) == 0x53u);
    command(1, 0xE9u, 100u, NO_ADDR);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x60u);

    command(1, 0xB7u, 100u, NO_ADDR);
    command(1, 0x66u, 100u, NO_ADDR);
    command(1, 0x99u, 100u, NO_ADDR);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x60u);

    wren(1);
    command(1, 0x21u, 110u, 0x1800010u, 4u);
    CHECK(busy(1) == 4500000u && peek(1, 0x1800010u) == 0xFFu);
    mm_octospi_dev_shutdown_all();

    CHECK(attach("1:nor"));
    program_byte(1, 0x10u, 0x3Cu);
    CHECK(read_one(1, 0x03u, 111u, 0x10u, 3u) == 0x3Cu);
    CHECK(check_4b_opcodes_rejected() == 0);
    CHECK(read_one(1, 0x03u, 111u, 0x10u, 4u) == 0xFFu);
    CHECK(read_one(1, 0x03u, 144u, 0x10u, 3u) == 0xFFu);
    command(1, 0xB7u, 100u, NO_ADDR);
    CHECK(read_one(1, 0x15u, 101u, NO_ADDR) == 0x60u);
    wren(1);
    command(1, 0x20u, 110u, 0u, 4u);
    write_data(1, 0x32u, 111u, 0x20u, 3u, value, 1u);
    CHECK(status1(1) == 0x02u && busy(1) == 0u);
    CHECK(peek(1, 0x10u) == 0x3Cu && peek(1, 0x20u) == 0xFFu);
    return 0;
}

static long file_size(const char *path)
{
    FILE *f = fopen(path, "rb");
    long n = -1;

    if (f == 0) {
        return -1;
    }
    if (fseek(f, 0, SEEK_END) == 0) {
        n = ftell(f);
    }
    fclose(f);
    return n;
}

static int file_byte(const char *path, long offset)
{
    FILE *f = fopen(path, "rb");
    int c = -1;

    if (f == 0) {
        return -1;
    }
    if (fseek(f, offset, SEEK_SET) == 0) {
        c = fgetc(f);
    }
    fclose(f);
    return c;
}

static mm_bool file_put(const char *path, long offset, int value)
{
    FILE *f = fopen(path, "r+b");
    mm_bool ok;

    if (f == 0) {
        return MM_FALSE;
    }
    ok = (fseek(f, offset, SEEK_SET) == 0 && fputc(value, f) != EOF) ? MM_TRUE : MM_FALSE;
    fclose(f);
    return ok;
}

static int check_file(const char *path)
{
    char spec[128];

    snprintf(spec, sizeof(spec), "1:nor:size=1M:file=%s", path);
    CHECK(attach(spec));
    CHECK(file_size(path) == (long)MB);
    CHECK(file_byte(path, 0) == 0xFF && file_byte(path, (long)MB - 1) == 0xFF);

    CHECK(file_put(path, 5, 0x77));
    wren(1);
    start(1, 0x02u, 111u, 0x4000u, 3u);
    {
        const struct mm_octospi_dev *dev = mm_octospi_dev_get(1);
        dev->ops->write(dev->ctx, 0x21u);
    }
    CHECK(file_byte(path, 0x4000) == 0xFF);
    stop(1);
    CHECK(file_byte(path, 0x4000) == 0x21);
    CHECK(file_byte(path, 5) == 0x77);
    mm_octospi_dev_shutdown_all();
    CHECK(file_byte(path, 5) == 0x77);

    CHECK(attach(spec));
    CHECK(peek(1, 0x4000u) == 0x21u && peek(1, 5u) == 0x77u);
    wren(1);
    command(1, 0x20u, 110u, 0x4000u, 3u);
    CHECK(file_byte(path, 0x4000) == 0xFF && file_byte(path, 5) == 0x77);
    CHECK(file_size(path) == (long)MB);
    return 0;
}

static int test_nor_file(void)
{
    char path[] = "/tmp/m33mu_octospi_nor_XXXXXX";
    int fd = mkstemp(path);
    int rc;

    CHECK(fd >= 0);
    close(fd);
    unlink(path);
    rc = check_file(path);
    mm_octospi_dev_shutdown_all();
    unlink(path);
    return rc;
}

static int test_psram_quad(void)
{
    static const mm_u8 id[8] = { 0x0Du, 0x5Du, 0x40u, 0u, 0u, 0u, 0u, 0u };
    static const mm_u8 a[2] = { 0x11u, 0x22u };
    static const mm_u8 b[2] = { 0x33u, 0x44u };
    mm_u8 rx[8];

    CHECK(attach("2:psram"));
    read_data(2, 0x9Fu, 111u, 0u, 3u, rx, sizeof(rx));
    CHECK(memcmp(rx, id, sizeof(id)) == 0);
    CHECK(read_one(2, 0x03u, 111u, 0u, 3u) == 0x00u);

    write_data(2, 0x02u, 111u, 0x100u, 3u, a, 2u);
    write_data(2, 0x38u, 144u, 0x7FFFFFu, 3u, b, 2u);
    CHECK(busy(2) == 0u);
    read_data(2, 0x03u, 111u, 0x100u, 3u, rx, 2u);
    CHECK(memcmp(rx, a, 2u) == 0);
    read_data(2, 0x0Bu, 111u, 0x100u, 3u, rx, 2u);
    CHECK(memcmp(rx, a, 2u) == 0);
    read_data(2, 0xEBu, 144u, 0x7FFFFFu, 3u, rx, 2u);
    CHECK(memcmp(rx, b, 2u) == 0);
    CHECK(peek(2, 0u) == 0x44u);

    CHECK(read_one(2, 0xEBu, 444u, 0x100u, 3u) == 0xFFu);
    command(2, 0x35u, 100u, NO_ADDR);
    CHECK(read_one(2, 0xEBu, 144u, 0x100u, 3u) == 0xFFu);
    CHECK(read_one(2, 0x03u, 111u, 0x100u, 3u) == 0xFFu);
    CHECK(read_one(2, 0xEBu, 444u, 0x100u, 3u) == 0x11u);
    CHECK(read_one(2, 0x0Bu, 444u, 0x101u, 3u) == 0x22u);
    write_data(2, 0x02u, 444u, 0x200u, 3u, b, 1u);
    write_data(2, 0x38u, 444u, 0x201u, 3u, a, 1u);
    CHECK(peek(2, 0x200u) == 0x33u && peek(2, 0x201u) == 0x11u);
    command(2, 0xF5u, 400u, NO_ADDR);
    CHECK(read_one(2, 0x03u, 111u, 0x100u, 3u) == 0x11u);

    command(2, 0x35u, 100u, NO_ADDR);
    command(2, 0x99u, 400u, NO_ADDR);
    CHECK(read_one(2, 0x03u, 111u, 0x100u, 3u) == 0xFFu);
    command(2, 0x66u, 400u, NO_ADDR);
    command(2, 0x99u, 400u, NO_ADDR);
    CHECK(read_one(2, 0x03u, 111u, 0x100u, 3u) == 0x11u);
    mm_octospi_dev_shutdown_all();

    CHECK(attach("2:psram:size=16M"));
    read_data(2, 0x9Fu, 111u, 0u, 3u, rx, sizeof(rx));
    CHECK(rx[0] == 0x0Du && rx[1] == 0x5Du && rx[2] == 0x00u);
    return 0;
}

static int check_mode_pair(mm_u32 reg, mm_u8 first, mm_u8 second)
{
    mm_u8 rx[2];

    read_data(1, 0x40u, 888u, reg, 4u, rx, 2u);
    CHECK(rx[0] == first && rx[1] == second);
    return 0;
}

static int test_psram_octal(void)
{
    static const mm_u8 data[4] = { 0xA1u, 0xB2u, 0xC3u, 0xD4u };
    static const mm_u8 mode[2] = { 0x30u, 0x77u };
    mm_u8 rx[4];

    CHECK(attach("1:psram:type=octal"));
    write_data(1, 0x8080u, 888u, 0x1FFFFFEu, 4u, data, 4u);
    read_data(1, 0x0000u, 888u, 0x1FFFFFEu, 4u, rx, 4u);
    CHECK(memcmp(rx, data, 4u) == 0);
    CHECK(peek(1, 0u) == 0xC3u);
    write_data(1, 0xA0u, 888u, 0x100u, 4u, data, 4u);
    read_data(1, 0x20u, 888u, 0x100u, 4u, rx, 4u);
    CHECK(memcmp(rx, data, 4u) == 0);
    CHECK(read_one(1, 0x20u, 188u, 0x100u, 4u) == 0xFFu);
    CHECK(read_one(1, 0x20u, 888u, 0x100u, 3u) == 0xFFu);

    CHECK(check_mode_pair(0u, 0x09u, 0x0Du) == 0);
    CHECK(check_mode_pair(1u, 0x0Du, 0xDFu) == 0);
    CHECK(check_mode_pair(2u, 0xDFu, 0x00u) == 0);
    CHECK(check_mode_pair(3u, 0x00u, 0x40u) == 0);
    CHECK(check_mode_pair(4u, 0x40u, 0x05u) == 0);
    CHECK(check_mode_pair(8u, 0x05u, 0x09u) == 0);

    write_data(1, 0xC0u, 888u, 0u, 4u, mode, 2u);
    write_data(1, 0xC0u, 888u, 1u, 4u, mode, 2u);
    CHECK(check_mode_pair(0u, 0x30u, 0x0Du) == 0);
    write_data(1, 0xC0u, 888u, 8u, 4u, mode, 1u);
    CHECK(check_mode_pair(8u, 0x30u, 0x30u) == 0);

    command(1, 0xFFu, 880u, 0u, 3u);
    CHECK(check_mode_pair(8u, 0x05u, 0x09u) == 0);
    CHECK(peek(1, 0x100u) == 0xA1u);
    return 0;
}

struct test_case {
    const char *name;
    int (*run)(void);
};

int main(void)
{
    static const struct test_case tests[] = {
        { "parser", test_parser },
        { "registry", test_registry },
        { "nor identity", test_nor_identity },
        { "nor read and program", test_nor_read_program },
        { "nor erase", test_nor_erase },
        { "nor busy", test_nor_busy },
        { "nor status", test_nor_status },
        { "nor reset and power-down", test_nor_reset_and_power },
        { "nor address modes", test_nor_address_modes },
        { "nor file", test_nor_file },
        { "psram quad", test_psram_quad },
        { "psram octal", test_psram_octal }
    };
    size_t i;
    int rc = 0;

    mm_octospi_dev_set_clock(clock_100mhz);
    for (i = 0u; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (tests[i].run() != 0) {
            printf("octospi_dev_test: FAIL %s\n", tests[i].name);
            rc = 1;
        }
        mm_octospi_dev_shutdown_all();
    }
    if (rc == 0) {
        printf("octospi_dev_test: PASS\n");
    }
    return rc;
}
