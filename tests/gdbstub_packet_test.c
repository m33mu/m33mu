/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "m33mu/memmap.h"

#include "../src/gdbstub.c"

static int test_gdb_send_packet_keeps_full_1020_char_payload(void)
{
    int fds[2];
    char payload[1021];
    char out[1032];
    ssize_t n;
    size_t i;
    unsigned char csum = 0;

    if (pipe(fds) != 0) {
        printf("gdbstub_packet_test: pipe failed\n");
        return 1;
    }

    for (i = 0; i < 1020u; ++i) {
        payload[i] = (char)((i & 1u) ? 'b' : 'a');
        csum += (unsigned char)payload[i];
    }
    payload[1020] = '\0';

    gdb_send_packet(fds[1], payload);
    close(fds[1]);
    n = read(fds[0], out, sizeof(out));
    close(fds[0]);

    if (n != 1024) {
        printf("gdbstub_packet_test: packet len=%ld expected=1024\n", (long)n);
        return 1;
    }
    if (out[0] != '$') {
        printf("gdbstub_packet_test: missing packet prefix\n");
        return 1;
    }
    if (memcmp(out + 1, payload, 1020u) != 0) {
        printf("gdbstub_packet_test: payload truncated or corrupted\n");
        return 1;
    }
    if (out[1021] != '#') {
        printf("gdbstub_packet_test: missing checksum separator\n");
        return 1;
    }
    if (out[1022] != nibble_to_hex((mm_u8)((csum >> 4) & 0x0fu)) ||
        out[1023] != nibble_to_hex((mm_u8)(csum & 0x0fu))) {
        printf("gdbstub_packet_test: checksum mismatch\n");
        return 1;
    }
    return 0;
}

static int test_monitor_fault_clock_with_argument_adds_clock(void)
{
    int fds[2];
    struct mm_gdb_stub stub;
    struct mm_memmap map;
    char payload[512];
    char encoded[sizeof(payload)];
    const char *cmd = "monitor fault clock 123";
    struct mmio_region regions[1];

    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) {
        printf("gdbstub_packet_test: socketpair failed\n");
        return 1;
    }

    memset(&stub, 0, sizeof(stub));
    memset(&map, 0, sizeof(map));
    memset(regions, 0, sizeof(regions));
    mm_memmap_init(&map, regions, 1u);
    mm_gdb_stub_init(&stub);
    stub.connected = MM_TRUE;
    stub.client_fd = fds[1];

    strcpy(payload, "qRcmd,");
    if (hex_encode_bytes(cmd, strlen(cmd), encoded, sizeof(encoded)) == 0u) {
        printf("gdbstub_packet_test: failed to encode monitor command\n");
        close(fds[0]);
        close(fds[1]);
        return 1;
    }
    strcat(payload, encoded);
    gdb_send_packet(fds[0], payload);

    mm_gdb_stub_handle(&stub, 0, &map);

    close(fds[0]);
    close(fds[1]);

    if (stub.fault_clock_count != 1u || stub.fault_clocks[0] != 123u) {
        printf("gdbstub_packet_test: monitor fault clock argument was not accepted\n");
        return 1;
    }

    return 0;
}

/* Handles one request; MM_TRUE if the reply packet is exactly `want`. */
static mm_bool request_gets(struct mm_cpu *cpu, const char *exec_path, const char *request, const char *want)
{
    static struct mm_gdb_stub stub;
    struct mm_memmap map;
    struct mmio_region regions[1];
    char wire[4096];
    char packet[4096];
    size_t len = 0;
    ssize_t n;
    int fds[2];

    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) {
        return MM_FALSE;
    }
    memset(&map, 0, sizeof(map));
    memset(regions, 0, sizeof(regions));
    mm_memmap_init(&map, regions, 1u);
    mm_gdb_stub_init(&stub);
    stub.connected = MM_TRUE;
    stub.client_fd = fds[1];
    if (exec_path != 0) {
        mm_gdb_stub_set_exec_path(&stub, exec_path);
    }
    gdb_send_packet(fds[0], request);
    mm_gdb_stub_handle(&stub, cpu, &map);
    close(fds[1]);
    while ((n = read(fds[0], wire + len, sizeof(wire) - 1u - len)) > 0) {
        len += (size_t)n;
    }
    close(fds[0]);
    wire[len] = '\0';
    snprintf(packet, sizeof(packet), "$%s#", want);
    if (strstr(wire, packet) == 0) {
        printf("gdbstub_packet_test: %s: got %s\n", request, wire);
        return MM_FALSE;
    }
    return MM_TRUE;
}

static int test_register_numbers(void)
{
    static struct mm_cpu cpu;

    memset(&cpu, 0, sizeof(cpu));
    cpu.r[3] = 0x12345678u;
    cpu.psplim_ns = 0x20001000u;
    if (!request_gets(&cpu, 0, "p3", "78563412") || !request_gets(&cpu, 0, "p18", "00100020") ||
        !request_gets(&cpu, 0, "p19", "E01") ||
        !request_gets(&cpu, 0, "p100000003", "E01") || !request_gets(&cpu, 0, "P100000003=00000000", "E01") ||
        !request_gets(&cpu, 0, "P3=efbeadde", "OK") || cpu.r[3] != 0xDEADBEEFu) {
        return 1;
    }
    return 0;
}

static int test_xfer_range(void)
{
    static struct mm_cpu cpu;
    char rest[2048];

    memset(&cpu, 0, sizeof(cpu));
    snprintf(rest, sizeof(rest), "l%s", target_xml + 1);
    if (!request_gets(&cpu, "/fw.elf", "qXfer:exec-file:read:0,3", "m/fw") ||
        !request_gets(&cpu, "/fw.elf", "qXfer:exec-file:read:4,40", "lelf") ||
        !request_gets(&cpu, "/fw.elf", "qXfer:exec-file:read:4,ffffffff", "lelf") ||
        !request_gets(&cpu, "/fw.elf", "qXfer:exec-file:read:7,1", "l") ||
        !request_gets(&cpu, "/fw.elf", "qXfer:exec-file:read:100000000,1", "E01") ||
        !request_gets(&cpu, 0, "qXfer:features:read:target.xml:0,5", "m<?xml") ||
        !request_gets(&cpu, 0, "qXfer:features:read:target.xml:fffffff0,20", "l") ||
        !request_gets(&cpu, 0, "qXfer:features:read:target.xml:1,ffffffff", rest)) {
        return 1;
    }
    return 0;
}

static size_t hex_decode_bytes_n(const char *in, size_t n, char *out)
{
    size_t i;
    for (i = 0; i + 1u < n; i += 2u) {
        unsigned int v = 0;
        if (sscanf(in + i, "%2x", &v) != 1) break;
        out[i / 2u] = (char)v;
    }
    return n / 2u;
}

/* A console message longer than one packet arrives whole: every O packet
 * fits the packet buffer, so none loses its last hex digit. */
static int test_long_console_message_arrives_whole(void)
{
    int fds[2];
    struct mm_gdb_stub stub;
    char msg[1201];
    static char wire[8192];
    char got[sizeof(msg)];
    size_t got_len = 0;
    ssize_t n;
    size_t len = 0;
    char *p;
    size_t i;

    for (i = 0; i < sizeof(msg) - 1u; ++i) {
        msg[i] = (char)('a' + (i % 26u));
    }
    msg[sizeof(msg) - 1u] = '\0';
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) {
        printf("gdbstub_packet_test: socketpair failed\n");
        return 1;
    }
    memset(&stub, 0, sizeof(stub));
    mm_gdb_stub_init(&stub);
    stub.client_fd = fds[1];
    gdb_send_console(&stub, msg);
    close(fds[1]);
    while ((n = read(fds[0], wire + len, sizeof(wire) - 1u - len)) > 0) {
        len += (size_t)n;
    }
    close(fds[0]);
    wire[len] = '\0';

    for (p = wire; (p = strchr(p, '$')) != 0; ) {
        char *end = strchr(p, '#');
        size_t hex;
        if (end == 0 || p[1] != 'O') {
            printf("gdbstub_packet_test: not a console packet\n");
            return 1;
        }
        hex = (size_t)(end - p - 2);
        if ((hex & 1u) != 0u || got_len + hex / 2u > sizeof(got)) {
            printf("gdbstub_packet_test: console packet with %lu hex digits\n", (unsigned long)hex);
            return 1;
        }
        got_len += hex_decode_bytes_n(p + 2, hex, got + got_len);
        p = end;
    }
    if (got_len != sizeof(msg) - 1u || memcmp(got, msg, got_len) != 0) {
        printf("gdbstub_packet_test: console message came back as %lu bytes\n", (unsigned long)got_len);
        return 1;
    }
    return 0;
}

static enum mm_bus_verdict refuse_all(void *opaque, enum mm_access_type type,
                                      enum mm_sec_state sec, mm_u32 addr, mm_u32 size)
{
    (void)opaque;
    (void)sec;
    (void)addr;
    (void)size;
    return type == MM_ACCESS_EXEC ? MM_BUS_ERROR : MM_BUS_RAZWI;
}

/* The debugger reads and writes memory that the bus refuses to the CPU. */
static int test_debugger_passes_the_bus_filter(void)
{
    static mm_u8 ram[16];
    struct mmio_region regions[1];
    struct mm_target_cfg cfg;
    struct mm_memmap map;
    mm_u8 v = 0u;

    memset(regions, 0, sizeof(regions));
    memset(&cfg, 0, sizeof(cfg));
    cfg.ram_base_ns = 0x20000000u;
    cfg.ram_size_ns = sizeof(ram);
    mm_memmap_init(&map, regions, 1u);
    (void)mm_memmap_configure_ram(&map, &cfg, ram, MM_FALSE);
    mm_memmap_set_bus_filter(&map, refuse_all, 0);
    ram[1] = 0x5Au;
    if (!gdb_read8(&map, MM_NONSECURE, 0x20000001u, &v) || v != 0x5Au ||
        !gdb_write8(&map, MM_NONSECURE, 0x20000001u, 0xA5u) || ram[1] != 0xA5u ||
        mm_memmap_access_mode() != MM_ACCESS_MODE_CPU) {
        printf("gdbstub_packet_test: the bus filter stopped the debugger\n");
        return 1;
    }
    if (!mm_memmap_read8(&map, MM_NONSECURE, 0x20000001u, &v) || v != 0u) {
        printf("gdbstub_packet_test: the bus filter did not stop the CPU\n");
        return 1;
    }
    return 0;
}

int main(void)
{
    if (test_debugger_passes_the_bus_filter() != 0) return 1;
    if (test_gdb_send_packet_keeps_full_1020_char_payload() != 0) return 1;
    if (test_long_console_message_arrives_whole() != 0) return 1;
    if (test_monitor_fault_clock_with_argument_adds_clock() != 0) return 1;
    if (test_register_numbers() != 0) return 1;
    if (test_xfer_range() != 0) return 1;
    {
        struct mm_gdb_stub stub;
        struct mm_memmap map;
        struct mmio_region regions[1];
        mm_u8 flash[8] = {
            0x00, 0xbf, /* nop */
            0x42, 0xf4, 0x80, 0x22, /* 32-bit Thumb insn */
            0x00, 0xbf /* nop */
        };

        memset(regions, 0, sizeof(regions));
        memset(&map, 0, sizeof(map));
        mm_memmap_init(&map, regions, 1u);
        map.flash.buffer = flash;
        map.flash.length = sizeof(flash);
        map.flash.base = 0x08000000u;
        map.flash_base_s = 0x08000000u;
        map.flash_base_ns = 0x08000000u;
        map.flash_size_s = sizeof(flash);
        map.flash_size_ns = sizeof(flash);

        mm_gdb_stub_init(&stub);
        if (!gdb_install_breakpoint(&stub, &map, MM_NONSECURE, 0x08000004u)) {
            printf("gdbstub_packet_test: failed to install canonicalized breakpoint\n");
            return 1;
        }
        if (!stub.breakpoints[0].valid || stub.breakpoints[0].addr != 0x08000003u ||
            stub.breakpoints[0].len != 4u) {
            printf("gdbstub_packet_test: breakpoint was not canonicalized to 32-bit boundary\n");
            return 1;
        }
        if (flash[2] != 0x00 || flash[3] != 0xbe || flash[4] != 0x00 || flash[5] != 0xbe) {
            printf("gdbstub_packet_test: 32-bit breakpoint patch was not written at instruction start\n");
            return 1;
        }
        if (!gdb_remove_breakpoint(&stub, &map, MM_NONSECURE, 0x08000004u)) {
            printf("gdbstub_packet_test: failed to remove canonicalized breakpoint\n");
            return 1;
        }
        if (flash[2] != 0x42 || flash[3] != 0xf4 || flash[4] != 0x80 || flash[5] != 0x22) {
            printf("gdbstub_packet_test: 32-bit breakpoint restore failed\n");
            return 1;
        }
    }
    return 0;
}
