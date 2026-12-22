/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "m33mu/spi_bus.h"
#include "m33mu/spiflash.h"

#define BUS 1
#define FLASH_SIZE 0x20000u

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static mm_u8 g_file[FLASH_SIZE + 64u];
static mm_u8 g_want[FLASH_SIZE];

static mm_bool make_file(char *path, size_t len, mm_u8 fill)
{
    int fd = mkstemp(path);
    FILE *f;
    size_t n;

    if (fd < 0) {
        return MM_FALSE;
    }
    close(fd);
    f = fopen(path, "wb");
    if (f == 0) {
        return MM_FALSE;
    }
    memset(g_file, fill, sizeof(g_file));
    n = fwrite(g_file, 1u, len, f);
    fclose(f);
    return (n == len) ? MM_TRUE : MM_FALSE;
}

static size_t load_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    size_t n;

    if (f == 0) {
        return 0u;
    }
    n = fread(g_file, 1u, sizeof(g_file), f);
    fclose(f);
    return n;
}

static mm_bool file_is_want(const char *path)
{
    return (load_file(path) == FLASH_SIZE &&
            memcmp(g_file, g_want, FLASH_SIZE) == 0) ? MM_TRUE : MM_FALSE;
}

static mm_bool array_is_want(void)
{
    mm_u8 *data = 0;
    size_t size = 0u;

    if (!mm_spiflash_get_storage(0u, &data, &size) || size != FLASH_SIZE) {
        return MM_FALSE;
    }
    return (memcmp(data, g_want, FLASH_SIZE) == 0) ? MM_TRUE : MM_FALSE;
}

static mm_bool attach(const char *path)
{
    char spec[300];
    struct mm_spiflash_cfg cfg;

    snprintf(spec, sizeof(spec), "SPI1:file=%s:size=0x%x", path, FLASH_SIZE);
    if (!mm_spiflash_parse_spec(spec, &cfg)) {
        return MM_FALSE;
    }
    return mm_spiflash_register_cfg(&cfg);
}

static void detach(void)
{
    mm_spiflash_shutdown_all();
    mm_spi_bus_clear();
}

static void send(const mm_u8 *tx, size_t len)
{
    size_t i;

    for (i = 0u; i < len; ++i) {
        (void)mm_spi_bus_xfer(BUS, tx[i]);
    }
}

static void command(mm_u8 code)
{
    send(&code, 1u);
    mm_spi_bus_end(BUS);
}

static void erase(mm_u8 code, mm_u32 addr)
{
    mm_u8 tx[4];

    tx[0] = code;
    tx[1] = (mm_u8)(addr >> 16);
    tx[2] = (mm_u8)(addr >> 8);
    tx[3] = (mm_u8)addr;
    send(tx, sizeof(tx));
    mm_spi_bus_end(BUS);
}

static void program(mm_u32 addr, const mm_u8 *data, size_t len)
{
    mm_u8 tx[4];

    tx[0] = 0x02u;
    tx[1] = (mm_u8)(addr >> 16);
    tx[2] = (mm_u8)(addr >> 8);
    tx[3] = (mm_u8)addr;
    send(tx, sizeof(tx));
    send(data, len);
    mm_spi_bus_end(BUS);
}

static int run_operations(const char *path)
{
    static const mm_u8 data[4] = { 0x12u, 0x34u, 0x56u, 0x78u };
    static const mm_u8 mask[1] = { 0x0Fu };
    static const mm_u8 rdid[1] = { 0x9Fu };
    static const mm_u8 read_cmd[4] = { 0x03u, 0x00u, 0x10u, 0xFEu };
    static const mm_u8 lock[2] = { 0x01u, 0x1Cu };
    mm_u8 *storage = 0;
    size_t size = 0u;

    CHECK(array_is_want());
    CHECK(mm_spiflash_get_storage(0u, &storage, &size));

    send(rdid, sizeof(rdid));
    CHECK(mm_spi_bus_xfer(BUS, 0u) == 0xC2u);
    CHECK(mm_spi_bus_xfer(BUS, 0u) == 0x20u);
    CHECK(mm_spi_bus_xfer(BUS, 0u) == 17u);
    mm_spi_bus_end(BUS);

    erase(0x20u, 0x1234u);
    CHECK(array_is_want());

    command(0x06u);
    erase(0x20u, 0x1234u);
    memset(&g_want[0x1000], 0xFF, 0x1000u);
    CHECK(array_is_want());
    CHECK(file_is_want(path));

    program(0x10FEu, data, sizeof(data));
    CHECK(array_is_want());

    /* The page address wraps: 0x10FE, 0x10FF, 0x1000, 0x1001. */
    command(0x06u);
    program(0x10FEu, data, sizeof(data));
    g_want[0x10FE] = 0x12u;
    g_want[0x10FF] = 0x34u;
    g_want[0x1000] = 0x56u;
    g_want[0x1001] = 0x78u;
    CHECK(array_is_want());
    CHECK(file_is_want(path));

    send(read_cmd, sizeof(read_cmd));
    CHECK(mm_spi_bus_xfer(BUS, 0u) == 0x12u);
    CHECK(mm_spi_bus_xfer(BUS, 0u) == 0x34u);
    mm_spi_bus_end(BUS);

    storage[0x40] = 0xA5u;
    g_want[0x40] = 0xA5u;
    command(0x06u);
    program(0x10FFu, mask, sizeof(mask));
    g_want[0x10FF] = 0x04u;
    CHECK(array_is_want());
    CHECK(file_is_want(path));

    command(0x06u);
    erase(0xD8u, 0x1FFFFu);
    memset(&g_want[0x10000], 0xFF, 0x10000u);
    CHECK(array_is_want());
    CHECK(file_is_want(path));

    command(0x06u);
    command(0xC7u);
    memset(g_want, 0xFF, sizeof(g_want));
    CHECK(array_is_want());
    CHECK(file_is_want(path));

    command(0x06u);
    program(0x0u, data, sizeof(data));
    memcpy(g_want, data, sizeof(data));

    CHECK(!mm_spiflash_is_locked(mm_spiflash_get_for_bus(BUS)));
    command(0x06u);
    send(lock, sizeof(lock));
    mm_spi_bus_end(BUS);
    CHECK(mm_spiflash_is_locked(mm_spiflash_get_for_bus(BUS)));
    CHECK(mm_spi_bus_xfer(BUS, 0x05u) == 0x1Cu);
    mm_spi_bus_end(BUS);

    detach();
    CHECK(mm_spiflash_count() == 0u);
    CHECK(file_is_want(path));
    return 0;
}

static int test_file(size_t len, size_t opened_len, mm_bool missing)
{
    char path[] = "/tmp/m33mu_spiflash_nor_XXXXXX";
    int rc;

    CHECK(make_file(path, len, 0x5Au));
    if (missing) {
        unlink(path);
    }
    memset(g_want, 0xFF, sizeof(g_want));
    memset(g_want, 0x5A, (len < FLASH_SIZE) ? len : FLASH_SIZE);
    CHECK(attach(path));
    CHECK(load_file(path) == opened_len);
    CHECK(memcmp(g_file, g_want, FLASH_SIZE) == 0);
    rc = run_operations(path);
    detach();
    unlink(path);
    return rc;
}

int main(void)
{
    int rc = 0;

    if (test_file(FLASH_SIZE, FLASH_SIZE, MM_FALSE) != 0) {
        printf("spiflash_nor_array_test: FAIL existing file\n");
        rc = 1;
    }
    if (test_file(100u, FLASH_SIZE, MM_FALSE) != 0) {
        printf("spiflash_nor_array_test: FAIL short file\n");
        rc = 1;
    }
    if (test_file(0u, FLASH_SIZE, MM_TRUE) != 0) {
        printf("spiflash_nor_array_test: FAIL missing file\n");
        rc = 1;
    }
    if (test_file(FLASH_SIZE + 10u, FLASH_SIZE + 10u, MM_FALSE) != 0) {
        printf("spiflash_nor_array_test: FAIL oversized file\n");
        rc = 1;
    }
    if (rc == 0) {
        printf("spiflash_nor_array_test: PASS\n");
    }
    return rc;
}
