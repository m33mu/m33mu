/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "m33mu/spiflash.h"
#include "m33mu/nor_array.h"
#include "m33mu/spi_bus.h"
#include "m33mu/mmio.h"
#include "m33mu/mem_prot.h"
#include "m33mu/gpio.h"

#define SPIFLASH_MAX 8
#define SPIFLASH_PAGE_SIZE 256u

enum spiflash_state {
    SPIFLASH_IDLE = 0,
    SPIFLASH_ADDR,
    SPIFLASH_READ,
    SPIFLASH_PP,
    SPIFLASH_STATUS_READ,
    SPIFLASH_STATUS_WRITE
};

struct mm_spiflash {
    int bus;
    struct mm_nor_array nor;
    mm_bool locked;
    mm_bool write_enable;
    mm_u8 status_bp; /* block protection bits (BP2..BP0) */
    mm_u8 cmd;
    mm_u32 addr;
    mm_u32 page_base;
    int dummy_left;
    mm_u8 addr_bytes[4];
    int addr_need;
    int addr_have;
    enum spiflash_state state;
    mm_bool mmap;
    mm_u32 mmap_base;
    mm_bool cs_valid;
    mm_u32 cs_mask;
    int cs_bank;
    int cs_pin;
    mm_u8 cs_level;
};

static struct mm_spiflash g_spiflash[SPIFLASH_MAX];
static size_t g_spiflash_count = 0;

/* Optional decrypt hook registered by OTFDEC (or similar peripheral) */
static mm_spiflash_decrypt_fn g_decrypt_fn = 0;
static void *g_decrypt_opaque = 0;

mm_bool mm_spiflash_set_decrypt_hook(mm_spiflash_decrypt_fn fn, void *opaque)
{
    g_decrypt_fn = fn;
    g_decrypt_opaque = opaque;
    return MM_TRUE;
}

static mm_bool spiflash_trace_enabled(void)
{
    static mm_bool init = MM_FALSE;
    static mm_bool enabled = MM_FALSE;
    if (!init) {
        const char *env = getenv("M33MU_SPI_TRACE");
        enabled = (env != 0 && env[0] != '\0') ? MM_TRUE : MM_FALSE;
        init = MM_TRUE;
    }
    return enabled;
}

static void spiflash_set_locked(struct mm_spiflash *flash, mm_bool locked)
{
    mm_bool prev;
    if (flash == 0) {
        return;
    }
    prev = flash->locked;
    flash->locked = locked ? MM_TRUE : MM_FALSE;
    if (prev != flash->locked) {
        printf("[SPI_FLASH] SPI%d %s\n",
               flash->bus,
               flash->locked ? "locked" : "unlocked");
    }
}

void mm_spiflash_set_cs(struct mm_spiflash *flash, mm_u8 level)
{
    mm_u8 prev;
    if (flash == 0 || !flash->cs_valid) {
        return;
    }
    prev = flash->cs_level;
    flash->cs_level = level ? 1u : 0u;
    if (prev == flash->cs_level) {
        return;
    }
    if (flash->cs_level != 0u) {
        mm_spiflash_cs_deassert(flash);
        if (spiflash_trace_enabled()) {
            printf("[SPI] SPI%d CS deasserted (P%c%d)\n",
                   flash->bus,
                   (char)('A' + flash->cs_bank),
                   flash->cs_pin);
        }
    } else {
        if (spiflash_trace_enabled()) {
            printf("[SPI] SPI%d CS asserted (P%c%d)\n",
                   flash->bus,
                   (char)('A' + flash->cs_bank),
                   flash->cs_pin);
        }
    }
}

static mm_u8 spiflash_sample_cs(struct mm_spiflash *flash)
{
    mm_u8 level = 1u;
    mm_u32 moder;
    mm_u32 mode_bits;
    if (flash == 0 || !flash->cs_valid) {
        return 0u;
    }
    if (!mm_gpio_bank_reader_present()) {
        return 1u;
    }
    moder = mm_gpio_bank_read_moder(flash->cs_bank);
    mode_bits = (moder >> (flash->cs_pin * 2)) & 0x3u;
    if (mode_bits != 1u) {
        level = 1u;
    } else {
        level = (mm_gpio_bank_read(flash->cs_bank) & flash->cs_mask) ? 1u : 0u;
    }
    if (level != flash->cs_level) {
        mm_spiflash_set_cs(flash, level);
    }
    return level;
}

static mm_u8 spiflash_cs_level(void *opaque)
{
    struct mm_spiflash *flash = (struct mm_spiflash *)opaque;
    if (flash == 0) {
        return 1u;
    }
    if (!flash->cs_valid) {
        return 0u;
    }
    return spiflash_sample_cs(flash);
}

static void spiflash_set_bp(struct mm_spiflash *flash, mm_u8 bp)
{
    if (flash == 0) {
        return;
    }
    flash->status_bp = (mm_u8)(bp & 0x1Cu);
    spiflash_set_locked(flash, (flash->status_bp != 0u) ? MM_TRUE : MM_FALSE);
}

static mm_u8 spiflash_status(const struct mm_spiflash *flash)
{
    mm_u8 st = 0;
    if (flash == 0) {
        return 0;
    }
    if (flash->write_enable) st |= 0x02u;
    st |= flash->status_bp;
    return st;
}

static void spiflash_erase_range(struct mm_spiflash *flash, mm_u32 addr, mm_u32 size)
{
    mm_nor_array_erase(&flash->nor, addr, size);
    mm_nor_array_sync(&flash->nor);
}

static mm_u8 spiflash_bus_xfer(void *opaque, mm_u8 out)
{
    struct mm_spiflash *flash = (struct mm_spiflash *)opaque;
    mm_u8 cs_level;
    if (flash == 0) {
        return 0xFFu;
    }
    cs_level = spiflash_sample_cs(flash);
    if (flash->cs_valid && cs_level != 0u) {
        if (spiflash_trace_enabled()) {
            printf("[SPI] SPI%d CS high -> drop 0x%02x\n", flash->bus, out);
        }
        return 0xFFu;
    }
    return mm_spiflash_xfer(flash, out);
}

static void spiflash_bus_end(void *opaque)
{
    struct mm_spiflash *flash = (struct mm_spiflash *)opaque;
    if (flash == 0) {
        return;
    }
    mm_spiflash_cs_deassert(flash);
}

mm_u8 mm_spiflash_xfer(struct mm_spiflash *flash, mm_u8 out)
{
    mm_u8 resp = 0xFFu;
    if (flash == 0) {
        return 0;
    }

    switch (flash->state) {
    case SPIFLASH_IDLE:
        flash->cmd = out;
        flash->addr = 0;
        flash->addr_have = 0;
        flash->addr_need = 0;
        switch (out) {
        case 0x06: /* WREN */
            flash->write_enable = MM_TRUE;
            return 0xFFu;
        case 0x04: /* WRDI */
            flash->write_enable = MM_FALSE;
            return 0xFFu;
        case 0x05: /* RDSR */
            flash->state = SPIFLASH_STATUS_READ;
            return spiflash_status(flash);
        case 0x01: /* WRSR */
            flash->state = SPIFLASH_STATUS_WRITE;
            return 0xFFu;
        case 0x9F: /* RDID */
            flash->state = SPIFLASH_READ;
            flash->addr = 0;
            return 0xC2u; /* generic manufacturer (Macronix) */
        case 0x03: /* READ */
        case 0x0B: /* FAST READ */
            flash->addr_need = 3;
            flash->state = SPIFLASH_ADDR;
            return 0xFFu;
        case 0x02: /* PAGE PROGRAM */
            flash->addr_need = 3;
            flash->state = SPIFLASH_ADDR;
            return 0xFFu;
        case 0x20: /* SECTOR ERASE (4K) */
        case 0xD8: /* BLOCK ERASE (64K) */
        case 0xC7: /* CHIP ERASE */
        case 0x60:
            flash->addr_need = (out == 0xC7 || out == 0x60) ? 0 : 3;
            if (flash->addr_need == 0) {
                if (flash->write_enable) {
                    spiflash_erase_range(flash, 0, flash->nor.size);
                    flash->write_enable = MM_FALSE;
                }
                return 0xFFu;
            }
            flash->state = SPIFLASH_ADDR;
            return 0xFFu;
        case 0xB7: /* Enter 4-byte address mode */
        case 0xE9: /* Exit 4-byte address mode */
        case 0x12: /* PP4 */
        case 0x13: /* READ4 */
        case 0xDC: /* Sector erase 4-byte */
            if (spiflash_trace_enabled()) printf("[SPI] 4-byte mode command 0x%02x not supported, ignoring\n", out);
            flash->state = SPIFLASH_IDLE;
            return 0xFFu;
        default:
            return 0xFFu;
        }
        break;
    case SPIFLASH_ADDR:
        flash->addr_bytes[flash->addr_have++] = out;
        if (flash->addr_have >= flash->addr_need) {
            flash->addr = ((mm_u32)flash->addr_bytes[0] << 16) |
                          ((mm_u32)flash->addr_bytes[1] << 8) |
                          ((mm_u32)flash->addr_bytes[2]);
            flash->page_base = flash->addr & ~(SPIFLASH_PAGE_SIZE - 1u);
            if (flash->cmd == 0x03 || flash->cmd == 0x0B) {
                flash->dummy_left = (flash->cmd == 0x0B) ? 1 : 0;
                flash->state = SPIFLASH_READ;
            } else if (flash->cmd == 0x02) {
                flash->state = SPIFLASH_PP;
            } else if (flash->cmd == 0x20) {
                if (flash->write_enable) {
                    spiflash_erase_range(flash, flash->addr & ~0xFFFu, 0x1000u);
                    flash->write_enable = MM_FALSE;
                }
                flash->state = SPIFLASH_IDLE;
            } else if (flash->cmd == 0xD8) {
                if (flash->write_enable) {
                    spiflash_erase_range(flash, flash->addr & ~0xFFFFu, 0x10000u);
                    flash->write_enable = MM_FALSE;
                }
                flash->state = SPIFLASH_IDLE;
            } else {
                flash->state = SPIFLASH_IDLE;
            }
        }
        return 0xFFu;
    case SPIFLASH_READ:
        if (flash->cmd == 0x9F) {
            /* Return a 3-byte JEDEC ID stream. The third byte encodes
             * the flash capacity as log2(size_bytes) so the guest driver
             * can derive the real geometry of the backing image. */
            if (flash->addr == 0) resp = 0xC2u;
            else if (flash->addr == 1) resp = 0x20u;
            else resp = mm_nor_array_log2(flash->nor.size);
            flash->addr++;
            return resp;
        }
        if (flash->dummy_left > 0) {
            flash->dummy_left--;
            return 0xFFu;
        }
        resp = mm_nor_array_read(&flash->nor, flash->addr);
        flash->addr++;
        return resp;
    case SPIFLASH_PP:
        if (flash->write_enable) {
            mm_nor_array_program(&flash->nor, flash->addr, out);
        }
        flash->addr++;
        if ((flash->addr & ~(SPIFLASH_PAGE_SIZE - 1u)) != flash->page_base) {
            flash->addr = flash->page_base;
        }
        return 0xFFu;
    case SPIFLASH_STATUS_READ:
        return spiflash_status(flash);
    case SPIFLASH_STATUS_WRITE:
        if (flash->write_enable) {
            spiflash_set_bp(flash, (mm_u8)(out & 0x1Cu));
            flash->write_enable = MM_FALSE;
        }
        flash->state = SPIFLASH_IDLE;
        return 0xFFu;
    default:
        break;
    }
    return 0xFFu;
}

void mm_spiflash_cs_deassert(struct mm_spiflash *flash)
{
    if (flash == 0) {
        return;
    }
    if (flash->state == SPIFLASH_PP) {
        mm_nor_array_sync(&flash->nor);
    }
    if (flash->cmd == 0x02) {
        flash->write_enable = MM_FALSE;
    }
    flash->state = SPIFLASH_IDLE;
    flash->cmd = 0;
    flash->addr = 0;
    flash->addr_have = 0;
    flash->addr_need = 0;
    flash->dummy_left = 0;
}

mm_bool mm_spiflash_is_locked(const struct mm_spiflash *flash)
{
    if (flash == 0) {
        return MM_FALSE;
    }
    return flash->locked;
}

/*
 * Read a byte from the flash, applying the decrypt hook if registered.
 * The hook is called once per 16-byte aligned block; subsequent bytes in the
 * same block are served from the decrypted copy without another AES call.
 */
static mm_u8 spiflash_read_byte_decrypt(const struct mm_spiflash *flash,
                                        mm_u32 offset)
{
    mm_u8 block[16];
    mm_u32 block_off;
    mm_u32 byte_addr;
    mm_u32 i;

    if (g_decrypt_fn == 0) {
        return mm_nor_array_read(&flash->nor, offset);
    }

    /* Build the absolute mmap address for the decrypt hook */
    byte_addr = flash->mmap_base + offset;

    /* Fetch aligned 16-byte block from flash */
    block_off = offset & ~0xFu;
    for (i = 0u; i < 16u; i++) {
        if (block_off + i < flash->nor.size) {
            block[i] = mm_nor_array_read(&flash->nor, block_off + i);
        } else {
            block[i] = 0xFFu;
        }
    }

    /* Try decrypt; hook returns MM_FALSE if address not covered */
    if (g_decrypt_fn(g_decrypt_opaque, byte_addr & ~0xFu, block)) {
        return block[offset & 0xFu];
    }
    return mm_nor_array_read(&flash->nor, offset);
}

static mm_bool spiflash_mmio_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out)
{
    struct mm_spiflash *flash = (struct mm_spiflash *)opaque;
    mm_u32 v = 0;
    if (flash == 0 || value_out == 0) {
        return MM_FALSE;
    }
    if (mm_spiflash_is_locked(flash)) {
        return MM_FALSE;
    }
    if (offset + size_bytes > flash->nor.size) {
        return MM_FALSE;
    }
    if (size_bytes == 1u) {
        v = spiflash_read_byte_decrypt(flash, offset);
    } else if (size_bytes == 2u) {
        v = (mm_u32)spiflash_read_byte_decrypt(flash, offset) |
            ((mm_u32)spiflash_read_byte_decrypt(flash, offset + 1u) << 8);
    } else if (size_bytes == 4u) {
        v = (mm_u32)spiflash_read_byte_decrypt(flash, offset) |
            ((mm_u32)spiflash_read_byte_decrypt(flash, offset + 1u) << 8) |
            ((mm_u32)spiflash_read_byte_decrypt(flash, offset + 2u) << 16) |
            ((mm_u32)spiflash_read_byte_decrypt(flash, offset + 3u) << 24);
    } else {
        return MM_FALSE;
    }
    *value_out = v;
    return MM_TRUE;
}

static mm_bool spiflash_mmio_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value)
{
    (void)opaque;
    (void)offset;
    (void)size_bytes;
    (void)value;
    return MM_FALSE;
}

static int parse_bus_index(const char *s)
{
    int n = 0;
    if (s == 0) return -1;
    if (strncmp(s, "SPI", 3) != 0) return -1;
    s += 3;
    if (*s < '0' || *s > '9') return -1;
    while (*s >= '0' && *s <= '9') {
        n = n * 10 + (*s - '0');
        s++;
    }
    if (*s != '\0') return -1;
    if (n < 0) return -1;
    return n;
}

static mm_bool parse_u32(const char *s, mm_u32 *out)
{
    char *end = 0;
    unsigned long v;
    if (s == 0 || out == 0) return MM_FALSE;
    v = strtoul(s, &end, 0);
    if (end == 0 || *end != '\0') return MM_FALSE;
    *out = (mm_u32)v;
    return MM_TRUE;
}

static mm_bool parse_gpio_name(const char *s, int *bank_out, int *pin_out)
{
    int bank;
    int pin = 0;
    const char *p;
    if (s == 0 || bank_out == 0 || pin_out == 0) return MM_FALSE;
    if (s[0] != 'P' && s[0] != 'p') return MM_FALSE;
    if (s[1] < 'A' || (s[1] > 'Z' && s[1] < 'a') || s[1] > 'z') return MM_FALSE;
    bank = (s[1] >= 'a') ? (s[1] - 'a') : (s[1] - 'A');
    p = s + 2;
    if (*p < '0' || *p > '9') return MM_FALSE;
    while (*p >= '0' && *p <= '9') {
        pin = (pin * 10) + (*p - '0');
        p++;
    }
    if (*p != '\0') return MM_FALSE;
    if (pin < 0 || pin > 15) return MM_FALSE;
    *bank_out = bank;
    *pin_out = pin;
    return MM_TRUE;
}

mm_bool mm_spiflash_parse_spec(const char *spec, struct mm_spiflash_cfg *out)
{
    char tmp[512];
    char *tok;
    mm_bool have_file = MM_FALSE;
    mm_bool have_size = MM_FALSE;
    if (spec == 0 || out == 0) return MM_FALSE;
    memset(out, 0, sizeof(*out));
    strncpy(tmp, spec, sizeof(tmp) - 1u);
    tmp[sizeof(tmp) - 1u] = '\0';
    tok = strtok(tmp, ":");
    if (tok == 0) return MM_FALSE;
    out->bus = parse_bus_index(tok);
    if (out->bus < 0) return MM_FALSE;
    while ((tok = strtok(0, ":")) != 0) {
        if (strncmp(tok, "file=", 5) == 0) {
            strncpy(out->path, tok + 5, sizeof(out->path) - 1u);
            out->path[sizeof(out->path) - 1u] = '\0';
            have_file = MM_TRUE;
        } else if (strncmp(tok, "size=", 5) == 0) {
            if (!parse_u32(tok + 5, &out->size)) return MM_FALSE;
            have_size = MM_TRUE;
        } else if (strncmp(tok, "mmap=", 5) == 0) {
            if (!parse_u32(tok + 5, &out->mmap_base)) return MM_FALSE;
            out->mmap = MM_TRUE;
        } else if (strncmp(tok, "cs=", 3) == 0) {
            if (!parse_gpio_name(tok + 3, &out->cs_bank, &out->cs_pin)) return MM_FALSE;
            out->cs_valid = MM_TRUE;
        } else {
            return MM_FALSE;
        }
    }
    if (!have_file || !have_size) return MM_FALSE;
    return MM_TRUE;
}

mm_bool mm_spiflash_register_cfg(const struct mm_spiflash_cfg *cfg)
{
    struct mm_spiflash *flash;
    struct mm_spi_device dev;
    if (cfg == 0) return MM_FALSE;
    if (g_spiflash_count >= SPIFLASH_MAX) return MM_FALSE;
    flash = &g_spiflash[g_spiflash_count++];
    memset(flash, 0, sizeof(*flash));
    flash->bus = cfg->bus;
    if (cfg->size == 0u || (cfg->size & (cfg->size - 1u)) != 0u) {
        fprintf(stderr, "spiflash: size 0x%x is not a power of two; rejecting\n", cfg->size);
        g_spiflash_count--;
        return MM_FALSE;
    }
    flash->mmap = cfg->mmap;
    flash->mmap_base = cfg->mmap_base;
    flash->cs_valid = cfg->cs_valid;
    flash->cs_bank = cfg->cs_bank;
    flash->cs_mask = (cfg->cs_valid && cfg->cs_pin >= 0) ? (1u << (mm_u32)cfg->cs_pin) : 0u;
    flash->cs_pin = cfg->cs_pin;
    flash->cs_level = 1u;
    if (!mm_nor_array_open(&flash->nor, cfg->path, cfg->size, "spiflash")) {
        return MM_FALSE;
    }
    /* --boot spiflash loads images through mm_spiflash_get_storage, unmarked. */
    flash->nor.whole_image = MM_TRUE;
    if (flash->mmap) {
        printf("[SPI_FLASH] SPI%d attached file=%s size=%lu mmap=0x%08lx\n",
               flash->bus,
               flash->nor.path,
               (unsigned long)flash->nor.size,
               (unsigned long)flash->mmap_base);
    } else {
        printf("[SPI_FLASH] SPI%d attached file=%s size=%lu\n",
               flash->bus,
               flash->nor.path,
               (unsigned long)flash->nor.size);
    }
    if (flash->cs_valid) {
        printf("[SPI_FLASH] SPI%d CS= P%c%d\n",
               flash->bus,
               (char)('A' + flash->cs_bank),
               (int)cfg->cs_pin);
    }
    memset(&dev, 0, sizeof(dev));
    dev.bus = flash->bus;
    dev.xfer = spiflash_bus_xfer;
    dev.end = spiflash_bus_end;
    dev.cs_level = spiflash_cs_level;
    dev.opaque = flash;
    if (!mm_spi_bus_register_device(&dev)) {
        fprintf(stderr, "[SPI_FLASH] failed to register SPI%d device\n", flash->bus);
        return MM_FALSE;
    }
    return MM_TRUE;
}

struct mm_spiflash *mm_spiflash_get_for_bus(int bus)
{
    size_t i;
    for (i = 0; i < g_spiflash_count; ++i) {
        if (g_spiflash[i].bus == bus) {
            return &g_spiflash[i];
        }
    }
    return 0;
}

void mm_spiflash_reset_all(void)
{
    size_t i;
    for (i = 0; i < g_spiflash_count; ++i) {
        mm_spiflash_cs_deassert(&g_spiflash[i]);
    }
}

void mm_spiflash_shutdown_all(void)
{
    size_t i;
    for (i = 0; i < g_spiflash_count; ++i) {
        printf("[SPI_FLASH] SPI%d disconnected\n", g_spiflash[i].bus);
        mm_nor_array_close(&g_spiflash[i].nor);
    }
    g_spiflash_count = 0;
}

size_t mm_spiflash_count(void)
{
    return g_spiflash_count;
}

mm_bool mm_spiflash_get_info(size_t index, struct mm_spiflash_info *out)
{
    const struct mm_spiflash *flash;
    if (out == 0 || index >= g_spiflash_count) {
        return MM_FALSE;
    }
    flash = &g_spiflash[index];
    memset(out, 0, sizeof(*out));
    out->bus = flash->bus;
    out->size = flash->nor.size;
    out->mmap = flash->mmap;
    out->mmap_base = flash->mmap_base;
    out->cs_valid = flash->cs_valid;
    out->cs_bank = flash->cs_bank;
    out->cs_pin = flash->cs_pin;
    snprintf(out->path, sizeof(out->path), "%s", flash->nor.path);
    return MM_TRUE;
}

mm_bool mm_spiflash_get_storage(size_t index, mm_u8 **data_out, size_t *size_out)
{
    const struct mm_spiflash *flash;
    if (data_out == 0 || size_out == 0 || index >= g_spiflash_count) {
        return MM_FALSE;
    }
    flash = &g_spiflash[index];
    *data_out = flash->nor.data;
    *size_out = flash->nor.size;
    return MM_TRUE;
}

void mm_spiflash_register_mmap_regions(struct mmio_bus *bus)
{
    size_t i;
    if (bus == 0) return;
    for (i = 0; i < g_spiflash_count; ++i) {
        struct mm_spiflash *flash = &g_spiflash[i];
        struct mmio_region reg;
        if (!flash->mmap) continue;
        memset(&reg, 0, sizeof(reg));
        reg.base = flash->mmap_base;
        reg.size = flash->nor.size;
        reg.opaque = flash;
        reg.read = spiflash_mmio_read;
        reg.write = spiflash_mmio_write;
        if (!mmio_bus_register_region(bus, &reg)) {
            fprintf(stderr, "[SPI_FLASH] failed to register mmap region SPI%d @0x%08lx size=%lu\n",
                    flash->bus,
                    (unsigned long)flash->mmap_base,
                    (unsigned long)flash->nor.size);
        }
    }
}

void mm_spiflash_register_prot_regions(struct mm_prot_ctx *prot)
{
    size_t i;
    if (prot == 0) return;
    for (i = 0; i < g_spiflash_count; ++i) {
        struct mm_spiflash *flash = &g_spiflash[i];
        if (!flash->mmap) continue;
        if (!mm_prot_add_region(prot, flash->mmap_base, flash->nor.size,
                                MM_PROT_PERM_READ | MM_PROT_PERM_EXEC, MM_SECURE)) {
            fprintf(stderr, "[SPI_FLASH] failed to add prot region SPI%d (S)\n", flash->bus);
        }
        if (!mm_prot_add_region(prot, flash->mmap_base, flash->nor.size,
                                MM_PROT_PERM_READ | MM_PROT_PERM_EXEC, MM_NONSECURE)) {
            fprintf(stderr, "[SPI_FLASH] failed to add prot region SPI%d (NS)\n", flash->bus);
        }
    }
}
