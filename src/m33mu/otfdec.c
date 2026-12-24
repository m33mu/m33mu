/* m33mu -- an ARMv8-M Emulator
 *
 * Copyright (C) 2025  Daniele Lacamera <root@danielinux.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * STM32 OTFDEC peripheral model.
 * Implements the 4-region AES-CTR decryption engine used by STM32H5/U585
 * for on-the-fly decryption of SPI-flash XIP regions.
 *
 * Reference: RM0481 (STM32H5) OTFDEC chapter, RM0456 (STM32U5) OTFDEC
 * chapter, and the STM32U5/STM32H5 CMSIS and HAL register definitions.
 *
 * The counter is the 128-bit value specified by RM0481, not a pair of
 * absolute addresses.  Its words, from most to least significant, are:
 *   NONCER1, NONCER0, {16'b0, region version},
 *   {2'b0, region number - 1, block address[31:4]}.
 * The AES key and counter words are supplied most-significant word first,
 * with each word in big-endian byte order (KEYR3..KEYR0 and offset 0xC..0x0
 * in the hardware data path).
 */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "m33mu/otfdec.h"
#include "mm_host_crypto.h"

/* -------------------------------------------------------------------------
 * Register layout
 * ------------------------------------------------------------------------- */

/* Top-level offsets */
#define OTFDEC_CR       0x000u
#define OTFDEC_PRIVCFGR 0x010u
#define OTFDEC_ISR      0x300u
#define OTFDEC_ICR      0x304u
#define OTFDEC_IER      0x308u
#define OTFDEC_VERR     0x3F4u
#define OTFDEC_IPIDR    0x3F8u
#define OTFDEC_SIDR     0x3FCu

/* VERR / IPIDR / SIDR reset values (RM0481 OTFDEC chapter) */
#define OTFDEC_VERR_RESET  0x00000010u
#define OTFDEC_IPIDR_RESET 0x00170041u
#define OTFDEC_SIDR_RESET  0xA3C5DD01u

/* CR bit 0 is ENC, not a global decryption enable.  CR=0 is decryption mode. */
#define OTFDEC_CR_ENC (1u << 0)

/* Per-region base: 0x20 + r*0x30.  Region 3 therefore starts at 0xB0 and
 * its NONCER1/KEYR0..KEYR2 are at 0xC0/0xC4..0xCC; they are not ISR/ICR/IER. */
#define OTFDEC_RX_BASE(r)    (0x20u + (mm_u32)(r) * 0x30u)

/* Per-region register offsets from region base */
#define OTFDEC_RX_CFGR_OFF    0x00u
#define OTFDEC_RX_START_OFF   0x04u
#define OTFDEC_RX_END_OFF     0x08u
#define OTFDEC_RX_NONCE0_OFF  0x0Cu  /* NONCE_LO */
#define OTFDEC_RX_NONCE1_OFF  0x10u  /* NONCE_HI */
#define OTFDEC_RX_KEY0_OFF    0x14u
#define OTFDEC_RX_KEY1_OFF    0x18u
#define OTFDEC_RX_KEY2_OFF    0x1Cu
#define OTFDEC_RX_KEY3_OFF    0x20u

/* RxCFGR bits */
#define CFGR_REG_EN         (1u << 0)
#define CFGR_CONFIGLOCK     (1u << 1)
#define CFGR_KEYLOCK        (1u << 2)
#define CFGR_MODE_SHIFT     4u
#define CFGR_MODE_MASK      (0x3u << CFGR_MODE_SHIFT)
#define CFGR_KEYCRC_SHIFT   8u
#define CFGR_KEYCRC_MASK    (0xFFu << CFGR_KEYCRC_SHIFT)
#define CFGR_VERSION_SHIFT  16u
#define CFGR_VERSION_MASK   (0xFFFFu << CFGR_VERSION_SHIFT)
#define CFGR_WRITABLE_MASK  (CFGR_REG_EN | CFGR_CONFIGLOCK | CFGR_KEYLOCK | \
                             CFGR_MODE_MASK | CFGR_VERSION_MASK)

#define OTFDEC_ADDR_READ_MASK 0x0FFFF000u /* bits 31:28 and 11:0 read as zero */
#define OTFDEC_RX_END_RESET   0x00000FFFu

#define OTFDEC_NREGIONS 4u

/* -------------------------------------------------------------------------
 * Per-region state
 * ------------------------------------------------------------------------- */
struct otfdec_region {
    mm_u32 cfgr;       /* RxCFGR */
    mm_u32 start_addr; /* RxSTARTADDR, retained in full for the range check */
    mm_u32 end_addr;   /* RxENDADDR, retained in full for the range check */
    mm_u32 nonce[2];   /* [0]=NONCE_LO(R0), [1]=NONCE_HI(R1) */
    mm_u32 key[4];     /* KEYR0..KEYR3 */

    /* KEYCRC is valid only after KEYR0..KEYR3 were written in that order.
     * key_written is a bit mask; key_next is the next required register. */
    mm_u8 key_written;
    mm_u8 key_next;

    /* One-block cache: avoids calling AES-ECB for every single byte read */
    mm_u32 cache_addr;  /* block-aligned address of cached block (or ~0u) */
    mm_u8  cache[16];   /* cached plaintext */
};

/* -------------------------------------------------------------------------
 * Top-level peripheral state
 * ------------------------------------------------------------------------- */
struct mm_otfdec {
    mm_u32 cr;
    mm_u32 isr;
    mm_u32 icr;
    mm_u32 ier;
    mm_u32 privcfgr;
    struct otfdec_region regions[OTFDEC_NREGIONS];
};

/* -------------------------------------------------------------------------
 * KEYCRC
 *
 * RM0481 uses CRC-8 with polynomial 0x07.  The four key words are processed
 * in KEYR0..KEYR3 order, most-significant byte first, with the per-word
 * initialization tags 0x00, 0x01, 0x02 and 0x03.  This is deliberately not
 * CRC-8/MAXIM (polynomial 0x31), which was used by the old model.
 * ------------------------------------------------------------------------- */
static mm_u8 otfdec_crc8_byte(mm_u8 crc, mm_u8 data)
{
    int b;

    crc = (mm_u8)(crc ^ data);
    for (b = 0; b < 8; b++) {
        if ((crc & 0x80u) != 0u) {
            crc = (mm_u8)((crc << 1) ^ 0x07u);
        } else {
            crc = (mm_u8)(crc << 1);
        }
    }
    return crc;
}

static mm_u8 otfdec_keycrc(const mm_u32 key[4])
{
    static const mm_u8 word_tag[4] = { 0x00u, 0x01u, 0x02u, 0x03u };
    mm_u8 crc = 0u;
    int word;
    int byte_index;

    for (word = 0; word < 4; word++) {
        crc = (mm_u8)(crc ^ word_tag[word]);
        for (byte_index = 3; byte_index >= 0; byte_index--) {
            mm_u8 data = (mm_u8)((key[word] >> (byte_index * 8)) & 0xFFu);
            crc = otfdec_crc8_byte(crc, data);
        }
    }
    return crc;
}

/* -------------------------------------------------------------------------
 * Recalculate and store KEYCRC in cfgr whenever key changes
 * ------------------------------------------------------------------------- */
static void otfdec_update_keycrc(struct otfdec_region *r)
{
    mm_u8 crc;

    if (r->key_written != 0x0Fu) {
        r->cfgr &= ~CFGR_KEYCRC_MASK;
        return;
    }
    crc = otfdec_keycrc(r->key);
    r->cfgr = (r->cfgr & ~CFGR_KEYCRC_MASK) |
              (((mm_u32)crc << CFGR_KEYCRC_SHIFT) & CFGR_KEYCRC_MASK);
}

/* -------------------------------------------------------------------------
 * Invalidate block cache for a region
 * ------------------------------------------------------------------------- */
static void otfdec_cache_invalidate(struct otfdec_region *r)
{
    r->cache_addr = 0xFFFFFFFFu;
    memset(r->cache, 0, sizeof(r->cache));
}

static void otfdec_clear_key(struct otfdec_region *r)
{
    memset(r->key, 0, sizeof(r->key));
    r->key_written = 0u;
    r->key_next = 0u;
    r->cfgr &= ~CFGR_KEYCRC_MASK;
    otfdec_cache_invalidate(r);
}

/* -------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

struct mm_otfdec *mm_otfdec_new(void)
{
    struct mm_otfdec *od = (struct mm_otfdec *)malloc(sizeof(*od));
    if (od != 0) {
        memset(od, 0, sizeof(*od));
        mm_otfdec_reset(od);
    }
    return od;
}

void mm_otfdec_reset(struct mm_otfdec *od)
{
    mm_u32 i;
    if (od == 0) {
        return;
    }
    memset(od, 0, sizeof(*od));
    for (i = 0u; i < OTFDEC_NREGIONS; i++) {
        od->regions[i].end_addr = OTFDEC_RX_END_RESET;
        otfdec_cache_invalidate(&od->regions[i]);
    }
}

void mm_otfdec_free(struct mm_otfdec *od)
{
    if (od != 0) {
        free(od);
    }
}

/* -------------------------------------------------------------------------
 * Register read
 * ------------------------------------------------------------------------- */
mm_bool mm_otfdec_read(void *opaque, mm_u32 offset, mm_u32 size_bytes,
                       mm_u32 *value_out)
{
    struct mm_otfdec *od = (struct mm_otfdec *)opaque;
    mm_u32 v = 0u;
    mm_u32 r;
    mm_u32 rbase;
    mm_u32 roff;

    if (od == 0 || value_out == 0 || size_bytes != 4u) {
        return MM_FALSE;
    }

    /* Top-level registers */
    switch (offset) {
    case OTFDEC_CR:        v = od->cr;       break;
    case OTFDEC_ISR:       v = od->isr;      break;
    case OTFDEC_ICR:       v = 0u;           break; /* write-only */
    case OTFDEC_IER:       v = od->ier;      break;
    case OTFDEC_PRIVCFGR:  v = od->privcfgr; break;
    case OTFDEC_VERR:      v = OTFDEC_VERR_RESET;  break;
    case OTFDEC_IPIDR:     v = OTFDEC_IPIDR_RESET; break;
    case OTFDEC_SIDR:      v = OTFDEC_SIDR_RESET;  break;
    default:
        /* Per-region registers */
        for (r = 0u; r < OTFDEC_NREGIONS; r++) {
            rbase = OTFDEC_RX_BASE(r);
            if (offset < rbase || offset >= rbase + 0x30u) {
                continue;
            }
            roff = offset - rbase;
            switch (roff) {
            case OTFDEC_RX_CFGR_OFF:
                v = od->regions[r].cfgr;
                break;
            case OTFDEC_RX_START_OFF:
                v = od->regions[r].start_addr & OTFDEC_ADDR_READ_MASK;
                break;
            case OTFDEC_RX_END_OFF:
                v = od->regions[r].end_addr & OTFDEC_ADDR_READ_MASK;
                break;
            case OTFDEC_RX_NONCE0_OFF:
                v = od->regions[r].nonce[0];
                break;
            case OTFDEC_RX_NONCE1_OFF:
                v = od->regions[r].nonce[1];
                break;
            case OTFDEC_RX_KEY0_OFF:
            case OTFDEC_RX_KEY1_OFF:
            case OTFDEC_RX_KEY2_OFF:
            case OTFDEC_RX_KEY3_OFF:
                /* KEYRx always reads as zero on the hardware. */
                v = 0u;
                break;
            default:
                v = 0u;
                break;
            }
            *value_out = v;
            return MM_TRUE;
        }
        /* Unmapped offset — return 0 */
        *value_out = 0u;
        return MM_TRUE;
    }
    *value_out = v;
    return MM_TRUE;
}

/* -------------------------------------------------------------------------
 * Register write
 * ------------------------------------------------------------------------- */
mm_bool mm_otfdec_write(void *opaque, mm_u32 offset, mm_u32 size_bytes,
                        mm_u32 value)
{
    struct mm_otfdec *od = (struct mm_otfdec *)opaque;
    mm_u32 r;
    mm_u32 rbase;
    mm_u32 roff;
    mm_u32 ki;

    if (od == 0 || size_bytes != 4u) {
        return MM_FALSE;
    }

    /* Top-level registers */
    switch (offset) {
    case OTFDEC_CR:
        od->cr = value;
        return MM_TRUE;
    case OTFDEC_ISR:
        /* ISR is read-only; writes ignored */
        return MM_TRUE;
    case OTFDEC_ICR:
        /* Write-1-clear on ISR */
        od->isr &= ~value;
        return MM_TRUE;
    case OTFDEC_IER:
        od->ier = value;
        return MM_TRUE;
    case OTFDEC_PRIVCFGR:
        od->privcfgr = value;
        return MM_TRUE;
    default:
        break;
    }

    /* Per-region registers */
    for (r = 0u; r < OTFDEC_NREGIONS; r++) {
        rbase = OTFDEC_RX_BASE(r);
        if (offset < rbase || offset >= rbase + 0x30u) {
            continue;
        }
        roff = offset - rbase;

        switch (roff) {
        case OTFDEC_RX_CFGR_OFF: {
            mm_u32 old_cfgr = od->regions[r].cfgr;
            mm_u32 new_cfgr;
            mm_bool mode_changed;

            /* CONFIGLOCK freezes the complete configuration, including
             * REG_EN.  It also implies KEYLOCK when it is first set. */
            if ((old_cfgr & CFGR_CONFIGLOCK) != 0u) {
                return MM_TRUE;
            }
            new_cfgr = (old_cfgr & CFGR_KEYCRC_MASK) |
                       (value & CFGR_WRITABLE_MASK);
            if ((value & CFGR_CONFIGLOCK) != 0u) {
                new_cfgr |= CFGR_KEYLOCK;
            }
            mode_changed = ((old_cfgr & CFGR_MODE_MASK) !=
                            (new_cfgr & CFGR_MODE_MASK)) ? MM_TRUE : MM_FALSE;
            if (mode_changed) {
                otfdec_clear_key(&od->regions[r]);
            }
            od->regions[r].cfgr = new_cfgr;
            otfdec_update_keycrc(&od->regions[r]);
            otfdec_cache_invalidate(&od->regions[r]);
            return MM_TRUE;
        }
        case OTFDEC_RX_START_OFF:
            if ((od->regions[r].cfgr & CFGR_CONFIGLOCK) == 0u) {
                od->regions[r].start_addr = value;
                otfdec_cache_invalidate(&od->regions[r]);
            }
            return MM_TRUE;
        case OTFDEC_RX_END_OFF:
            if ((od->regions[r].cfgr & CFGR_CONFIGLOCK) == 0u) {
                od->regions[r].end_addr = value;
                otfdec_cache_invalidate(&od->regions[r]);
            }
            return MM_TRUE;
        case OTFDEC_RX_NONCE0_OFF:
            if ((od->regions[r].cfgr & CFGR_CONFIGLOCK) == 0u) {
                od->regions[r].nonce[0] = value;
                otfdec_cache_invalidate(&od->regions[r]);
            }
            return MM_TRUE;
        case OTFDEC_RX_NONCE1_OFF:
            if ((od->regions[r].cfgr & CFGR_CONFIGLOCK) == 0u) {
                od->regions[r].nonce[1] = value;
                otfdec_cache_invalidate(&od->regions[r]);
            }
            return MM_TRUE;
        case OTFDEC_RX_KEY0_OFF:
        case OTFDEC_RX_KEY1_OFF:
        case OTFDEC_RX_KEY2_OFF:
        case OTFDEC_RX_KEY3_OFF:
            if ((od->regions[r].cfgr & CFGR_KEYLOCK) == 0u) {
                ki = (roff - OTFDEC_RX_KEY0_OFF) / 4u;
                od->regions[r].key[ki] = value;
                if (ki == od->regions[r].key_next) {
                    od->regions[r].key_written |= (mm_u8)(1u << ki);
                    od->regions[r].key_next++;
                } else {
                    /* An out-of-order write invalidates the sequence.  A
                     * subsequent KEYR0 write can start a new sequence. */
                    od->regions[r].key_written = 0u;
                    od->regions[r].key_next = 0u;
                    if (ki == 0u) {
                        od->regions[r].key_written = 1u;
                        od->regions[r].key_next = 1u;
                    }
                }
                otfdec_update_keycrc(&od->regions[r]);
                otfdec_cache_invalidate(&od->regions[r]);
            }
            return MM_TRUE;
        default:
            return MM_TRUE;
        }
    }

    /* Unmapped — accept silently */
    return MM_TRUE;
}

/* -------------------------------------------------------------------------
 * Decrypt hook (called by spiflash mmap read path)
 *
 * CR=0 selects decryption and is the normal XIP-read mode.  REG_EN enables
 * each region independently.  CR=1 selects the hardware encryption mode;
 * this read hook serves the raw bytes in that mode (encryption on writes is
 * outside the current SPI-flash read path).
 * ------------------------------------------------------------------------- */
static void otfdec_put_u32_be(mm_u8 *out, mm_u32 value)
{
    out[0] = (mm_u8)((value >> 24) & 0xFFu);
    out[1] = (mm_u8)((value >> 16) & 0xFFu);
    out[2] = (mm_u8)((value >>  8) & 0xFFu);
    out[3] = (mm_u8)( value        & 0xFFu);
}

mm_bool mm_otfdec_decrypt_block(void *opaque, mm_u32 addr, mm_u8 *block16)
{
    struct mm_otfdec *od = (struct mm_otfdec *)opaque;
    static mm_bool enhanced_warning_given = MM_FALSE;
    mm_u32 r;
    mm_u32 block_addr;
    mm_u8 key_bytes[16];
    mm_u8 ctr_block[16];
    mm_u8 keystream[16];
    mm_u32 ctr_words[4];
    mm_u32 version;
    mm_u32 low_word;
    int i;

    if (od == 0 || block16 == 0) {
        return MM_FALSE;
    }

    /* CR bit 0 is ENC.  It must not disable decryption when clear. */
    if ((od->cr & OTFDEC_CR_ENC) != 0u) {
        return MM_FALSE;
    }

    block_addr = addr & ~0xFu;

    for (r = 0u; r < OTFDEC_NREGIONS; r++) {
        struct otfdec_region *reg = &od->regions[r];

        /* Region must be enabled */
        if ((reg->cfgr & CFGR_REG_EN) == 0u) {
            continue;
        }

        /* MODE=3 is proprietary enhanced encryption.  Do not silently apply
         * the ordinary AES-CTR transform to that mode. */
        if ((reg->cfgr & CFGR_MODE_MASK) == (3u << CFGR_MODE_SHIFT)) {
            if (!enhanced_warning_given) {
                enhanced_warning_given = MM_TRUE;
                fprintf(stderr,
                        "[OTFDEC] MODE=3 enhanced encryption is not modelled; "
                        "serving raw data\n");
            }
            continue;
        }

        /* Address range check */
        if (block_addr < reg->start_addr || block_addr > reg->end_addr) {
            continue;
        }

        /* Cache hit? */
        if (reg->cache_addr == block_addr) {
            memcpy(block16, reg->cache, 16u);
            return MM_TRUE;
        }

        /* AES key: KEYR3, KEYR2, KEYR1, KEYR0, most-significant word first,
         * with big-endian bytes inside each word. */
        for (i = 0; i < 4; i++) {
            mm_u32 word = reg->key[3 - i];
            key_bytes[i * 4 + 0] = (mm_u8)((word >> 24) & 0xFFu);
            key_bytes[i * 4 + 1] = (mm_u8)((word >> 16) & 0xFFu);
            key_bytes[i * 4 + 2] = (mm_u8)((word >>  8) & 0xFFu);
            key_bytes[i * 4 + 3] = (mm_u8)( word        & 0xFFu);
        }

        /* RM0481 counter block:
         *   127:96  NONCER1
         *    95:64  NONCER0
         *    63:48  0
         *    47:32  region version
         *    31:30  0
         *    29:28  region number - 1 (the zero-based model index)
         *    27:0   block address bits 31:4
         */
        version = (reg->cfgr & CFGR_VERSION_MASK) >> CFGR_VERSION_SHIFT;
        low_word = ((block_addr >> 4) & 0x0FFFFFFFu) | (r << 28);
        ctr_words[0] = reg->nonce[1];
        ctr_words[1] = reg->nonce[0];
        ctr_words[2] = version;
        ctr_words[3] = low_word;
        for (i = 0; i < 4; i++) {
            otfdec_put_u32_be(ctr_block + i * 4, ctr_words[i]);
        }

        /* AES-ECB encrypt counter block → keystream */
        if (!mm_host_aes_ecb_enc(key_bytes, 16u, ctr_block, keystream, 16u)) {
            /* wolfSSL not available — skip decryption, serve raw */
            return MM_FALSE;
        }

        /* XOR ciphertext with keystream → plaintext */
        for (i = 0; i < 16; i++) {
            reg->cache[i] = (mm_u8)(block16[i] ^ keystream[i]);
        }
        reg->cache_addr = block_addr;

        memcpy(block16, reg->cache, 16u);
        return MM_TRUE;
    }

    /* No region matched */
    return MM_FALSE;
}
