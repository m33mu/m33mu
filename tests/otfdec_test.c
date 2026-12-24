/* m33mu -- OTFDEC register and AES-CTR regression tests
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * The AES bridge is stubbed so the test can inspect key/counter bytes without
 * wolfSSL.  The stub returns a known keystream; it is not the emulator AES.
 */
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "m33mu/otfdec.h"
#include "mm_host_crypto.h"

#define CR_OFF       0x000u
#define PRIVCFGR_OFF 0x010u
#define ISR_OFF      0x300u
#define ICR_OFF      0x304u
#define IER_OFF      0x308u
#define R0_BASE      0x020u
#define R1_BASE      0x050u
#define R3_BASE      0x0B0u
#define CFGR_OFF     0x00u
#define START_OFF    0x04u
#define END_OFF      0x08u
#define NONCE0_OFF   0x0Cu
#define NONCE1_OFF   0x10u
#define KEY0_OFF     0x14u
#define KEY1_OFF     0x18u
#define KEY2_OFF     0x1Cu
#define KEY3_OFF     0x20u
#define REG_EN       (1u << 0)
#define CONFIGLOCK   (1u << 1)
#define KEYLOCK      (1u << 2)
#define MODE_SHIFT   4u
#define VERSION_SHIFT 16u
#define KEYCRC_MASK  (0xFFu << 8)

#define CHECK(c) do { \
    if (!(c)) { \
        printf("otfdec_test: line %d: %s\n", __LINE__, #c); \
        return 1; \
    } \
} while (0)

static mm_u8 g_key[16];
static mm_u8 g_counter[16];

mm_bool mm_host_aes_ecb_enc(const mm_u8 *key, size_t key_len,
                            const mm_u8 *in, mm_u8 *out, size_t len)
{
    size_t i;
    if (key_len != 16u || len != 16u) {
        return MM_FALSE;
    }
    memcpy(g_key, key, 16u);
    memcpy(g_counter, in, 16u);
    for (i = 0; i < 16u; i++) {
        out[i] = (mm_u8)(0xA0u + i);
    }
    return MM_TRUE;
}

static mm_u32 rd(struct mm_otfdec *od, mm_u32 off)
{
    mm_u32 v = 0xFFFFFFFFu;
    if (!mm_otfdec_read(od, off, 4u, &v)) {
        printf("otfdec_test: read rejected at 0x%03x\n", off);
    }
    return v;
}

static void wr(struct mm_otfdec *od, mm_u32 off, mm_u32 v)
{
    if (!mm_otfdec_write(od, off, 4u, v)) {
        printf("otfdec_test: write rejected at 0x%03x\n", off);
    }
}

static void keys(struct mm_otfdec *od, mm_u32 base,
                 mm_u32 k0, mm_u32 k1, mm_u32 k2, mm_u32 k3)
{
    wr(od, base + KEY0_OFF, k0);
    wr(od, base + KEY1_OFF, k1);
    wr(od, base + KEY2_OFF, k2);
    wr(od, base + KEY3_OFF, k3);
}

static int test_map_and_reset(void)
{
    struct mm_otfdec *od = mm_otfdec_new();
    mm_u8 block[16] = { 0 };
    CHECK(od != NULL);
    wr(od, PRIVCFGR_OFF, 0x12345678u);
    CHECK(rd(od, PRIVCFGR_OFF) == 0x12345678u);
    wr(od, IER_OFF, 0x5Au);
    CHECK(rd(od, IER_OFF) == 0x5Au);

    /* Region 3, not the top-level ISR/ICR/IER/PRIVCFGR, owns these offsets. */
    wr(od, R3_BASE + NONCE1_OFF, 0xCAFEBABEu);
    CHECK(rd(od, R3_BASE + NONCE1_OFF) == 0xCAFEBABEu);
    wr(od, R3_BASE + KEY0_OFF, 0x03020100u);
    wr(od, R3_BASE + KEY1_OFF, 0x07060504u);
    wr(od, R3_BASE + KEY2_OFF, 0x0B0A0908u);
    CHECK(rd(od, R3_BASE + KEY0_OFF) == 0u);
    CHECK(rd(od, R3_BASE + KEY1_OFF) == 0u);
    CHECK(rd(od, R3_BASE + KEY2_OFF) == 0u);
    wr(od, ISR_OFF, 0xFFFFFFFFu);
    wr(od, ICR_OFF, 0xFFFFFFFFu);
    CHECK(rd(od, R3_BASE + NONCE1_OFF) == 0xCAFEBABEu);

    /* Readback retains the upper nibble and lower 12 bits. */
    wr(od, R0_BASE + START_OFF, 0xABCD1234u);
    wr(od, R0_BASE + END_OFF, 0xABCD1234u);
    CHECK(rd(od, R0_BASE + START_OFF) == 0xA0000234u);
    CHECK(rd(od, R0_BASE + END_OFF) == 0xA0000234u);

    /* Reset ENDADDR=0xFFF covers the first 4 KiB internally. */
    mm_otfdec_reset(od);
    wr(od, R0_BASE + CFGR_OFF, REG_EN);
    CHECK(mm_otfdec_decrypt_block(od, 0x100u, block));
    CHECK(rd(od, R0_BASE + END_OFF) == 0x00000FFFu);
    mm_otfdec_free(od);
    return 0;
}

static int test_crc_and_locks(void)
{
    struct mm_otfdec *od = mm_otfdec_new();
    mm_u32 cfgr;
    CHECK(od != NULL);
    wr(od, R0_BASE + KEY0_OFF, 0x11111111u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) == 0u);
    wr(od, R0_BASE + KEY1_OFF, 0x22222222u);
    wr(od, R0_BASE + KEY2_OFF, 0x33333333u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) == 0u);
    wr(od, R0_BASE + KEY3_OFF, 0x44444444u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) != 0u);
    CHECK(rd(od, R0_BASE + KEY0_OFF) == 0u);
    CHECK(rd(od, R0_BASE + KEY3_OFF) == 0u);

    /* KEYLOCK is bit 2, not bit 6. */
    wr(od, R0_BASE + CFGR_OFF, REG_EN | KEYLOCK);
    cfgr = rd(od, R0_BASE + CFGR_OFF);
    CHECK((cfgr & KEYLOCK) != 0u);
    CHECK((cfgr & (1u << 6)) == 0u);
    wr(od, R0_BASE + KEY0_OFF, 0xAAAAAAAAu);

    /* CONFIGLOCK is bit 1, implies KEYLOCK, and freezes REG_EN. */
    mm_otfdec_reset(od);
    wr(od, R0_BASE + START_OFF, 0x60000000u);
    wr(od, R0_BASE + NONCE0_OFF, 0xDEADBEEFu);
    wr(od, R0_BASE + CFGR_OFF, REG_EN | CONFIGLOCK);
    cfgr = rd(od, R0_BASE + CFGR_OFF);
    CHECK((cfgr & (REG_EN | CONFIGLOCK | KEYLOCK)) ==
          (REG_EN | CONFIGLOCK | KEYLOCK));
    wr(od, R0_BASE + CFGR_OFF, 0u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & REG_EN) != 0u);
    wr(od, R0_BASE + START_OFF, 0x70000000u);
    wr(od, R0_BASE + NONCE0_OFF, 0x12345678u);
    CHECK(rd(od, R0_BASE + NONCE0_OFF) == 0xDEADBEEFu);

    /* MODE changes clear the key and its CRC. */
    mm_otfdec_reset(od);
    keys(od, R0_BASE, 0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) != 0u);
    wr(od, R0_BASE + CFGR_OFF, 1u << MODE_SHIFT);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) == 0u);
    keys(od, R0_BASE, 0x11111111u, 0x22222222u, 0x33333333u, 0x44444444u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) != 0u);

    /* Out-of-order writes do not validate KEYCRC. */
    mm_otfdec_reset(od);
    wr(od, R0_BASE + KEY1_OFF, 0x22222222u);
    wr(od, R0_BASE + KEY0_OFF, 0x11111111u);
    wr(od, R0_BASE + KEY2_OFF, 0x33333333u);
    wr(od, R0_BASE + KEY3_OFF, 0x44444444u);
    CHECK((rd(od, R0_BASE + CFGR_OFF) & KEYCRC_MASK) == 0u);
    mm_otfdec_free(od);
    return 0;
}

static void counter_region(struct mm_otfdec *od, mm_u32 base, mm_u32 version)
{
    /* KEYR3..KEYR0 produce AES key bytes 00..0f. */
    keys(od, base, 0x0C0D0E0Fu, 0x08090A0Bu, 0x04050607u, 0x00010203u);
    wr(od, base + NONCE0_OFF, 0xDEADBEEFu);
    wr(od, base + NONCE1_OFF, 0xCAFEBABEu);
    wr(od, base + START_OFF, 0x60000000u);
    wr(od, base + END_OFF, 0x6000FFFFu);
    wr(od, base + CFGR_OFF, REG_EN | (version << VERSION_SHIFT));
}

static int test_counter_and_cr(void)
{
    static const mm_u8 want_key[16] = {
        0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,
        0x08,0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F
    };
    static const mm_u8 want_counter[16] = {
        0xCA,0xFE,0xBA,0xBE,0xDE,0xAD,0xBE,0xEF,
        0x00,0x00,0x00,0x01,0x06,0x00,0x00,0x00
    };
    struct mm_otfdec *od = mm_otfdec_new();
    mm_u8 block[16] = { 0 };
    mm_u8 raw[16] = { 0 };
    unsigned i;
    CHECK(od != NULL);
    counter_region(od, R0_BASE, 1u);

    /* CR=0 is decryption mode, with REG_EN providing the region enable. */
    CHECK(mm_otfdec_decrypt_block(od, 0x60000000u, block));
    CHECK(memcmp(g_key, want_key, 16u) == 0);
    CHECK(memcmp(g_counter, want_counter, 16u) == 0);
    for (i = 0; i < 16u; i++) {
        CHECK(block[i] == (mm_u8)(0xA0u + i));
    }
    memset(block, 0, sizeof(block));
    CHECK(mm_otfdec_decrypt_block(od, 0x60000010u, block));
    CHECK(g_counter[12] == 0x06u && g_counter[15] == 1u);

    /* CR ENC selects encryption mode and leaves this read path raw. */
    wr(od, CR_OFF, 1u);
    memset(raw, 0, sizeof(raw));
    CHECK(!mm_otfdec_decrypt_block(od, 0x60000020u, raw));
    for (i = 0; i < 16u; i++) {
        CHECK(raw[i] == 0u);
    }
    wr(od, CR_OFF, 0u);
    CHECK(mm_otfdec_decrypt_block(od, 0x60000020u, raw));
    wr(od, R0_BASE + CFGR_OFF, 1u << VERSION_SHIFT);
    memset(raw, 0, sizeof(raw));
    CHECK(!mm_otfdec_decrypt_block(od, 0x60000030u, raw));
    mm_otfdec_free(od);

    /* Region number - 1 is counter bits 29:28. */
    od = mm_otfdec_new();
    CHECK(od != NULL);
    counter_region(od, R1_BASE, 2u);
    memset(block, 0, sizeof(block));
    CHECK(mm_otfdec_decrypt_block(od, 0x60000000u, block));
    CHECK(g_counter[12] == 0x16u);
    CHECK(g_counter[13] == 0u && g_counter[14] == 0u && g_counter[15] == 0u);
    CHECK(g_counter[11] == 2u);
    mm_otfdec_free(od);
    return 0;
}

int main(void)
{
    if (test_map_and_reset() != 0 || test_crc_and_locks() != 0 ||
        test_counter_and_cr() != 0) {
        return 1;
    }
    printf("otfdec_test: ok\n");
    return 0;
}
