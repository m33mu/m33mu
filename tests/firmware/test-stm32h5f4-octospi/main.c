/* Quad NOR and quad PSRAM on OCTOSPI, in the register order of the STM32CubeH5
 * XSPI HAL. The breakpoint code of a failure is the number of the failed STEP.
 * Pin setup is board specific and left out. */

#include <stdint.h>
#include "signal_test.h"

#define REG8(addr)  (*(volatile uint8_t *)(addr))
#define REG16(addr) (*(volatile uint16_t *)(addr))

#define POLL_MAX    200000u
#define TICK_CYCLES 640000u     /* 10 ms at 64 MHz */
#define WAIT_TICKS  300u

#define SYST_CSR    REG32(0xE000E010u)
#define SYST_RVR    REG32(0xE000E014u)
#define SYST_CVR    REG32(0xE000E018u)

#define RCC_AHB1ENR             REG32(RCC_BASE + 0x88u)
#define RCC_AHB1ENR_GPDMA1EN    (1u << 0)
#define RCC_AHB1ENR_GTZC1EN     (1u << 24)
#define RCC_AHB4ENR             REG32(RCC_BASE + 0x94u)
#define RCC_AHB4ENR_OCTOSPI1EN  (1u << 20)
#define RCC_AHB4ENR_OCTOSPI2EN  (1u << 21)
#define RCC_AHB4ENR_OCTOSPIMEN  (1u << 22)

#define OCTOSPI1_BASE   0x47001400u
#define OCTOSPI1_WINDOW 0x90000000u
#define OCTOSPI1_IRQN   78
#define OCTOSPI1_REQ    57u
#define OCTOSPI2_BASE   0x47002400u
#define OCTOSPI2_WINDOW 0x70000000u
#define OCTOSPI2_IRQN   150
#define OCTOSPI2_REQ    143u

#define OSPI_CR(o)      REG32((o) + 0x000u)
#define OSPI_DCR1(o)    REG32((o) + 0x008u)
#define OSPI_DCR2(o)    REG32((o) + 0x00Cu)
#define OSPI_DCR3(o)    REG32((o) + 0x010u)
#define OSPI_DCR4(o)    REG32((o) + 0x014u)
#define OSPI_SR(o)      REG32((o) + 0x020u)
#define OSPI_FCR(o)     REG32((o) + 0x024u)
#define OSPI_DLR(o)     REG32((o) + 0x040u)
#define OSPI_AR(o)      REG32((o) + 0x048u)
#define OSPI_DR8(o)     REG8((o) + 0x050u)
#define OSPI_DR_ADDR(o) ((o) + 0x050u)
#define OSPI_PSMKR(o)   REG32((o) + 0x080u)
#define OSPI_PSMAR(o)   REG32((o) + 0x088u)
#define OSPI_PIR(o)     REG32((o) + 0x090u)
#define OSPI_CCR(o)     REG32((o) + 0x100u)
#define OSPI_TCR(o)     REG32((o) + 0x108u)
#define OSPI_IR(o)      REG32((o) + 0x110u)
#define OSPI_ABR(o)     REG32((o) + 0x120u)
#define OSPI_WCCR(o)    REG32((o) + 0x180u)
#define OSPI_WTCR(o)    REG32((o) + 0x188u)
#define OSPI_WIR(o)     REG32((o) + 0x190u)

#define CR_EN           (1u << 0)
#define CR_ABORT        (1u << 1)
#define CR_DMAEN        (1u << 2)
#define CR_FTHRES_4     (3u << 8)       /* one word, the DMA beat */
#define CR_TEIE         (1u << 16)
#define CR_TCIE         (1u << 17)
#define CR_SMIE         (1u << 19)
#define CR_APMS         (1u << 22)
#define CR_FMODE        (3u << 28)
#define FMODE_WRITE     (0u << 28)
#define FMODE_READ      (1u << 28)
#define FMODE_POLL      (2u << 28)
#define FMODE_MAPPED    (3u << 28)

#define OSR_TEF         (1u << 0)
#define OSR_TCF         (1u << 1)
#define OSR_FTF         (1u << 2)
#define OSR_SMF         (1u << 3)
#define OSR_BUSY        (1u << 5)

/* Standard memory type, NCS high for 4 cycles, delay block bypassed. */
#define DCR1_COMMON     ((2u << 24) | (3u << 8) | (1u << 3))
#define DCR1_DEVSIZE(n) ((n) << 16)
#define NOR_DEVSIZE     23u             /* 16 MB */
#define PSRAM_DEVSIZE   22u             /* 8 MB */
#define PSRAM_REFRESH   100u            /* NCS low for 3.2 us at 32 MHz, below tCEM */

#define INSTR_1         (1u << 0)
#define ADDR_1          ((1u << 8) | (2u << 12))    /* 24 bits */
#define ADDR_4          ((3u << 8) | (2u << 12))
#define ALT8_4          (3u << 16)
#define DATA_1          (1u << 24)
#define DATA_4          (3u << 24)
#define CCR_DQSE        (1u << 29)
#define TCR_SSHIFT      (1u << 30)

#define GPDMA1_BASE     0x50020000u     /* secure alias: channel 0 is secure */
#define GPDMA1_CH0_IRQN 27
#define DMA_SECCFGR     REG32(GPDMA1_BASE + 0x00u)
#define DMA_PRIVCFGR    REG32(GPDMA1_BASE + 0x04u)
#define DMA_CH0(off)    REG32(GPDMA1_BASE + 0x50u + (off))
#define DMA_CFCR        DMA_CH0(0x0Cu)
#define DMA_CSR         DMA_CH0(0x10u)
#define DMA_CCR         DMA_CH0(0x14u)
#define DMA_CTR1        DMA_CH0(0x40u)
#define DMA_CTR2        DMA_CH0(0x44u)
#define DMA_CBR1        DMA_CH0(0x48u)
#define DMA_CSAR        DMA_CH0(0x4Cu)
#define DMA_CDAR        DMA_CH0(0x50u)
#define DMA_CLLR        DMA_CH0(0x7Cu)

#define DMA_CCR_EN      (1u << 0)
#define DMA_CCR_TCIE    (1u << 8)
#define DMA_CCR_ERRIE   (0x7u << 10)
#define DMA_SR_TCF      (1u << 8)
#define DMA_SR_ERRORS   (0x7u << 10)
#define DMA_SR_ALL      0x7F00u

#define TR1_WORDS       ((2u << 0) | (2u << 16))
#define TR1_FROM_SRAM   ((1u << 3) | (1u << 15))    /* SINC, SSEC */
#define TR1_TO_MEMORY   ((1u << 19) | (1u << 31))   /* DINC, DSEC */
#define TR2_SWREQ       (1u << 9)
#define TR2_DREQ        (1u << 10)

#define SAU_CTRL        REG32(0xE000EDD0u)
#define SAU_RNR         REG32(0xE000EDD8u)
#define SAU_RBAR        REG32(0xE000EDDCu)
#define SAU_RLAR        REG32(0xE000EDE0u)

#define MPCWM1_ACFGR    REG32(0x50032440u)
#define MPCWM1_AR       REG32(0x50032444u)
#define MPCWM_OPEN      1u                  /* SREN, SEC = 0 */
#define MPCWM_8MB       (64u << 16)         /* from 0, in 128 KB units */

/* 512 bytes of SRAM1 for the Non-secure code, clear of .bss and the stack. */
#define NS_CODE_OFFSET  0x10000u
#define NS_CODE_S       (0x30000000u + NS_CODE_OFFSET)
#define NS_CODE_NS      (0x20000000u + NS_CODE_OFFSET)
#define NS_CODE_SECCFGR REG32(0x50032D00u + 4u * (NS_CODE_OFFSET / 0x4000u))

#define OP_RESET_ENABLE 0x66u
#define OP_RESET        0x99u
#define OP_READ_ID      0x9Fu
#define OP_SFDP         0x5Au
#define OP_WREN         0x06u
#define OP_READ_SR1     0x05u
#define OP_ERASE_4K     0x20u
#define OP_NOR_READ_114 0x6Bu
#define OP_NOR_PROG_114 0x32u
#define OP_READ_144     0xEBu
#define OP_PSRAM_WRITE  0x38u

#define SR1_BUSY        0x01u
#define SR1_WEL         0x02u

#define NOR_ADDR        0x10000u
#define RECORDS         4u
#define RECORD_LEN      48u
#define RECORDS_LEN     (RECORDS * RECORD_LEN)
#define TAG             "M33MU-OCTOSPI-NOR"
#define TAG_LEN         17u

#define BLOCKS          64u
#define BLOCK_LEN       1024u
#define BLOCK_STRIDE    0x20400u
#define FILL_WORDS      1024u
#define FILL1_ADDR      0x301000u
#define FILL2_ADDR      0x503000u
#define COPY_ADDR       0x700800u
#define NS_ADDR         0x600000u

#define ADDR(p) ((uint32_t)(uintptr_t)(p))

/* The code must be a literal: BKPT takes an immediate. */
#define STEP(code, ok)                          \
    do {                                        \
        if (!(ok)) {                            \
            __asm volatile("bkpt #" #code);     \
            while (1) {                         \
                __asm volatile("wfi");          \
            }                                   \
        }                                       \
    } while (0)

static volatile uint32_t g_ticks;
static volatile uint32_t g_ospi_flags;
static volatile uint32_t g_dma_flags;
static volatile uint32_t g_dma_ospi;
static volatile uint32_t g_buf[FILL_WORDS];

void SysTick_Handler(void)
{
    g_ticks++;
}

/* HAL XSPI_DMACplt: stop the requests, let TCF end the transfer. */
void GPDMA1_CH0_Handler(void)
{
    uint32_t sr = DMA_CSR & DMA_SR_ALL;

    DMA_CFCR = sr;
    g_dma_flags |= sr;
    if (g_dma_ospi != 0u && (sr & DMA_SR_TCF) != 0u) {
        OSPI_CR(g_dma_ospi) &= ~CR_DMAEN;
        OSPI_CR(g_dma_ospi) |= CR_TCIE;
    }
}

static void ospi_irq(uint32_t o)
{
    uint32_t sr = OSPI_SR(o) & (OSR_TEF | OSR_TCF | OSR_SMF);

    OSPI_CR(o) &= ~(CR_TEIE | CR_TCIE | CR_SMIE);
    OSPI_FCR(o) = sr;
    (void)OSPI_SR(o);
    g_ospi_flags |= sr;
}

void OCTOSPI1_Handler(void)
{
    ospi_irq(OCTOSPI1_BASE);
}

#ifndef OCTOSPI_ONE_PORT
void OCTOSPI2_Handler(void)
{
    ospi_irq(OCTOSPI2_BASE);
}
#endif

/* SysTick bounds the wait and covers a flag set just before the WFI. */
static int wait_event(volatile uint32_t *flags, uint32_t mask)
{
    uint32_t start = g_ticks;

    while ((*flags & mask) == 0u) {
        if (g_ticks - start > WAIT_TICKS) return 0;
        __asm volatile("wfi");
    }
    return 1;
}

static int wait_sr(uint32_t o, uint32_t mask, uint32_t value)
{
    uint32_t n;

    for (n = 0; (OSPI_SR(o) & mask) != value; ++n) {
        if (n > POLL_MAX) return 0;
    }
    return 1;
}

static int wait_and_clear(uint32_t o, uint32_t flag)
{
    if (!wait_sr(o, flag, flag)) return 0;
    OSPI_FCR(o) = flag;
    return wait_sr(o, OSR_BUSY, 0u);
}

static void delay_loop(uint32_t loops)
{
    while (loops-- != 0u) {
        __asm volatile("nop");
    }
}

static void ospi_set_fmode(uint32_t o, uint32_t fmode)
{
    OSPI_CR(o) = (OSPI_CR(o) & ~CR_FMODE) | fmode;
}

/* HAL_XSPI_Init */
static int ospi_init(uint32_t o, uint32_t devsize, uint32_t refresh)
{
    OSPI_CR(o) = 0u;
    if (!wait_sr(o, OSR_BUSY, 0u)) return 0;
    OSPI_DCR1(o) = DCR1_COMMON | DCR1_DEVSIZE(devsize);
    OSPI_DCR3(o) = 0u;
    OSPI_DCR4(o) = refresh;
    OSPI_CR(o) = CR_FTHRES_4;
    OSPI_DCR2(o) = 1u;                  /* kernel clock / 2 */
    if (!wait_sr(o, OSR_BUSY, 0u)) return 0;
    OSPI_CR(o) |= CR_EN;
    return 1;
}

/* XSPI_ConfigCmd without the address. A command with neither address nor data starts here. */
static int ospi_config(uint32_t o, uint32_t op, uint32_t ccr, uint32_t tcr, uint32_t len)
{
    if (!wait_sr(o, OSR_BUSY, 0u)) return 0;
    ospi_set_fmode(o, FMODE_WRITE);
    OSPI_FCR(o) = OSR_TEF | OSR_TCF | OSR_SMF;
    OSPI_CCR(o) = ccr;
    OSPI_TCR(o) = tcr;
    if (len != 0u) {
        OSPI_DLR(o) = len - 1u;
    }
    OSPI_IR(o) = op;
    return 1;
}

static int ospi_command(uint32_t o, uint32_t op)
{
    return ospi_config(o, op, INSTR_1, 0u, 0u) && wait_and_clear(o, OSR_TCF);
}

/* HAL_XSPI_Receive: writing AR, or IR without an address, starts the read. */
static int ospi_read(uint32_t o, uint32_t op, uint32_t ccr, uint32_t tcr, uint32_t addr,
                     volatile uint8_t *buf, uint32_t len)
{
    uint32_t i;

    if (!ospi_config(o, op, ccr, tcr, len)) return 0;
    ospi_set_fmode(o, FMODE_READ);
    if ((ccr & ADDR_4) != 0u) {
        OSPI_AR(o) = addr;
    } else {
        OSPI_IR(o) = op;
    }
    for (i = 0; i < len; ++i) {
        if (!wait_sr(o, OSR_FTF, OSR_FTF)) return 0;
        buf[i] = OSPI_DR8(o);
    }
    return wait_and_clear(o, OSR_TCF);
}

/* HAL_XSPI_Transmit: the first DR write starts the command. */
static int ospi_write(uint32_t o, uint32_t op, uint32_t ccr, uint32_t addr,
                      const volatile uint8_t *buf, uint32_t len)
{
    uint32_t i;

    if (!ospi_config(o, op, ccr, 0u, len)) return 0;
    OSPI_AR(o) = addr;
    for (i = 0; i < len; ++i) {
        if (!wait_sr(o, OSR_FTF, OSR_FTF)) return 0;
        OSPI_DR8(o) = buf[i];
    }
    return wait_and_clear(o, OSR_TCF);
}

/* HAL_DMA_Start_IT */
static void dma_start(uint32_t tr1, uint32_t tr2, uint32_t src, uint32_t dst, uint32_t len)
{
    g_dma_flags = 0u;
    DMA_CTR1 = tr1;
    DMA_CTR2 = tr2;
    DMA_CLLR = 0u;
    DMA_CBR1 = len;
    DMA_CSAR = src;
    DMA_CDAR = dst;
    DMA_CFCR = DMA_SR_ALL;
    DMA_CCR = DMA_CCR_TCIE | DMA_CCR_ERRIE;
    __asm volatile("dsb");
    DMA_CCR |= DMA_CCR_EN;
}

static int ospi_dma_finish(uint32_t o)
{
    int ok = wait_event(&g_ospi_flags, OSR_TCF | OSR_TEF);

    g_dma_ospi = 0u;
    return ok && (g_ospi_flags & OSR_TEF) == 0u &&
           (g_dma_flags & (DMA_SR_TCF | DMA_SR_ERRORS)) == DMA_SR_TCF &&
           wait_sr(o, OSR_BUSY, 0u);
}

/* HAL_XSPI_Transmit_DMA */
static int ospi_write_dma(uint32_t o, uint32_t req, uint32_t op, uint32_t ccr, uint32_t addr,
                          uint32_t len)
{
    if (!ospi_config(o, op, ccr, 0u, len)) return 0;
    OSPI_AR(o) = addr;
    g_ospi_flags = 0u;
    g_dma_ospi = o;
    dma_start(TR1_WORDS | TR1_FROM_SRAM, req | TR2_DREQ, ADDR(g_buf), OSPI_DR_ADDR(o), len);
    OSPI_CR(o) |= CR_TEIE;
    OSPI_CR(o) |= CR_DMAEN;
    return ospi_dma_finish(o);
}

/* HAL_XSPI_Receive_DMA: the command starts before DMAEN is set. */
static int ospi_read_dma(uint32_t o, uint32_t req, uint32_t op, uint32_t ccr, uint32_t tcr,
                         uint32_t addr, uint32_t len)
{
    if (!ospi_config(o, op, ccr, tcr, len)) return 0;
    ospi_set_fmode(o, FMODE_READ);
    g_ospi_flags = 0u;
    g_dma_ospi = o;
    dma_start(TR1_WORDS | TR1_TO_MEMORY, req, OSPI_DR_ADDR(o), ADDR(g_buf), len);
    OSPI_CR(o) |= CR_TEIE;
    OSPI_AR(o) = addr;
    OSPI_CR(o) |= CR_DMAEN;
    return ospi_dma_finish(o);
}

/* HAL_XSPI_AutoPolling on SR1, stopping at the first match. */
static int nor_poll_start(uint32_t o, uint32_t mask, uint32_t match, uint32_t ie)
{
    if (!ospi_config(o, OP_READ_SR1, INSTR_1 | DATA_1, TCR_SSHIFT, 1u)) return 0;
    OSPI_PSMAR(o) = match;
    OSPI_PSMKR(o) = mask;
    OSPI_PIR(o) = 0x10u;
    OSPI_CR(o) = (OSPI_CR(o) & ~CR_FMODE) | CR_APMS | FMODE_POLL | ie;
    OSPI_IR(o) = OP_READ_SR1;
    return 1;
}

static int nor_poll(uint32_t o, uint32_t mask, uint32_t match)
{
    return nor_poll_start(o, mask, match, 0u) && wait_and_clear(o, OSR_SMF);
}

static int nor_write_enable(uint32_t o)
{
    return ospi_command(o, OP_WREN) && nor_poll(o, SR1_WEL, SR1_WEL);
}

static int nor_erase_start(uint32_t o)
{
    if (!ospi_config(o, OP_ERASE_4K, INSTR_1 | ADDR_1, 0u, 0u)) return 0;
    OSPI_AR(o) = NOR_ADDR;
    return wait_and_clear(o, OSR_TCF);
}

/* The first status read must show BUSY; the match interrupt ends the wait. */
static int nor_erase_wait(uint32_t o)
{
    g_ospi_flags = 0u;
    if (!nor_poll_start(o, SR1_BUSY, 0u, CR_SMIE)) return 0;
    if (!wait_sr(o, OSR_FTF, OSR_FTF)) return 0;
    if ((OSPI_DR8(o) & SR1_BUSY) == 0u) return 0;
    return wait_event(&g_ospi_flags, OSR_SMF) && wait_sr(o, OSR_BUSY, 0u);
}

static int nor_is_blank(uint32_t o)
{
    volatile uint8_t *buf = (volatile uint8_t *)g_buf;
    uint32_t i;

    if (!ospi_read(o, OP_NOR_READ_114, INSTR_1 | ADDR_1 | DATA_4, TCR_SSHIFT | 8u,
                   NOR_ADDR, buf, RECORDS_LEN)) return 0;
    for (i = 0; i < RECORDS_LEN; ++i) {
        if (buf[i] != 0xFFu) return 0;
    }
    return 1;
}

static uint8_t record_byte(uint32_t offset)
{
    static const char tag[] = TAG;
    uint32_t i = offset % RECORD_LEN;

    return i < TAG_LEN ? (uint8_t)tag[i] : (uint8_t)(offset + 0x31u);
}

static int nor_append(uint32_t o, uint32_t req, uint32_t index, int dma)
{
    volatile uint8_t *buf = (volatile uint8_t *)g_buf;
    uint32_t offset = index * RECORD_LEN;
    uint32_t ccr = INSTR_1 | ADDR_1 | DATA_4;
    uint32_t i;
    int ok;

    for (i = 0; i < RECORD_LEN; ++i) {
        buf[i] = record_byte(offset + i);
    }
    if (!nor_write_enable(o)) return 0;
    if (dma) {
        ok = ospi_write_dma(o, req, OP_NOR_PROG_114, ccr, NOR_ADDR + offset, RECORD_LEN);
    } else {
        ok = ospi_write(o, OP_NOR_PROG_114, ccr, NOR_ADDR + offset, buf, RECORD_LEN);
    }
    return ok && nor_poll(o, SR1_BUSY, 0u);
}

static int records_match(uint32_t addr)
{
    uint32_t i;

    for (i = 0; i < RECORDS_LEN; ++i) {
        if (REG8(addr + i) != record_byte(i)) return 0;
    }
    return 1;
}

/* EBh with mode bits FFh (no continuous read) and 4 dummy cycles. */
static int nor_map(uint32_t o)
{
    if (!ospi_config(o, OP_READ_144, INSTR_1 | ADDR_4 | ALT8_4 | DATA_4, TCR_SSHIFT | 4u, 0u)) {
        return 0;
    }
    OSPI_ABR(o) = 0xFFu;
    ospi_set_fmode(o, FMODE_MAPPED);
    return (OSPI_SR(o) & OSR_BUSY) == 0u;
}

/* DQSE is needed for memory-mapped writes even without a DQS pin (ES0565 2.5.1). */
static int psram_map(uint32_t o)
{
    if (!ospi_config(o, OP_READ_144, INSTR_1 | ADDR_4 | DATA_4, TCR_SSHIFT | 6u, 0u)) return 0;
    OSPI_WCCR(o) = INSTR_1 | ADDR_4 | DATA_4 | CCR_DQSE;
    OSPI_WTCR(o) = 0u;
    OSPI_WIR(o) = OP_PSRAM_WRITE;
    ospi_set_fmode(o, FMODE_MAPPED);
    return (OSPI_SR(o) & OSR_BUSY) == 0u;
}

/* HAL_XSPI_Abort, after at least one window access. */
static int ospi_unmap(uint32_t o)
{
    __asm volatile("dsb");
    if ((OSPI_SR(o) & OSR_BUSY) == 0u) return 0;
    OSPI_FCR(o) = OSR_TCF;
    OSPI_CR(o) |= CR_ABORT;
    if (!wait_and_clear(o, OSR_TCF)) return 0;
    ospi_set_fmode(o, FMODE_WRITE);
    return 1;
}

static int device_reset(uint32_t o)
{
    if (!ospi_command(o, OP_RESET_ENABLE) || !ospi_command(o, OP_RESET)) return 0;
    delay_loop(4000u);                  /* NOR tRST is 30 us */
    return 1;
}

static int nor_id_matches(uint32_t o, int *match)
{
    volatile uint8_t id[3];

    if (!ospi_read(o, OP_READ_ID, INSTR_1 | DATA_1, TCR_SSHIFT, 0u, id, 3u)) return 0;
    *match = id[0] == 0xEFu && id[1] == 0x40u && id[2] == 0x18u;
    return 1;
}

static int nor_has_sfdp(uint32_t o)
{
    volatile uint8_t sig[4];

    if (!ospi_read(o, OP_SFDP, INSTR_1 | ADDR_1 | DATA_1, TCR_SSHIFT | 8u, 0u, sig, 4u)) return 0;
    return sig[0] == 'S' && sig[1] == 'F' && sig[2] == 'D' && sig[3] == 'P';
}

static int psram_has_id(uint32_t o)
{
    volatile uint8_t id[2];

    if (!ospi_read(o, OP_READ_ID, INSTR_1 | ADDR_1 | DATA_1, TCR_SSHIFT, 0u, id, 2u)) return 0;
    return id[0] == 0x0Du && id[1] == 0x5Du;
}

static uint32_t pattern(uint32_t addr, uint32_t width)
{
    uint32_t value = 0u;
    uint32_t i;

    for (i = 0; i < width; ++i) {
        value |= (((addr + i) * 0x9E3779B1u) >> 24) << (8u * i);
    }
    return value;
}

static void window_store(uint32_t addr, uint32_t width, uint32_t value)
{
    if (width == 1u) {
        REG8(addr) = (uint8_t)value;
    } else if (width == 2u) {
        REG16(addr) = (uint16_t)value;
    } else {
        REG32(addr) = value;
    }
}

static uint32_t window_load(uint32_t addr, uint32_t width)
{
    if (width == 1u) return REG8(addr);
    if (width == 2u) return REG16(addr);
    return REG32(addr);
}

/* Each block is read back with another access size than it was written with. */
static int psram_pattern(uint32_t window)
{
    uint32_t block;
    uint32_t width;
    uint32_t addr;
    uint32_t i;

    for (block = 0; block < BLOCKS; ++block) {
        width = 1u << (block % 3u);
        addr = window + block * BLOCK_STRIDE;
        for (i = 0; i < BLOCK_LEN; i += width) {
            window_store(addr + i, width, pattern(addr + i, width));
        }
    }
    for (block = 0; block < BLOCKS; ++block) {
        width = 1u << ((block + 1u) % 3u);
        addr = window + block * BLOCK_STRIDE;
        for (i = 0; i < BLOCK_LEN; i += width) {
            if (window_load(addr + i, width) != pattern(addr + i, width)) return 0;
        }
    }
    return 1;
}

static void fill_buffer(uint32_t seed)
{
    uint32_t i;

    for (i = 0; i < FILL_WORDS; ++i) {
        g_buf[i] = pattern(seed + 4u * i, 4u);
    }
}

static int fill_matches(uint32_t addr, uint32_t seed)
{
    uint32_t i;

    for (i = 0; i < FILL_WORDS; ++i) {
        if (REG32(addr + 4u * i) != pattern(seed + 4u * i, 4u)) return 0;
    }
    return 1;
}

/* The window is secure after reset (GTZC MPCWM), hence DSEC. */
static int memory_dma_to_window(uint32_t addr)
{
    dma_start(TR1_WORDS | TR1_FROM_SRAM | TR1_TO_MEMORY, TR2_SWREQ, ADDR(g_buf), addr,
              FILL_WORDS * 4u);
    return wait_event(&g_dma_flags, DMA_SR_TCF | DMA_SR_ERRORS) &&
           (g_dma_flags & DMA_SR_ERRORS) == 0u;
}

static void sau_region(uint32_t index, uint32_t base, uint32_t size)
{
    SAU_RNR = index;
    SAU_RBAR = base;
    SAU_RLAR = (base + size - 0x20u) | 1u;
}

static void sau_enable(uint32_t on)
{
    SAU_CTRL = on;
    __asm volatile("dsb\n isb");
}

/* ldr r0, [r0]; bx lr, then str r1, [r0]; bx lr. */
static void ns_code_install(uint32_t window)
{
    REG32(NS_CODE_S) = 0x47706800u;
    REG32(NS_CODE_S + 4u) = 0x47706001u;
    __asm volatile("dsb");
    NS_CODE_SECCFGR &= ~1u;
    sau_region(0u, window, 0x800000u);
    sau_region(1u, NS_CODE_NS, 0x200u);
}

/* Interrupts stay masked: there is no Non-secure stack. */
static uint32_t ns_call(uint32_t entry, uint32_t addr, uint32_t value)
{
    register uint32_t r0 __asm("r0") = addr;
    register uint32_t r1 __asm("r1") = value;
    register uint32_t r3 __asm("r3") = entry;

    sau_enable(1u);
    __asm volatile("cpsid i\n blxns r3\n cpsie i"
                   : "+r"(r0), "+r"(r1), "+r"(r3) : : "r2", "r12", "lr", "cc", "memory");
    __asm volatile("dsb");
    sau_enable(0u);
    return r0;
}

static uint32_t ns_load(uint32_t addr)
{
    return ns_call(NS_CODE_NS, addr, 0u);
}

static void ns_store(uint32_t addr, uint32_t value)
{
    (void)ns_call(NS_CODE_NS + 4u, addr, value);
}

/* Non-secure code needs MPCWM besides the SAU. Closed again at the end, since
 * the other parts are secure. A blocked load reads 0 in m33mu; the RM does not
 * give the value. */
static void nonsecure_part(uint32_t o, uint32_t window)
{
    uint32_t addr = window + NS_ADDR;

    ns_code_install(window);
    STEP(0x2c, psram_map(o));
    REG32(addr) = 0x11223344u;
    STEP(0x2d, ns_load(addr) == 0u);
    ns_store(addr, 0x55667788u);
    STEP(0x2e, REG32(addr) == 0x11223344u);

    MPCWM1_AR = MPCWM_8MB;
    MPCWM1_ACFGR = MPCWM_OPEN;
    __asm volatile("dsb");
    STEP(0x2f, ns_load(addr) == 0x11223344u);
    ns_store(addr, 0x55667788u);
    STEP(0x36, ns_load(addr) == 0x55667788u);

    MPCWM1_ACFGR = 0u;
    __asm volatile("dsb");
    STEP(0x37, REG32(addr) == 0x55667788u);
    STEP(0x38, ospi_unmap(o));
}

static void nor_part(uint32_t o, uint32_t window, uint32_t req)
{
    uint32_t i;
    int match = 0;

    STEP(0x10, ospi_init(o, NOR_DEVSIZE, 0u));
    STEP(0x11, device_reset(o));
    STEP(0x12, nor_id_matches(o, &match) && match);
    STEP(0x13, nor_has_sfdp(o));

    STEP(0x14, nor_write_enable(o));
    STEP(0x15, nor_erase_start(o));
    STEP(0x16, nor_erase_wait(o));
    STEP(0x17, nor_is_blank(o));

    for (i = 0; i < RECORDS; ++i) {
        STEP(0x18, nor_append(o, req, i, i >= RECORDS / 2u));
    }

    STEP(0x19, nor_map(o));
    STEP(0x1a, records_match(window + NOR_ADDR));
    STEP(0x1b, ospi_unmap(o));

    for (i = 0; i < RECORDS_LEN / 4u; ++i) {
        g_buf[i] = 0u;
    }
    STEP(0x1c, ospi_read_dma(o, req, OP_NOR_READ_114, INSTR_1 | ADDR_1 | DATA_4,
                             TCR_SSHIFT | 8u, NOR_ADDR, RECORDS_LEN));
    STEP(0x1d, records_match(ADDR(g_buf)));
}

static void psram_part(uint32_t o, uint32_t window, uint32_t req)
{
    STEP(0x20, ospi_init(o, PSRAM_DEVSIZE, PSRAM_REFRESH));
    STEP(0x21, device_reset(o));
    STEP(0x22, psram_has_id(o));

    STEP(0x23, psram_map(o));
    STEP(0x24, psram_pattern(window));
    STEP(0x25, ospi_unmap(o));

    fill_buffer(0x1000u);
    STEP(0x26, ospi_write_dma(o, req, OP_PSRAM_WRITE, INSTR_1 | ADDR_4 | DATA_4, FILL1_ADDR,
                              FILL_WORDS * 4u));
    STEP(0x27, psram_map(o));
    STEP(0x28, fill_matches(window + FILL1_ADDR, 0x1000u));

    fill_buffer(0x5000u);
    STEP(0x29, memory_dma_to_window(window + FILL2_ADDR));
    STEP(0x2a, fill_matches(window + FILL2_ADDR, 0x5000u));
    STEP(0x2b, ospi_unmap(o));

    nonsecure_part(o, window);
}

#ifndef OCTOSPI_ONE_PORT
static void copy_part(void)
{
    uint32_t src = OCTOSPI2_WINDOW + NOR_ADDR;
    uint32_t dst = OCTOSPI1_WINDOW + COPY_ADDR;
    uint32_t i;

    STEP(0x30, nor_map(OCTOSPI2_BASE));
    STEP(0x31, psram_map(OCTOSPI1_BASE));
    for (i = 0; i < RECORDS_LEN; i += 4u) {
        REG32(dst + i) = REG32(src + i);
    }
    for (i = 0; i < RECORDS_LEN; i += 4u) {
        STEP(0x32, REG32(dst + i) == REG32(src + i));
    }
    STEP(0x33, records_match(dst));
    STEP(0x34, ospi_unmap(OCTOSPI1_BASE));
    STEP(0x35, ospi_unmap(OCTOSPI2_BASE));
}
#endif

static void board_init(void)
{
    crt_init();
    RCC_AHB1ENR |= RCC_AHB1ENR_GPDMA1EN | RCC_AHB1ENR_GTZC1EN;
#ifdef OCTOSPI_ONE_PORT
    RCC_AHB4ENR |= RCC_AHB4ENR_OCTOSPI1EN;
#else
    RCC_AHB4ENR |= RCC_AHB4ENR_OCTOSPI1EN | RCC_AHB4ENR_OCTOSPI2EN | RCC_AHB4ENR_OCTOSPIMEN;
    nvic_enable_irq(OCTOSPI2_IRQN);
#endif
    (void)RCC_AHB4ENR;
    nvic_enable_irq(OCTOSPI1_IRQN);
    nvic_enable_irq(GPDMA1_CH0_IRQN);
    DMA_SECCFGR |= 1u;
    DMA_PRIVCFGR |= 1u;
    SYST_RVR = TICK_CYCLES - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 0x7u;
    enable_irqs();
}

void Reset_Handler(void)
{
#ifdef OCTOSPI_ONE_PORT
    int is_nor = 0;
#endif

    board_init();
#ifdef OCTOSPI_ONE_PORT
    STEP(0x01, ospi_init(OCTOSPI1_BASE, NOR_DEVSIZE, 0u));
    STEP(0x02, device_reset(OCTOSPI1_BASE));
    STEP(0x03, nor_id_matches(OCTOSPI1_BASE, &is_nor));
    if (is_nor) {
        nor_part(OCTOSPI1_BASE, OCTOSPI1_WINDOW, OCTOSPI1_REQ);
    } else {
        psram_part(OCTOSPI1_BASE, OCTOSPI1_WINDOW, OCTOSPI1_REQ);
    }
#else
    nor_part(OCTOSPI2_BASE, OCTOSPI2_WINDOW, OCTOSPI2_REQ);
    psram_part(OCTOSPI1_BASE, OCTOSPI1_WINDOW, OCTOSPI1_REQ);
    copy_part();
#endif
    test_pass();
}
