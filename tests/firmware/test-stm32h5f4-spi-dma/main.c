/* SPI1 through GPDMA1 against --spiflash:SPI1:...:cs=PB0, following the
 * STM32CubeH5 HAL sequences: the DMA complete interrupt enables EOTIE and the
 * SPI EOT interrupt closes the transfer. Channel 0 serves RX, channel 1 TX. */

#include <stdint.h>
#include "signal_test.h"

#define POLL_MAX    200000u

#define RCC_AHB1ENR          REG32(RCC_BASE + 0x88u)
#define RCC_AHB1ENR_GPDMA1EN (1u << 0)
#define RCC_APB2ENR          REG32(RCC_BASE + 0xA4u)
#define RCC_APB2ENR_SPI1EN   (1u << 12)

#define SPI1_BASE   0x40013000u
#define SPI1_IRQN   55
#define SPI_CR1     REG32(SPI1_BASE + 0x00u)
#define SPI_CR2     REG32(SPI1_BASE + 0x04u)
#define SPI_CFG1    REG32(SPI1_BASE + 0x08u)
#define SPI_CFG2    REG32(SPI1_BASE + 0x0Cu)
#define SPI_IER     REG32(SPI1_BASE + 0x10u)
#define SPI_SR      REG32(SPI1_BASE + 0x14u)
#define SPI_IFCR    REG32(SPI1_BASE + 0x18u)
#define SPI_TXDR8   (*(volatile uint8_t *)(SPI1_BASE + 0x20u))
#define SPI_RXDR8   (*(volatile uint8_t *)(SPI1_BASE + 0x30u))
#define SPI_TXDR_ADDR (SPI1_BASE + 0x20u)
#define SPI_RXDR_ADDR (SPI1_BASE + 0x30u)

#define CR1_SPE      (1u << 0)
#define CR1_CSTART   (1u << 9)
#define CR1_CSUSP    (1u << 10)
#define CFG1_RXDMAEN (1u << 14)
#define CFG1_TXDMAEN (1u << 15)
#define CFG2_COMM_TX (1u << 17)
#define CFG2_COMM_RX (2u << 17)
#define CFG2_MASTER  (1u << 22)
#define IER_EOTIE    (1u << 3)
#define SR_RXP       (1u << 0)
#define SR_TXP       (1u << 1)
#define SR_EOT       (1u << 3)
#define SR_SUSP      (1u << 11)
#define IFCR_EOTC    (1u << 3)
#define IFCR_TXTFC   (1u << 4)
#define IFCR_SUSPC   (1u << 11)

#define GPDMA1_BASE     0x50020000u   /* secure alias: channels 0 and 1 are secure */
#define GPDMA1_CH0_IRQN 27
#define GPDMA1_CH1_IRQN 28
#define DMA_SECCFGR     REG32(GPDMA1_BASE + 0x00u)
#define DMA_PRIVCFGR    REG32(GPDMA1_BASE + 0x04u)
#define DMA_CH(c, off)  REG32(GPDMA1_BASE + 0x50u + 0x80u * (c) + (off))
#define CLBAR(c)        DMA_CH(c, 0x00u)
#define CFCR(c)         DMA_CH(c, 0x0Cu)
#define CSR(c)          DMA_CH(c, 0x10u)
#define CCR(c)          DMA_CH(c, 0x14u)
#define CTR1(c)         DMA_CH(c, 0x40u)
#define CTR2(c)         DMA_CH(c, 0x44u)
#define CBR1(c)         DMA_CH(c, 0x48u)
#define CSAR(c)         DMA_CH(c, 0x4Cu)
#define CDAR(c)         DMA_CH(c, 0x50u)
#define CLLR(c)         DMA_CH(c, 0x7Cu)
#define CH_RX           0u
#define CH_TX           1u

#define CCR_EN      (1u << 0)
#define CCR_RESET   (1u << 1)
#define CCR_SUSP    (1u << 2)
#define CCR_TCIE    (1u << 8)
#define CCR_HTIE    (1u << 9)
#define CCR_ERRIE   (0x7u << 10)
#define SR_IDLEF    (1u << 0)
#define SR_TCF      (1u << 8)
#define SR_HTF      (1u << 9)
#define SR_ERRORS   (0x7u << 10)
#define SR_SUSPF    (1u << 13)
#define SR_ALL      0x7F00u

/* Byte beats; the SPI stays non-secure, SRAM is secure. */
#define TR1_RX      ((1u << 19) | (1u << 31))   /* DINC, DSEC */
#define TR1_TX      ((1u << 3) | (1u << 15))    /* SINC, SSEC */
#define REQ_SPI1_RX 6u
#define REQ_SPI1_TX 7u
#define LLR_ALL     ((0x1Fu << 27) | (1u << 16))

#define FLASH_WREN  0x06u
#define FLASH_RDSR  0x05u
#define FLASH_READ  0x03u
#define FLASH_PP    0x02u
#define FLASH_SE    0x20u
#define FLASH_RDID  0x9Fu
#define PAGES       4u
#define RING        16u     /* must divide the emulator's 32 frames per circular pass */

#define ADDR(p) ((uint32_t)(uintptr_t)(p))

enum dma_mode { MODE_TXRX, MODE_TX, MODE_RX, MODE_RING };

static volatile uint8_t g_tx[4u + 256u];
static volatile uint8_t g_rx[4u + 256u];
static volatile uint8_t g_ring[RING];
static volatile uint32_t g_node[6];
static volatile uint32_t g_mode;
static volatile uint32_t g_done;
static volatile uint32_t g_errors;
static volatile uint32_t g_rx_tc;
static volatile uint32_t g_tx_tc;
static volatile uint32_t g_ring_irqs;

static void cs_low(void)
{
    GPIO_ODR(GPIOB_BASE) &= ~1u;
}

static void cs_high(void)
{
    GPIO_ODR(GPIOB_BASE) |= 1u;
}

/* HAL SPI_DMAReceiveCplt / SPI_DMATransmitReceiveCplt: arm EOT, the SPI IRQ closes. */
void GPDMA1_CH0_Handler(void)
{
    uint32_t sr = CSR(CH_RX);

    if ((sr & SR_ERRORS) != 0u) {
        CFCR(CH_RX) = SR_ERRORS;
        g_errors++;
    }
    if (g_mode == MODE_RING) {
        CFCR(CH_RX) = sr & (SR_HTF | SR_TCF);
        if ((sr & (SR_HTF | SR_TCF)) != 0u) g_ring_irqs++;
        return;
    }
    if ((sr & SR_TCF) != 0u) {
        CFCR(CH_RX) = SR_TCF;
        g_rx_tc++;
        SPI_IER |= IER_EOTIE;
    }
}

/* HAL SPI_DMATransmitCplt; in full duplex the RX channel closes instead. */
void GPDMA1_CH1_Handler(void)
{
    uint32_t sr = CSR(CH_TX);

    if ((sr & SR_ERRORS) != 0u) {
        CFCR(CH_TX) = SR_ERRORS;
        g_errors++;
    }
    if ((sr & SR_TCF) != 0u) {
        CFCR(CH_TX) = SR_TCF;
        g_tx_tc++;
        if (g_mode == MODE_TX) SPI_IER |= IER_EOTIE;
    }
}

/* HAL_SPI_IRQHandler EOT branch and SPI_CloseTransfer. */
void SPI1_Handler(void)
{
    uint32_t sr = SPI_SR;

    if ((sr & SR_EOT) != 0u && (SPI_IER & IER_EOTIE) != 0u) {
        SPI_IFCR = IFCR_EOTC | IFCR_TXTFC | IFCR_SUSPC;
        SPI_IER = 0u;
        SPI_CR1 = 0u;
        SPI_CFG1 &= ~(CFG1_TXDMAEN | CFG1_RXDMAEN);
        g_done = 1u;
    }
}

static void wait_flag(volatile uint32_t *flag, uint32_t at_least)
{
    uint32_t n;

    for (n = 0; *flag < at_least; ++n) {
        if (n > POLL_MAX) test_fail();
    }
}

static void wait_reg(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    uint32_t n;

    for (n = 0; (*reg & mask) != value; ++n) {
        if (n > POLL_MAX) test_fail();
    }
}

/* HAL_SPI_TransmitReceive (polling), one byte per frame. */
static void spi_poll_xfer(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    uint32_t i;
    uint8_t in;

    SPI_CFG2 = CFG2_MASTER;
    SPI_CR2 = len;
    SPI_CR1 = CR1_SPE;
    SPI_CR1 = CR1_SPE | CR1_CSTART;
    for (i = 0; i < len; ++i) {
        wait_reg(&SPI_SR, SR_TXP, SR_TXP);
        SPI_TXDR8 = tx != 0 ? tx[i] : 0xFFu;
        wait_reg(&SPI_SR, SR_RXP, SR_RXP);
        in = SPI_RXDR8;
        if (rx != 0) rx[i] = in;
    }
    wait_reg(&SPI_SR, SR_EOT, SR_EOT);
    SPI_IFCR = IFCR_EOTC | IFCR_TXTFC;
    SPI_CR1 = 0u;
}

static uint8_t flash_status(void)
{
    uint8_t tx[2] = { FLASH_RDSR, 0xFFu };
    uint8_t rx[2];

    cs_low();
    spi_poll_xfer(tx, rx, 2u);
    cs_high();
    return rx[1];
}

static void flash_cmd(const uint8_t *tx, uint32_t len)
{
    cs_low();
    spi_poll_xfer(tx, 0, len);
    cs_high();
}

static void flash_wren(void)
{
    static const uint8_t wren = FLASH_WREN;

    flash_cmd(&wren, 1u);
    if ((flash_status() & 0x02u) == 0u) test_fail();
}

static void flash_wait_ready(void)
{
    uint32_t n;

    for (n = 0; (flash_status() & 0x01u) != 0u; ++n) {
        if (n > POLL_MAX) test_fail();
    }
}

/* HAL_DMA_Start_IT */
static void dma_start(uint32_t c, uint32_t tr1, uint32_t req, uint32_t sar, uint32_t dar,
                      uint32_t bytes, uint32_t ie)
{
    CTR1(c) = tr1;
    CTR2(c) = req;
    CLLR(c) = 0u;
    CBR1(c) = bytes;
    CSAR(c) = sar;
    CDAR(c) = dar;
    CFCR(c) = SR_ALL;
    CCR(c) = ie | CCR_EN;
}

/* HAL_DMA_Abort: suspend, wait for SUSPF, reset. */
static void dma_abort(uint32_t c)
{
    CCR(c) |= CCR_SUSP;
    wait_reg(&CSR(c), SR_SUSPF, SR_SUSPF);
    CCR(c) |= CCR_RESET;
    CFCR(c) = SR_ALL;
}

static void spi_go(uint32_t len)
{
    SPI_CR2 = len;
    SPI_CR1 = CR1_SPE;
    SPI_CR1 = CR1_SPE | CR1_CSTART;
    wait_flag(&g_done, 1u);
    if ((SPI_CR1 & CR1_SPE) != 0u || (SPI_CFG1 & (CFG1_TXDMAEN | CFG1_RXDMAEN)) != 0u) test_fail();
}

/* HAL_SPI_TransmitReceive_DMA */
static void spi_txrx_dma(uint32_t len)
{
    g_mode = MODE_TXRX;
    g_done = 0u;
    SPI_CFG2 = CFG2_MASTER;
    SPI_CFG1 &= ~(CFG1_TXDMAEN | CFG1_RXDMAEN);
    dma_start(CH_RX, TR1_RX, REQ_SPI1_RX, SPI_RXDR_ADDR, ADDR(g_rx), len, CCR_TCIE | CCR_ERRIE);
    SPI_CFG1 |= CFG1_RXDMAEN;
    dma_start(CH_TX, TR1_TX, REQ_SPI1_TX, ADDR(g_tx), SPI_TXDR_ADDR, len, CCR_ERRIE);
    SPI_CFG1 |= CFG1_TXDMAEN;
    spi_go(len);
}

/* HAL_SPI_Transmit_DMA (SPI_2LINES_TX) */
static void spi_tx_dma(uint32_t len)
{
    g_mode = MODE_TX;
    g_done = 0u;
    SPI_CFG2 = CFG2_MASTER | CFG2_COMM_TX;
    SPI_CFG1 &= ~CFG1_TXDMAEN;
    dma_start(CH_TX, TR1_TX, REQ_SPI1_TX, ADDR(g_tx), SPI_TXDR_ADDR, len, CCR_TCIE | CCR_ERRIE);
    SPI_CFG1 |= CFG1_TXDMAEN;
    spi_go(len);
}

/* HAL_SPI_Receive_DMA (SPI_2LINES_RX) */
static void spi_rx_dma(uint32_t len)
{
    g_mode = MODE_RX;
    g_done = 0u;
    SPI_CFG2 = CFG2_MASTER | CFG2_COMM_RX;
    SPI_CFG1 &= ~CFG1_RXDMAEN;
    dma_start(CH_RX, TR1_RX, REQ_SPI1_RX, SPI_RXDR_ADDR, ADDR(g_rx), len, CCR_TCIE | CCR_ERRIE);
    SPI_CFG1 |= CFG1_RXDMAEN;
    spi_go(len);
}

static void board_init(void)
{
    crt_init();
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC_AHB1ENR |= RCC_AHB1ENR_GPDMA1EN;
    RCC_APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC_AHB1ENR;
    cs_high();
    gpio_set_output(GPIOB_BASE, 0);
    DMA_SECCFGR |= 0x3u;
    DMA_PRIVCFGR |= 0x3u;
    nvic_enable_irq(GPDMA1_CH0_IRQN);
    nvic_enable_irq(GPDMA1_CH1_IRQN);
    nvic_enable_irq(SPI1_IRQN);
    enable_irqs();
}

static void test_rdid(void)
{
    g_tx[0] = FLASH_RDID;
    g_tx[1] = 0u;
    g_tx[2] = 0u;
    g_tx[3] = 0u;
    cs_low();
    spi_txrx_dma(4u);
    cs_high();
    if (g_rx[1] != 0xC2u || g_rx[2] != 0x20u || g_rx[3] != 0x0Cu) test_fail();
    if (g_rx_tc != 1u || g_tx_tc != 0u) test_fail();
}

static void test_erase_and_program(void)
{
    static const uint8_t se[4] = { FLASH_SE, 0u, 0u, 0u };
    uint32_t page;
    uint32_t i;

    flash_wren();
    flash_cmd(se, 4u);
    flash_wait_ready();
    for (page = 0; page < PAGES; ++page) {
        flash_wren();
        g_tx[0] = FLASH_PP;
        g_tx[1] = 0u;
        g_tx[2] = (uint8_t)page;
        g_tx[3] = 0u;
        for (i = 0; i < 256u; ++i) {
            g_tx[4u + i] = (uint8_t)i;
        }
        cs_low();
        spi_tx_dma(4u + 256u);
        cs_high();
        flash_wait_ready();
    }
    if (g_tx_tc != PAGES) test_fail();
}

static void test_read_full_duplex(void)
{
    uint32_t i;

    g_tx[0] = FLASH_READ;
    g_tx[1] = 0u;
    g_tx[2] = 1u;
    g_tx[3] = 0u;
    for (i = 0; i < 256u; ++i) {
        g_tx[4u + i] = 0u;
        g_rx[4u + i] = 0u;
    }
    cs_low();
    spi_txrx_dma(4u + 256u);
    cs_high();
    for (i = 0; i < 256u; ++i) {
        if (g_rx[4u + i] != (uint8_t)i) test_fail();
    }
}

/* Command by CPU, data by HAL_SPI_Receive_DMA under the same CS. */
static void test_read_rx_only(void)
{
    static const uint8_t rd[4] = { FLASH_READ, 0u, 2u, 0x10u };
    uint32_t i;

    for (i = 0; i < 64u; ++i) {
        g_rx[i] = 0u;
    }
    cs_low();
    spi_poll_xfer(rd, 0, 4u);
    spi_rx_dma(64u);
    cs_high();
    for (i = 0; i < 64u; ++i) {
        if (g_rx[i] != (uint8_t)(0x10u + i)) test_fail();
    }
}

/* Receive into a circular list with TSIZE = 0, stopped as HAL_SPI_Abort does. */
static void test_ring_and_abort(void)
{
    static const uint8_t rd[4] = { FLASH_READ, 0u, 0u, 0u };
    uint32_t lli = ADDR(g_node);
    uint32_t i;

    cs_low();
    spi_poll_xfer(rd, 0, 4u);
    g_mode = MODE_RING;
    g_node[0] = TR1_RX;
    g_node[1] = REQ_SPI1_RX;
    g_node[2] = RING;
    g_node[3] = SPI_RXDR_ADDR;
    g_node[4] = ADDR(g_ring);
    g_node[5] = LLR_ALL | (lli & 0xFFFCu);
    CTR1(CH_RX) = 0u;
    CTR2(CH_RX) = 0u;
    CFCR(CH_RX) = SR_ALL;
    CCR(CH_RX) = CCR_HTIE | CCR_TCIE | CCR_ERRIE;
    CBR1(CH_RX) = 0u;
    CLBAR(CH_RX) = lli & 0xFFFF0000u;
    CLLR(CH_RX) = LLR_ALL | (lli & 0xFFFCu);
    CCR(CH_RX) |= CCR_EN;
    SPI_CFG2 = CFG2_MASTER | CFG2_COMM_RX;
    SPI_CFG1 = CFG1_RXDMAEN;
    SPI_CR2 = 0u;
    SPI_CR1 = CR1_SPE;
    SPI_CR1 = CR1_SPE | CR1_CSTART;
    wait_flag(&g_ring_irqs, 2u);

    SPI_IER &= ~IER_EOTIE;
    SPI_CR1 |= CR1_CSUSP;
    wait_reg(&SPI_CR1, CR1_CSTART, 0u);
    wait_reg(&SPI_SR, SR_SUSP, SR_SUSP);
    SPI_IFCR = IFCR_SUSPC;
    wait_reg(&SPI_SR, SR_SUSP, 0u);
    dma_abort(CH_RX);
    SPI_CR1 = 0u;
    SPI_CFG1 = 0u;
    cs_high();
    if ((CCR(CH_RX) & CCR_EN) != 0u || (CSR(CH_RX) & SR_IDLEF) == 0u) test_fail();
    if ((g_ring[0] % RING) != 0u) test_fail();
    for (i = 1; i < RING; ++i) {
        if (g_ring[i] != (uint8_t)(g_ring[0] + i)) test_fail();
    }
}

void Reset_Handler(void)
{
    board_init();
    test_rdid();
    test_erase_and_program();
    test_read_full_duplex();
    test_read_rx_only();
    test_ring_and_abort();
    if (g_errors != 0u) test_fail();
    test_pass();
}
