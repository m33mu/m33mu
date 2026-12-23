/* PWM on PA5 (TIM2 CH1), 100 us period at 64 MHz. Duty, period and prescaler
 * are rewritten in mid-period; each must act from the next period on. */

#include <stdint.h>
#include "signal_test.h"

#define PIN 5

#define GPIO_AFRL(base)     REG32((base) + 0x20u)
#define RCC_APB1LENR_TIM2EN (1u << 0)

#define TIM2_BASE  0x40000000u
#define TIM_CR1    REG32(TIM2_BASE + 0x00u)
#define TIM_SR     REG32(TIM2_BASE + 0x10u)
#define TIM_EGR    REG32(TIM2_BASE + 0x14u)
#define TIM_CCMR1  REG32(TIM2_BASE + 0x18u)
#define TIM_CCER   REG32(TIM2_BASE + 0x20u)
#define TIM_CNT    REG32(TIM2_BASE + 0x24u)
#define TIM_PSC    REG32(TIM2_BASE + 0x28u)
#define TIM_ARR    REG32(TIM2_BASE + 0x2Cu)
#define TIM_CCR1   REG32(TIM2_BASE + 0x34u)

#define TIM_CR1_CEN       (1u << 0)
#define TIM_CR1_ARPE      (1u << 7)
#define TIM_SR_UIF        (1u << 0)
#define TIM_CCMR1_PWM1    (6u << 4)
#define TIM_CCMR1_OC1PE   (1u << 3)
#define WAIT_LIMIT        100000u

static void wait_count(uint32_t cnt)
{
    uint32_t i;
    for (i = 0; i < WAIT_LIMIT; ++i) {
        if (TIM_CNT >= cnt) {
            return;
        }
    }
    test_fail();
}

static void wait_update(void)
{
    uint32_t i;
    for (i = 0; i < WAIT_LIMIT; ++i) {
        if ((TIM_SR & TIM_SR_UIF) != 0u) {
            TIM_SR = 0u;
            return;
        }
    }
    test_fail();
}

void Reset_Handler(void)
{
    crt_init();
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC_APB1ENR_TIM |= RCC_APB1LENR_TIM2EN;
    GPIO_AFRL(GPIOA_BASE) = (GPIO_AFRL(GPIOA_BASE) & ~(0xFu << (PIN * 4))) | (1u << (PIN * 4));
    GPIO_MODER(GPIOA_BASE) = (GPIO_MODER(GPIOA_BASE) & ~(0x3u << (PIN * 2))) | (0x2u << (PIN * 2));

    TIM_CR1 = TIM_CR1_ARPE;
    TIM_CCMR1 = TIM_CCMR1_PWM1 | TIM_CCMR1_OC1PE;
    TIM_ARR = 6399u;
    TIM_CCR1 = 1600u;
    TIM_EGR = 1u;
    TIM_SR = 0u;

    signal_trigger_marker();
    TIM_CCER = 1u;
    TIM_CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* 25 us high, 75 us low; an immediate duty would add a pulse here. */
    wait_count(2000u);
    TIM_CCR1 = 4800u;
    wait_update();

    /* 75 us high, 25 us low. */
    wait_count(2000u);
    TIM_ARR = 3199u;
    TIM_CCR1 = 800u;
    if (TIM_ARR != 3199u || TIM_CCR1 != 800u) {
        test_fail();
    }
    wait_update();

    /* 12.5 us high, 37.5 us low. */
    wait_count(1000u);
    TIM_PSC = 1u;
    wait_update();

    /* 25 us high, 75 us low, then the next period starts. */
    wait_update();
    test_pass();
}
