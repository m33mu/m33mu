#include <stdint.h>

extern void Reset_Handler(void);
extern unsigned long _estack;

static void default_handler(void)
{
    while (1) {
    }
}

void NMI_Handler(void)            __attribute__((weak, alias("default_handler")));
void HardFault_Handler(void)      __attribute__((weak, alias("default_handler")));
void MemManage_Handler(void)      __attribute__((weak, alias("default_handler")));
void BusFault_Handler(void)       __attribute__((weak, alias("default_handler")));
void UsageFault_Handler(void)     __attribute__((weak, alias("default_handler")));
void SecureFault_Handler(void)    __attribute__((weak, alias("default_handler")));
void SVC_Handler(void)            __attribute__((weak, alias("default_handler")));
void DebugMon_Handler(void)       __attribute__((weak, alias("default_handler")));
void PendSV_Handler(void)         __attribute__((weak, alias("default_handler")));
void SysTick_Handler(void)        __attribute__((weak, alias("default_handler")));

void RTC_Handler(void)    __attribute__((weak, alias("default_handler")));
void RTC_S_Handler(void)  __attribute__((weak, alias("default_handler")));
void GTZC_Handler(void)   __attribute__((weak, alias("default_handler")));
void EXTI0_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI1_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI2_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI3_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI4_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI5_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI6_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI7_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI8_Handler(void)  __attribute__((weak, alias("default_handler")));
void EXTI9_Handler(void)  __attribute__((weak, alias("default_handler")));
void ADC1_Handler(void)   __attribute__((weak, alias("default_handler")));
void ADC3_Handler(void)   __attribute__((weak, alias("default_handler")));
void GPDMA1_CH0_Handler(void) __attribute__((weak, alias("default_handler")));

/* 166 entries (664 bytes) need a 1 KB aligned VTOR; the table sits at the flash origin. */
__attribute__((section(".isr_vector")))
const uint32_t vector_table[16 + 150] = {
    [0] = (uint32_t)&_estack,
    [1] = (uint32_t)&Reset_Handler,
    [2] = (uint32_t)&NMI_Handler,
    [3] = (uint32_t)&HardFault_Handler,
    [4] = (uint32_t)&MemManage_Handler,
    [5] = (uint32_t)&BusFault_Handler,
    [6] = (uint32_t)&UsageFault_Handler,
    [7] = (uint32_t)&SecureFault_Handler,
    [8] = 0, [9] = 0, [10] = 0,
    [11] = (uint32_t)&SVC_Handler,
    [12] = (uint32_t)&DebugMon_Handler,
    [13] = 0,
    [14] = (uint32_t)&PendSV_Handler,
    [15] = (uint32_t)&SysTick_Handler,
    [16 ... 165] = (uint32_t)&default_handler,
    [16 + 2] = (uint32_t)&RTC_Handler,
    [16 + 3] = (uint32_t)&RTC_S_Handler,
    [16 + 8] = (uint32_t)&GTZC_Handler,
    /* IRQn = 11+line -> vector_table[16 + 11 + line] = vector_table[27+line] */
    [27] = (uint32_t)&EXTI0_Handler,
    [28] = (uint32_t)&EXTI1_Handler,
    [29] = (uint32_t)&EXTI2_Handler,
    [30] = (uint32_t)&EXTI3_Handler,
    [31] = (uint32_t)&EXTI4_Handler,
    [32] = (uint32_t)&EXTI5_Handler,
    [33] = (uint32_t)&EXTI6_Handler,
    [34] = (uint32_t)&EXTI7_Handler,
    [35] = (uint32_t)&EXTI8_Handler,
    [36] = (uint32_t)&EXTI9_Handler,
    /* GPDMA1 CH0 is IRQ 27 on the H5 parts only; the U585 uses IRQ 29 */
    [16 + 27] = (uint32_t)&GPDMA1_CH0_Handler,
    [16 + 37] = (uint32_t)&ADC1_Handler,
    [16 + 149] = (uint32_t)&ADC3_Handler,
};
