#include "sys_clock.h"
#include <imxrt.h>

static volatile uint32_t g_tick_ms = 0;
static volatile uint8_t  g_tick_pending = 0;

static void pit_isr(void) {
    if (PIT_TFLG0 & PIT_TFLG_TIF) {
        PIT_TFLG0 = PIT_TFLG_TIF;  
        g_tick_ms++;
        g_tick_pending = 1;
        __asm__ volatile ("dsb" ::: "memory");
    }
}

void sys_clock_init(void) {
    ARM_DEMCR |= ARM_DEMCR_TRCENA;
    ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
    ARM_DWT_CYCCNT = 0;
}

void sys_pit_1khz_start(void) {
    CCM_CSCMR1 = (CCM_CSCMR1 & ~(CCM_CSCMR1_PERCLK_PODF(0x3F)))
                 | CCM_CSCMR1_PERCLK_CLK_SEL;

    CCM_CCGR1 |= CCM_CCGR1_PIT(CCM_CCGR_ON);

    PIT_MCR = 0x00;

    PIT_LDVAL0 = 23999U;
    PIT_TFLG0  = PIT_TFLG_TIF;

    attachInterruptVector(IRQ_PIT, pit_isr);
    NVIC_SET_PRIORITY(IRQ_PIT, 32); 
    NVIC_ENABLE_IRQ(IRQ_PIT);

    PIT_TCTRL0 = PIT_TCTRL_TIE | PIT_TCTRL_TEN;
}

uint32_t sys_micros(void) {
    return ARM_DWT_CYCCNT / 600U;
}

void sys_delay_us(uint32_t us) {
    uint32_t start = ARM_DWT_CYCCNT;
    uint32_t cycles = us * 600U;
    while ((uint32_t)(ARM_DWT_CYCCNT - start) < cycles) {
        __asm__ volatile ("nop");
    }
}

void sys_delay_ms(uint32_t ms) {
    while (ms--) {
        sys_delay_us(1000U);
    }
}

bool sys_consume_1khz_tick(uint32_t *tick_count_out) {
    if (!g_tick_pending) {
        return false;
    }
    g_tick_pending = 0;
    *tick_count_out = g_tick_ms;
    return true;
}

void sys_dcache_clean(const void *addr, uint32_t size) {
    uint32_t start = ((uint32_t)addr) & ~31U;
    uint32_t end   = ((uint32_t)addr) + size;
    __asm__ volatile ("dsb" ::: "memory");
    while (start < end) {
        SCB_CACHE_DCCMVAC = start;
        start += 32U;
    }
    __asm__ volatile ("dsb\nisb" ::: "memory");
}

void sys_dcache_invalidate(void *addr, uint32_t size) {
    uint32_t start = ((uint32_t)addr) & ~31U;
    uint32_t end   = ((uint32_t)addr) + size;
    __asm__ volatile ("dsb" ::: "memory");
    while (start < end) {
        SCB_CACHE_DCIMVAC = start;
        start += 32U;
    }
    __asm__ volatile ("dsb\nisb" ::: "memory");
}