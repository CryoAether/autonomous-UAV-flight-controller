#ifndef SYS_CLOCK_H
#define SYS_CLOCK_H

#include <stdint.h>
#include <stdbool.h>

void sys_clock_init(void);
void sys_pit_1khz_start(void);

uint32_t sys_micros(void);
void sys_delay_us(uint32_t us);
void sys_delay_ms(uint32_t ms);

bool sys_consume_1khz_tick(uint32_t *tick_count_out);

void sys_dcache_clean(const void *addr, uint32_t size);
void sys_dcache_invalidate(void *addr, uint32_t size);

#endif 