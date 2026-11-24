#ifndef UWB_G474_TIMING_H
#define UWB_G474_TIMING_H
#include <stdint.h>
extern uint32_t research_core_cycles, research_fixed_cycles, research_conditional_cycles;

static inline uint32_t research_cycles(void)
{
    __asm volatile("dsb\nisb" ::: "memory");
    return *(volatile uint32_t *)0xe0001004u;
}
#endif
