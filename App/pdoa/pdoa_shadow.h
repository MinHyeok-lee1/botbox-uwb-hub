/* Research-only bridge. Only the UWB task writes the result ring. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PDOA_SHADOW_CAPACITY 32U

typedef struct {
    uint32_t sequence, tick_ms, rx_ms;
    int32_t center_mdeg;
    int16_t raw_pdoa, sts_q;
    uint32_t v3_reason;
    uint16_t generation;
    uint16_t reason_flags;
    uint8_t v3, raw_direction, mode;
    bool valid, center_valid, coherent, interrupted, comparing;
    uint8_t fixed, conditional, fixed_reason, conditional_reason;
    uint16_t fixed_held_ms, conditional_held_ms;
    uint32_t segment, skipped, resume_ms, resume_count;
    uint32_t core_cycles, fixed_cycles, conditional_cycles, shadow_cycles;
} PdoaShadowRecord;

typedef struct {
    uint32_t core_calls, core_last, core_max;
    uint32_t shadow_last, shadow_max, fixed_max, conditional_max;
    uint32_t task_last, task_max, task_runs;
    uint32_t rx_high_water, rx_queue_dropped, rx_fifo_lost;
    uint32_t stack_free_words_min;
    uint32_t publish_late_max_ms, publish_queued;
    uint32_t tx_complete, tx_slot_to_irq_max_ms;
    uint32_t records_dropped;
} PdoaShadowStats;

/* Debugger: read slots [tail, head), using index % CAPACITY, then advance tail.
 * Leave tail unchanged to freeze a full capture. No firmware consumer. */
extern PdoaShadowRecord pdoa_shadow_records[PDOA_SHADOW_CAPACITY];
extern volatile uint32_t pdoa_shadow_head, pdoa_shadow_tail;
extern volatile PdoaShadowStats pdoa_shadow_stats;

uint32_t pdoa_shadow_cycles(void);
void pdoa_shadow_record_core(uint32_t cycles);
void pdoa_shadow_reset(void);
void pdoa_shadow_record_task(uint32_t cycles);
void pdoa_shadow_record_health(uint32_t high_water, uint32_t dropped, uint32_t fifo_lost,
                               uint32_t stack_free_words);
void pdoa_shadow_record_publish(uint32_t late_ms);
void pdoa_shadow_record_tx(uint32_t slot_to_irq_ms);

#ifdef __cplusplus
}
#endif
