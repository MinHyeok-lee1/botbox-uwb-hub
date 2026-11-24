#include "pdoa_shadow_core.h"

#include "action_research.h"
#include "uwb_internal.h"

#if defined(__arm__) || defined(__thumb__)
#include "g474_timing.h"
#endif

PdoaShadowRecord pdoa_shadow_records[PDOA_SHADOW_CAPACITY];
volatile uint32_t pdoa_shadow_head, pdoa_shadow_tail;
volatile PdoaShadowStats pdoa_shadow_stats = {.stack_free_words_min = UINT32_MAX};
uint32_t research_fixed_cycles, research_conditional_cycles;

static ResearchShadow shadow;
static bool pending_restart, coherent_change;

void __real_uwb_v1_step(UwbCore *core, UwbStep *step);

void __wrap_uwb_v1_step(UwbCore *core, UwbStep *step)
{
    __real_uwb_v1_step(core, step);
    coherent_change = step->coherent_change;
}

uint32_t pdoa_shadow_cycles(void)
{
#if defined(__arm__) || defined(__thumb__)
    return research_cycles();
#else
    return 0U;
#endif
}

static void update_max(volatile uint32_t *maximum, uint32_t sample)
{
    if (sample > *maximum) *maximum = sample;
}

void pdoa_shadow_record_core(uint32_t cycles)
{
    pdoa_shadow_stats.core_calls++;
    pdoa_shadow_stats.core_last = cycles;
    update_max(&pdoa_shadow_stats.core_max, cycles);
}

void pdoa_shadow_reset(void)
{
    pending_restart = shadow.seen;
}

void pdoa_shadow_observe(const UwbCore *core, const UwbObservation *obs,
                         uint16_t generation, uint32_t rx_ms, uint32_t core_cycles)
{
    const uint32_t start = pdoa_shadow_cycles();
    const UwbDecision *v3 = uwb_core_decision(core, UWB_V3);
    const UwbDecision *raw = uwb_core_decision(core, UWB_RAW);
    const bool valid = obs->center_valid && obs->pdoa_valid &&
        obs->sts_q > core->config.quality_floor && !(obs->reason_flags & UWB_RF_HARD_MASK);
    const ActionInput evidence = {obs->tick_ms, v3->direction,
        valid && !(obs->reason_flags & UWB_RF_ADC_WARNING) ? raw->direction : UWB_UNKNOWN,
        v3->mode, valid, coherent_change};

    research_fixed_cycles = research_conditional_cycles = 0U;
    const ResearchComparison result = research_shadow_step(
        &shadow, evidence, obs->sequence, obs->center_mdeg, obs->center_valid,
        pending_restart ? RESEARCH_RESTART : RESEARCH_NO_ISSUE);
    pending_restart = false;

    const uint32_t head = pdoa_shadow_head;
    update_max(&pdoa_shadow_stats.fixed_max, research_fixed_cycles);
    update_max(&pdoa_shadow_stats.conditional_max, research_conditional_cycles);
    if (head - pdoa_shadow_tail >= PDOA_SHADOW_CAPACITY) {
        pdoa_shadow_stats.records_dropped++;
    } else {
        PdoaShadowRecord *record = &pdoa_shadow_records[head % PDOA_SHADOW_CAPACITY];
        *record = (PdoaShadowRecord){
            .sequence = obs->sequence, .tick_ms = obs->tick_ms, .rx_ms = rx_ms,
            .center_mdeg = obs->center_mdeg, .generation = generation,
            .raw_pdoa = obs->raw_pdoa, .sts_q = obs->sts_q, .reason_flags = obs->reason_flags,
            .v3 = v3->direction, .v3_reason = v3->reasons, .raw_direction = evidence.raw,
            .mode = evidence.mode, .valid = valid, .center_valid = obs->center_valid,
            .coherent = evidence.coherent, .interrupted = result.interrupted, .comparing = result.comparing,
            .fixed = result.fixed.direction, .conditional = result.conditional.direction,
            .fixed_reason = result.fixed.reason, .conditional_reason = result.conditional.reason,
            .fixed_held_ms = result.fixed.held_ms, .conditional_held_ms = result.conditional.held_ms,
            .segment = result.segment, .skipped = result.skipped,
            .resume_ms = result.resume_ms, .resume_count = result.resume_count,
            .core_cycles = core_cycles, .fixed_cycles = research_fixed_cycles,
            .conditional_cycles = research_conditional_cycles,
        };
        record->shadow_cycles = pdoa_shadow_cycles() - start;
#if defined(__arm__) || defined(__thumb__)
        __asm volatile("dmb" ::: "memory");
#endif
        pdoa_shadow_head = head + 1U;
    }
    const uint32_t elapsed = pdoa_shadow_cycles() - start;
    pdoa_shadow_stats.shadow_last = elapsed;
    update_max(&pdoa_shadow_stats.shadow_max, elapsed);
}

void pdoa_shadow_record_task(uint32_t cycles)
{
    pdoa_shadow_stats.task_runs++;
    pdoa_shadow_stats.task_last = cycles;
    update_max(&pdoa_shadow_stats.task_max, cycles);
}

void pdoa_shadow_record_health(uint32_t high_water, uint32_t dropped, uint32_t fifo_lost,
                               uint32_t stack_free_words)
{
    pdoa_shadow_stats.rx_high_water = high_water;
    pdoa_shadow_stats.rx_queue_dropped = dropped;
    pdoa_shadow_stats.rx_fifo_lost = fifo_lost;
    if (stack_free_words < pdoa_shadow_stats.stack_free_words_min) {
        pdoa_shadow_stats.stack_free_words_min = stack_free_words;
    }
}

void pdoa_shadow_record_publish(uint32_t late_ms)
{
    pdoa_shadow_stats.publish_queued++;
    update_max(&pdoa_shadow_stats.publish_late_max_ms, late_ms);
}

void pdoa_shadow_record_tx(uint32_t slot_to_irq_ms)
{
    pdoa_shadow_stats.tx_complete++;
    update_max(&pdoa_shadow_stats.tx_slot_to_irq_max_ms, slot_to_irq_ms);
}
