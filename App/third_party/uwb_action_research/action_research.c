#ifdef RESEARCH_TIMING
#include "g474_timing.h"
#endif
#include "action_research.h"
#include <string.h>

static ActionDecision accept(ActionChunk *chunk, UwbDirection direction, ActionReason reason)
{
    chunk->output = direction;
    chunk->pending = UWB_UNKNOWN;
    return (ActionDecision){direction, reason, 0};
}

static bool has_competition(const ActionChunk *chunk, UwbDirection previous,
                            UwbDirection proposed, unsigned raw_count)
{
    const UwbDirection current = chunk->history[chunk->count - 1].raw;
    if ((current != previous && current != proposed) || raw_count >= 2) return false;
    const UwbDirection other = current == previous ? proposed : previous;
    bool seen_other = false;
    for (int i = (int)chunk->count - 2; i >= 0; --i) {
        const UwbDirection raw = chunk->history[i].raw;
        if (raw == other) seen_other = true;
        else if (raw != current) break;
        else if (seen_other) return true;
    }
    return false;
}

static void prune(ActionChunk *chunk, uint32_t tick)
{
    unsigned expired = 0;
    while (expired < chunk->count && tick - chunk->history[expired].tick > 240u) ++expired;
    if (expired) {
        chunk->count -= expired;
        memmove(chunk->history, chunk->history + expired, chunk->count * sizeof(ActionSample));
    }
    if (chunk->count && chunk->history[chunk->count - 1].tick == tick) --chunk->count;
}

static ActionDecision observe(ActionChunk *chunk, ActionInput input, bool conditional)
{
    const UwbDirection proposed = input.proposed;
    const uint32_t tick = input.tick;
    if (!input.valid || proposed == UWB_UNKNOWN ||
        (input.mode != UWB_FAST && input.mode != UWB_NORMAL && input.mode != UWB_ROBUST)) {
        chunk->count = 0;
        chunk->output = chunk->pending = UWB_UNKNOWN;
        return (ActionDecision){proposed, ACT_SAFETY, 0};
    }

    chunk->history[chunk->count++] = (ActionSample){tick, proposed, input.raw};
    const UwbDirection previous = chunk->output;
    if (previous == UWB_UNKNOWN || previous == proposed) return accept(chunk, proposed, ACT_SAME);
    const bool returning = proposed == UWB_CENTER;
    const bool cross = !returning && previous != UWB_CENTER;
    const unsigned required = cross ? 3u : 2u;
    const uint32_t span = cross ? 80u : 40u;
    if (input.raw == proposed && input.coherent) return accept(chunk, proposed, ACT_COHERENT);
    if (chunk->pending != proposed) {
        chunk->pending = proposed;
        chunk->pending_since = tick;
    }

    unsigned raw_count = 0, support_count = 0;
    uint32_t raw_age = 0, support_age = 0;
    for (unsigned i = chunk->count; i && chunk->history[i-1].raw == proposed; --i) {
        const ActionSample *sample = &chunk->history[i-1];
        raw_age = tick - sample->tick;
        ++raw_count;
        if (support_count + 1u == raw_count && sample->proposed == proposed) {
            ++support_count;
            support_age = raw_age;
        }
    }
    const uint32_t held_ms = tick - chunk->pending_since;
    if (raw_count >= required && raw_age >= span && (returning || raw_age > held_ms))
        return accept(chunk, proposed, ACT_RAW_CONFIRMED);
    if (support_count >= required && support_age >= span)
        return accept(chunk, proposed, ACT_CHUNK_CONFIRMED);

    bool fresh = false;
    for (unsigned i = chunk->count; i && tick - chunk->history[i-1].tick <= 80u; --i)
        fresh |= chunk->history[i-1].raw == previous;
    if (!fresh) return accept(chunk, proposed, ACT_NO_FRESH_SUPPORT);
    if (held_ms >= span) return accept(chunk, proposed, ACT_LIMIT);
    if (conditional && !has_competition(chunk, previous, proposed, raw_count))
        return accept(chunk, proposed, ACT_CONSISTENT);
    return (ActionDecision){previous, cross ? ACT_HOLD_CROSS :
        returning ? ACT_HOLD_RETURN : ACT_HOLD_DEPART, (uint16_t)held_ms};
}

ResearchComparison research_shadow_step(ResearchShadow *s, ActionInput input, uint32_t sequence,
                                        int32_t center, bool center_valid, ResearchIssue issue)
{
    ResearchComparison result = {0};
    const uint32_t elapsed = input.tick - s->tick;
    const uint32_t delta = sequence - s->sequence;
    const bool forward = s->seen && issue != RESEARCH_RESTART && input.tick >= s->tick &&
        delta && delta < UINT32_C(0x80000000);
    result.skipped = forward ? delta - 1 : 0;
    s->skipped += result.skipped;
    result.interrupted = issue != RESEARCH_NO_ISSUE || (s->seen &&
        (result.skipped || input.tick < s->tick || sequence < s->sequence || elapsed > UWB_LOST_MS ||
         center_valid != s->center_valid || (center_valid && center != s->center)));

    s->seen = true;
    s->tick = input.tick;
    s->sequence = sequence;
    s->center_valid = center_valid;
    s->center = center;
    prune(&s->fixed, input.tick);
    prune(&s->conditional, input.tick);
    if (s->fixed.count == RESEARCH_HISTORY || s->conditional.count == RESEARCH_HISTORY) {
        issue = RESEARCH_INPUT_MISSING;
        result.interrupted = true;
    }
    if (result.interrupted) {
        s->fixed = s->conditional = (ActionChunk){0};
        s->in_segment = false;
        s->recovering = true;
        s->warmup_count = 0;
        s->streak = 0;
        s->recovery_tick = input.tick;
    }
    if (s->recovering) {
        ++s->warmup_count;
        if (input.valid && issue != RESEARCH_INPUT_MISSING) {
            if (!s->streak) s->first_good = input.tick;
            if (s->streak < 3) ++s->streak;
        } else s->streak = 0;
        if (s->streak >= 3 && input.tick - s->first_good >= 60u &&
            input.mode != UWB_LOST && input.mode != UWB_RECOVERY) {
            s->recovering = false;
            result.resume_ms = input.tick - s->recovery_tick;
            result.resume_count = s->warmup_count;
        }
    }
    if (issue == RESEARCH_INPUT_MISSING) return result;
#ifdef RESEARCH_TIMING
    const uint32_t start = research_cycles();
#endif
    const ActionDecision fixed = observe(&s->fixed, input, false);
#ifdef RESEARCH_TIMING
    const uint32_t middle = research_cycles();
    research_fixed_cycles = middle - start;
#endif
#ifdef RESEARCH_TIMING
    const uint32_t conditional_start = research_cycles();
#endif
    const ActionDecision conditional = observe(&s->conditional, input, true);
#ifdef RESEARCH_TIMING
    research_conditional_cycles = research_cycles() - conditional_start;
#endif
    if (!s->recovering) {
        if (!s->in_segment) ++s->segment;
        s->in_segment = true;
        result.comparing = true;
        result.segment = s->segment;
        result.fixed = fixed;
        result.conditional = conditional;
    }
    return result;
}
