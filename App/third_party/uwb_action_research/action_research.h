#ifndef UWB_ACTION_RESEARCH_H
#define UWB_ACTION_RESEARCH_H

#include "uwb_core.h"

/* At 25 Hz the inclusive 240 ms history contains at most seven entries.
 * Extra entries accommodate short bursts. Overflow excludes that observation
 * and restarts acquisition; observations are never silently discarded. */
#define RESEARCH_HISTORY 16u

typedef enum {
    ACT_NONE, ACT_SAFETY, ACT_SAME, ACT_COHERENT, ACT_RAW_CONFIRMED, ACT_CHUNK_CONFIRMED,
    ACT_NO_FRESH_SUPPORT, ACT_LIMIT, ACT_CONSISTENT, ACT_HOLD_CROSS, ACT_HOLD_DEPART, ACT_HOLD_RETURN
} ActionReason;

typedef struct {
    uint32_t tick;
    UwbDirection proposed, raw;
    UwbMode mode;
    bool valid, coherent;
} ActionInput;

typedef struct {
    UwbDirection direction;
    ActionReason reason;
    uint16_t held_ms;
} ActionDecision;

typedef struct {
    uint32_t tick;
    uint8_t proposed, raw;
} ActionSample;

typedef struct {
    ActionSample history[RESEARCH_HISTORY];
    uint32_t pending_since;
    uint8_t count;
    UwbDirection output, pending;
} ActionChunk;

typedef struct {
    ActionChunk fixed, conditional;
    uint32_t tick, sequence, recovery_tick, first_good;
    int32_t center;
    uint32_t segment, skipped, warmup_count;
    uint8_t streak;
    bool seen, center_valid, recovering, in_segment;
} ResearchShadow;

typedef enum {
    RESEARCH_NO_ISSUE, RESEARCH_INPUT_MISSING, RESEARCH_RESTART
} ResearchIssue;

typedef struct {
    ActionDecision fixed, conditional;
    uint32_t skipped, segment, resume_ms, resume_count;
    bool interrupted, comparing;
} ResearchComparison;

ResearchComparison research_shadow_step(ResearchShadow *shadow, ActionInput input, uint32_t sequence,
                                        int32_t center, bool center_valid, ResearchIssue issue);

/* Single-threaded research adapter. v1 evidence is captured by GNU ld --wrap.
 * Pass device tick/sequence as uint32, host arrival as an extended 64-bit clock.
 * An absent distance is represented by an invalid pair; a missing paired record
 * is a separate input issue. Feed range after the current D, as in PF13. */
typedef struct {
    UwbCore v3;
    ResearchShadow shadow;
} ResearchCore;

bool research_init(ResearchCore *research);
UwbStatus research_observe(ResearchCore *research, const UwbObservation *obs, ResearchIssue issue,
                           ActionInput *evidence, ResearchComparison *result);

#endif
