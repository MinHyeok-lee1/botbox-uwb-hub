#include <cassert>
#include <cstdio>

#include "firmware_configuration.hpp"
#include "pdoa_output.hpp"
#include "uwb_core.h"

#if UWB_HUB_PDOA_SHADOW
extern "C" {
#include "action_research.h"
}
#include "pdoa_shadow.h"
#endif

namespace {
botbox::config::FirmwareConfigurationPayload test_config{};
uint32_t now = UINT32_MAX - 760U;
unsigned core_calls, sent;
constexpr unsigned kRingBurst = 42;
bool reject_send = true;

can_frame_t frame(uint32_t id) {
  can_frame_t out{};
  out.id = id;
  out.length = 8;
  out.rx_tick = now;
  return out;
}

void calibration(uint16_t generation, uint8_t boot) {
  can_frame_t cal = frame(0x234);
  cal.data[0] = 1;
  cal.data[1] = 0x5F;
  cal.data[2] = 0x6A;  // +27.231 degrees
  cal.data[4] = static_cast<uint8_t>(generation);
  cal.data[5] = static_cast<uint8_t>(generation >> 8);
  cal.data[6] = 0x6C;  // valid, NVM, LR_SIGN=-1
  cal.data[7] = boot;
  assert(pdoa_output_on_frame(cal));
}

void observation(uint8_t sn, int16_t phase, bool cal_odd, bool valid, uint8_t reason = 0) {
  can_frame_t obs = frame(0x224);
  obs.data[0] = sn;
  obs.data[1] = (valid ? 1U : 0U) | 0x42U | (cal_odd ? 0x80U : 0U) | (reason << 2U);
  obs.data[2] = static_cast<uint8_t>(phase);
  obs.data[3] = static_cast<uint8_t>(static_cast<uint16_t>(phase) >> 8);
  obs.data[4] = 250;
  obs.data[5] = 0xD0;
  obs.data[6] = 0x07;
  obs.data[7] = 5;
  assert(pdoa_output_on_frame(obs));
  pdoa_output_poll(now);
  now += 40U;
}

#if UWB_HUB_PDOA_SHADOW
ResearchShadow reference{};
unsigned records, segments, interruptions, resumes;
void drain(ResearchIssue issue = RESEARCH_NO_ISSUE) {
  while (pdoa_shadow_tail != pdoa_shadow_head) {
    const auto &row = pdoa_shadow_records[pdoa_shadow_tail % PDOA_SHADOW_CAPACITY];
    if (row.valid) {
      assert(row.center_mdeg == 27231 && row.center_valid);
      assert(row.generation == 0x2345 || row.generation == 0x2346);
      assert(row.tick_ms == row.rx_ms - 5U);
    }
    const ActionInput evidence{row.tick_ms, static_cast<UwbDirection>(row.v3),
      static_cast<UwbDirection>(row.raw_direction), static_cast<UwbMode>(row.mode),
      row.valid, row.coherent};
    const auto expected = research_shadow_step(&reference, evidence, row.sequence,
                                                row.center_mdeg, row.center_valid, issue);
    assert(row.interrupted == expected.interrupted && row.comparing == expected.comparing);
    assert(row.segment == expected.segment && row.skipped == expected.skipped);
    assert(row.resume_count == expected.resume_count && row.resume_ms == expected.resume_ms);
    assert(row.fixed == expected.fixed.direction && row.conditional == expected.conditional.direction);
    assert(row.fixed_reason == expected.fixed.reason && row.conditional_reason == expected.conditional.reason);
    assert(row.fixed_held_ms == expected.fixed.held_ms && row.conditional_held_ms == expected.conditional.held_ms);
    records++;
    interruptions += row.interrupted;
    resumes += row.resume_count != 0U;
    if (row.comparing && row.segment > segments) segments = row.segment;
    issue = RESEARCH_NO_ISSUE;
    pdoa_shadow_tail++;
  }
}
#endif
} // namespace

namespace botbox::config {
const FirmwareConfigurationPayload &firmware_configuration() { return test_config; }
}

TickType_t xTaskGetTickCount() { return now; }

extern "C" UwbStatus __real_uwb_core_observe(UwbCore *, const UwbObservation *);
extern "C" UwbStatus __wrap_uwb_core_observe(UwbCore *core, const UwbObservation *obs) {
  ++core_calls;
  const auto status = __real_uwb_core_observe(core, obs);
  if (status == UWB_ACCEPTED) {
    const auto *v3 = uwb_core_decision(core, UWB_V3);
    std::printf("v3 %u %u %u %u %lu\n", static_cast<unsigned>(obs->sequence),
                static_cast<unsigned>(v3->direction), static_cast<unsigned>(v3->mode),
                static_cast<unsigned>(v3->origin), static_cast<unsigned long>(v3->reasons));
  }
  return status;
}

extern "C" bool can_port_send_latest(can_port_id_t port, const can_frame_t *f, uint32_t max_age) {
  assert(port == CAN_PORT_2 && f->id == 0x244U && f->length == 8 && max_age == 20U);
  if (reject_send) {
    reject_send = false;
    return false;
  }
  sent++;
  std::printf("tx %u", static_cast<unsigned>(now));
  for (unsigned i = 0; i < f->length; ++i) std::printf(" %02x", static_cast<unsigned>(f->data[i]));
  std::puts("");
  return true;
}

int main() {
  pdoa_output_init(now);
  calibration(0x2345, 1);
  observation(249, 973, true, true);
  assert(core_calls == 0 && sent == 0 && !pdoa_output_enabled());

  test_config.pdoa_follow.output_mode = botbox::config::PDOA_OUTPUT_BOTH;
  assert(pdoa_output_enabled() && !pdoa_output_suppresses_legacy());
  calibration(0x2345, 1);
  uint8_t sn = 250;
  for (unsigned i = 0; i < 26; ++i) {
    // 8-bit wire SN wrap, 32-bit clock wrap, normal movement and a single large sample.
    observation(sn++, i == 6 || (i >= 12 && i < 24) ? 3500 : 973, true, true);
  }
#if UWB_HUB_PDOA_SHADOW
  drain();
#endif
  observation(static_cast<uint8_t>(sn - 1U), 973, true, true); // duplicate
  observation(++sn, 973, true, false);
  ++sn;
  for (unsigned i = 0; i < 10; ++i) observation(sn++, 973, true, true, i == 4 ? 8U : 0U);
#if UWB_HUB_PDOA_SHADOW
  drain();
  assert(interruptions >= 2 && resumes >= 1); // clock and sequence discontinuities
#endif

  now += 300U;
  pdoa_output_poll(now); // publishes LOST without a new Core observation
  now += 21U;
  observation(sn++, 973, true, true);
#if UWB_HUB_PDOA_SHADOW
  drain();
  assert(interruptions >= 3);
  const unsigned before_off = pdoa_shadow_head;
#endif
  test_config.pdoa_follow.output_mode = botbox::config::PDOA_OUTPUT_LEGACY_ONLY;
  const auto sent_before_off = sent;
  const auto core_before_off = core_calls;
  observation(sn, 3500, true, true);
  assert(sent == sent_before_off && core_calls == core_before_off);
#if UWB_HUB_PDOA_SHADOW
  assert(pdoa_shadow_head == before_off);
#endif

  test_config.pdoa_follow.output_mode = botbox::config::PDOA_OUTPUT_PDOA_ONLY;
  assert(pdoa_output_enabled() && pdoa_output_suppresses_legacy());
  calibration(0x2346, 2);
  sn = 0;
  for (unsigned i = 0; i < 12; ++i) observation(sn++, -1600, false, true);
#if UWB_HUB_PDOA_SHADOW
  drain(RESEARCH_RESTART);
  assert(resumes >= 2 && segments >= 3);
#endif

  // Do not consume the research ring. CAN output and candidate computation
  // continue, with drop-new and no overwrite of the first queued row.
  for (unsigned i = 0; i < kRingBurst; ++i) {
    if ((i % 20U) == 0U) calibration(0x2346, 2);
    observation(sn++, -1600, false, true);
  }
  assert(core_calls == pdoa_output_pipeline_stats().obs_accepted);
  assert(pdoa_output_pipeline_stats().obs_missing == 1U);
  assert(pdoa_output_stats().refused == 1U);
#if UWB_HUB_PDOA_SHADOW
  assert(pdoa_shadow_stats.core_calls == core_calls);
  assert(pdoa_shadow_stats.publish_queued == sent);
  assert(pdoa_shadow_head - pdoa_shadow_tail == PDOA_SHADOW_CAPACITY);
  assert(pdoa_shadow_stats.records_dropped == kRingBurst - PDOA_SHADOW_CAPACITY);
  std::fprintf(stderr, "shadow: %u oracle rows, %u segments, %u interruptions, %u resumes, %u drops\n",
               records, segments, interruptions, resumes,
               static_cast<unsigned>(pdoa_shadow_stats.records_dropped));
#endif
  std::printf("calls %u sent %u\n", core_calls, sent);
}
