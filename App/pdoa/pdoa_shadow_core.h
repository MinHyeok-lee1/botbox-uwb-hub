#pragma once

#include "pdoa_shadow.h"
#include "uwb_core.h"

#ifdef __cplusplus
extern "C" {
#endif

void pdoa_shadow_observe(const UwbCore *core, const UwbObservation *obs,
                         uint16_t generation, uint32_t rx_ms, uint32_t core_cycles);

#ifdef __cplusplus
}
#endif
