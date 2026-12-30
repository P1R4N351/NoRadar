/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoRadar v1.3.0: opt-in SoftSIM-gated TA baseline anchor for Range-Doppler/NoAperture. */
#ifndef NORADAR_TA_ANCHOR_H_
#define NORADAR_TA_ANCHOR_H_

#include <stdint.h>
#include "softsim_gate.h"

int noradar_anchor_tap_m(const softsim_gate_t *g, uint16_t rar_ta,
			 uint32_t tap_idx, float m_per_tap, float *bistatic_m);

#endif /* NORADAR_TA_ANCHOR_H_ */
