/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoRadar v1.3.0: metric bistatic tap anchor (0 B .data/.bss). */
#include "noradar_ta_anchor.h"

#include <errno.h>
#include <math.h>

int noradar_anchor_tap_m(const softsim_gate_t *g, uint16_t rar_ta,
			 uint32_t tap_idx, float m_per_tap, float *bistatic_m)
{
	const int rc = softsim_gate_require_tx(g);
	if (rc != 0) return rc;
	if (!bistatic_m || rar_ta > 1282U || !isfinite(m_per_tap) || m_per_tap <= 0.0f) {
		return -EINVAL;
	}
	*bistatic_m = softsim_ta_to_range_m(rar_ta) + (float)tap_idx * m_per_tap;
	return 0;
}
