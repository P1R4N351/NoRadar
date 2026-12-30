/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification for SoftSIM-gated RX/TX variant (synthetic dummy TLV only). */
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "softsim_gate.h"
#include "noradar_ta_anchor.h"

static const char DUMMY_TLV[] =
    "0112080910101000000010"
    "021498000000000000000001"
    "032011111111111111111111111111111111"
    "042022222222222222222222222222222222"
    "050400000000";

static int g_fails;
static void chk(bool ok, const char *msg)
{
    printf("  %-56s %s\n", msg, ok ? "ok" : "FAIL");
    if (!ok) g_fails++;
}
static bool nearf(float a, float b, float tol) { return fabsf(a - b) <= tol; }

int main(void)
{

    softsim_gate_t g = {0};
    float bm = 0.0f;
    chk(noradar_anchor_tap_m(&g, 24, 4, 4.8794f, &bm) == -EACCES, "unarmed gate rejects anchor");
    chk(softsim_gate_load_hex(&g, DUMMY_TLV, sizeof(DUMMY_TLV) - 1U) == 0, "valid dummy TLV arms gate");
    chk(noradar_anchor_tap_m(&g, 24, 4, 4.8794f, &bm) == 0, "NoAperture tap anchored");
    chk(nearf(bm, 1873.70f + 4.0f * 4.8794f, 0.2f), "bistatic range matches L + tap*dR");
    softsim_gate_clear(&g);
    chk(noradar_anchor_tap_m(&g, 24, 4, 4.8794f, &bm) == -EACCES, "clear disarms gate");
    printf("NoRadar_TX_VARIANT_TEST fails=%d\n", g_fails);
    return g_fails ? 1 : 0;
}
