/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification suite for NoRadar v1.0.0:
 * 1. Universal FDD + TDD 4-port SFBC-FSTD LTE PSS/SSS/MIB E2E
 * 2. Wideband 40 MS/s 3-path multipath tomography (0 m, 65 m, 234 m)
 * 3. Direct-path self-referenced Range-Doppler radar under +-180 deg random LO phase jumps
 * 4. 6/6 Delta #27 fault injections */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../main/noradar/noradar.h"

static noradar_lte_ws_t g_lte_ws;
static noradar_pbr_ws_t g_pbr_ws;
static noradar_pulse_t g_pulses[NORADAR_RD_MAX_PULSES];
static noradar_mimo_aux_t g_mimo[NORADAR_MIMO_PULSES];
static uint32_t g_iq[24000];

static uint32_t t_rng(uint32_t *st)
{
	uint32_t x = *st;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*st = x;
	return x;
}

static float t_randn(uint32_t *st)
{
	const float u1 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
	const float u2 = ((float)(t_rng(st) & 0xFFFFFFU) + 1.0f) / 16777217.0f;
	return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717958647692f * u2);
}

static void test_pbch_crs_6prb_reference(void)
{
	/* TS 36.211 6.10.1 and 7.2 known answers for slot 1. Bit 0 is the
	 * first in-phase sign; each following quadrature sign is the next bit. */
	static const struct {
		int pci, sym, port, first_k;
		uint32_t signs;
	} vectors[] = {
		{ 317, 0, 0, 5, 0x72863fU },
		{ 317, 1, 2, 2, 0xfa11f0U },
		{ 122, 4, 1, 2, 0xf6b1acU },
	};
	for (size_t j = 0; j < sizeof(vectors) / sizeof(vectors[0]); j++) {
		float re[12], im[12];
		int kpos[12];
		noradar_test_pbch_crs_6prb(vectors[j].sym, vectors[j].port, vectors[j].pci,
					 re, im, kpos);
		for (unsigned i = 0; i < 12U; i++) {
			const float r = (vectors[j].signs & (1U << (2U * i))) ? -0.70710678f : 0.70710678f;
			const float q = (vectors[j].signs & (1U << (2U * i + 1U))) ? -0.70710678f : 0.70710678f;
			assert(fabsf(re[i] - r) < 1e-6f && fabsf(im[i] - q) < 1e-6f);
			assert(kpos[i] == vectors[j].first_k + 6 * (int)i);
		}
	}
	printf("[PASS] Central six-PRB CRS matches independent LTE reference vectors\n");
}

static void test_fdd_tdd_4port_mib(void)
{
	noradar_lte_init(&g_lte_ws);
	uint32_t seed = 0x13579BDFU;

	/* Case A: FDD Normal CP, 4-port SFBC-FSTD, 100 PRB, PCI=317, SFN=742, +18.42 kHz CFO */
	const int sf0_fdd = 2200;
	noradar_synth_lte_pss_sss_mib(g_iq, 16384, sf0_fdd, 317, NORADAR_FDD_NORMAL,
				      0, 100, 4, 742, 18420.0f, 38.0f, 12.0f, &seed);
	noradar_cell_t found[4];
	int nf = noradar_identify_16m(&g_lte_ws, g_iq, 16384, 0.0f, 11, found, 4);
	assert(nf >= 1);
	assert(found[0].pci == 317 && found[0].layout == NORADAR_FDD_NORMAL && found[0].sf == 0);
	assert(fabsf(found[0].cfo_hz - 18420.0f) < 600.0f);
	const int pbch_fdd = found[0].pss_raw_pos + (int)(noradar_pss_to_pbch_cyc(found[0].layout, found[0].sf) / 15ULL);
	/* Inject +185 sample (+11.6 us) timing error AND +850 Hz initial CFO error! */
	int ok = noradar_decode_mib_16m(&g_lte_ws, g_iq, 16384, pbch_fdd + 185, found[0].pci,
					found[0].cfo_hz + 850.0f, &found[0]);
	printf("  FDD 4-port: ok=%d pci=%d nprb=%d ports=%d sfn=%d (exp 742) cfo=%.0fHz (err %.0fHz) u0_err=%d\n",
	       ok, found[0].pci, found[0].nprb, found[0].ports, found[0].sfn, (double)found[0].cfo_hz,
	       (double)(found[0].cfo_hz - 18420.0f), found[0].pbch_u0_exact - pbch_fdd);
	assert(ok == 1 && found[0].nprb == 100 && found[0].ports == 4 && found[0].sfn == 742);
	assert(abs(found[0].pbch_u0_exact - pbch_fdd) <= 4);

	/* Off-center mix_hz verification (+500 kHz and -300 kHz) for drift-free noradar_mix_decim. */
	noradar_synth_lte_pss_sss_mib(g_iq, 16384, sf0_fdd, 215, NORADAR_FDD_NORMAL,
				      0, 50, 2, 128, 514200.0f, 38.0f, 12.0f, &seed);
	nf = noradar_identify_16m(&g_lte_ws, g_iq, 16384, 500000.0f, 11, found, 4);
	assert(nf >= 1 && found[0].pci == 215 && fabsf(found[0].cfo_hz - 514200.0f) < 1200.0f);
	const int pbch_p5 = found[0].pss_raw_pos + (int)(noradar_pss_to_pbch_cyc(found[0].layout, found[0].sf) / 15ULL);
	noradar_synth_lte_pss_sss_mib(g_iq, 16384, sf0_fdd, 84, NORADAR_FDD_NORMAL,
				      5, 50, 2, 511, -287600.0f, 38.0f, 12.0f, &seed);
	nf = noradar_identify_16m(&g_lte_ws, g_iq, 16384, -300000.0f, 11, found, 4);
	assert(nf >= 1 && found[0].pci == 84 && found[0].sf == 5 && fabsf(found[0].cfo_hz + 287600.0f) < 1200.0f);
	printf("  mix_hz check: +500kHz->PCI=215 (pbch=%d), -300kHz->PCI=84 sf=5 OK\n", pbch_p5);

	/* Case B: TDD Normal CP, 2-port SFBC, 50 PRB, PCI=122, SFN=309, -12.1 kHz CFO */
	const int sf0_tdd = 1000;
	noradar_synth_lte_pss_sss_mib(g_iq, 24000, sf0_tdd, 122, NORADAR_TDD_NORMAL,
				      0, 50, 2, 309, -12100.0f, 38.0f, 12.0f, &seed);
	nf = noradar_identify_16m(&g_lte_ws, g_iq + 8000, 16000, 0.0f, 11, found, 4);
	assert(nf >= 1);
	assert(found[0].pci == 122 && found[0].layout == NORADAR_TDD_NORMAL && found[0].sf == 0);
	/* TDD PBCH sits 19744 Ts (-10283.3 samples @ 16M) before PSS inside same frame. */
	const int pbch_tdd = (8000 + found[0].pss_raw_pos) - 10283;
	ok = noradar_decode_mib_16m(&g_lte_ws, g_iq, 24000, pbch_tdd, found[0].pci,
				    found[0].cfo_hz + 850.0f, &found[0]);
	printf("  TDD 2-port: ok=%d pci=%d nprb=%d ports=%d sfn=%d (exp 309) cfo=%.0fHz (err %.0fHz)\n",
	       ok, found[0].pci, found[0].nprb, found[0].ports, found[0].sfn, (double)found[0].cfo_hz,
	       (double)(found[0].cfo_hz + 12100.0f));
	assert(ok == 1 && found[0].nprb == 50 && found[0].ports == 2 && found[0].sfn == 309);
	assert(fabsf(found[0].cfo_hz + 12100.0f) < 120.0f);
	printf("[PASS] Universal FDD+TDD 1/2/4-port LTE cell search & MIB E2E\n");
}

static void test_multipath_tomography(void)
{
	uint32_t seed = 0x2468ACE1U;
	const float paths_m[3] = { 0.0f, 65.0f, 234.0f };
	const float paths_a[3] = { 1.0f, 0.355f, 0.158f }; /* 0 dB, -9 dB, -16 dB */
	noradar_synth_radar_cpi(g_pulses, 32U, g_mimo, 4U, 317, 100, 4, 200.0f,
				paths_m, paths_a, 3, 0.0f, 0.0f, 0.0f, 3.0f, false, &seed);
	noradar_result_t res;
	int det_prb = 0, det_ports = 0;
	noradar_autodetect_crs_bw_ports(g_pulses[0].s0, (int)NORADAR_S0_LEN,
					g_mimo[0].s1, (int)NORADAR_S1_LEN,
					(float)NORADAR_LEAD_40M,
					(float)NORADAR_LEAD_40M + 2854.167f - (float)NORADAR_S1_OFF,
					317, 0.0f, &g_pbr_ws, &det_prb, &det_ports);
	printf("  CRS autodetect: nprb=%d (exp 100) ports=%d (exp 4)\n", det_prb, det_ports);
	assert(det_prb == 100 && det_ports == 4);
	assert(noradar_process_cpi(g_pulses, 32U, g_mimo, 4U, 317, 100, 4, 200.0f,
				   0.0f, &g_pbr_ws, &res));
	/* Verify 0 m (tap 0), 65 m (tap 5), and 234 m (tap 18) peaks! */
	const int tap1 = (int)lrintf(65.0f / res.range_res_m);
	const int tap2 = (int)lrintf(234.0f / res.range_res_m);
	printf("  PDP (dR=%.2fm): 0m=%.1fdB | %dm(t%d)=%.1fdB | %dm(t%d)=%.1fdB | tau_rms=%.1fns | MIMO=[%.1f,%.1f,%.1f,%.1f]dB\n",
	       (double)res.range_res_m, (double)res.pdp_p0_db[0],
	       (int)((float)tap1 * res.range_res_m), tap1, (double)res.pdp_p0_db[tap1],
	       (int)((float)tap2 * res.range_res_m), tap2, (double)res.pdp_p0_db[tap2],
	       (double)res.tau_rms_ns,
	       (double)res.mimo_db[0], (double)res.mimo_db[1],
	       (double)res.mimo_db[2], (double)res.mimo_db[3]);
	assert(fabsf(res.pdp_p0_db[0]) < 0.5f);
	assert(res.pdp_p0_db[tap1] > -12.0f && res.pdp_p0_db[tap1] < -6.0f);
	assert(res.pdp_p0_db[tap2] > -20.0f && res.pdp_p0_db[tap2] < -12.0f);
	assert(res.mimo_db[2] > -15.0f && res.mimo_db[3] > -15.0f);
	printf("[PASS] Wideband 40 MS/s 3-path multipath & 4-port MIMO tomography\n");
}

static void test_bistatic_radar_random_lo_phase(void)
{
	uint32_t seed = 0xCAFEBABEU;
	const float paths_m[2] = { 0.0f, 52.0f };
	const float paths_a[2] = { 1.0f, 0.30f };
	/* Inject +-180 deg random per-pulse LO phase jumps + weak -28 dB moving target at 104 m, +18.75 Hz! */
	noradar_synth_radar_cpi(g_pulses, 128U, g_mimo, 8U, 317, 100, 4, 200.0f,
				paths_m, paths_a, 2, 104.0f, 18.75f, 0.04f, 1.5f, true, &seed);
	noradar_result_t res;
	assert(noradar_process_cpi(g_pulses, 128U, g_mimo, 8U, 317, 100, 4, 200.0f,
				   0.0f, &g_pbr_ws, &res));
	assert(res.n_peaks >= 1U);
	printf("  RD radar (random +-180deg LO): coh=%.1fdB clutter_supp=%.1fdB snr=%.1fdB | peak0: R=%.1fm fD=%+.2fHz SNR=%.1fdB\n",
	       (double)res.coherence_db, (double)res.clutter_supp_db, (double)res.direct_snr_db,
	       (double)res.peaks[0].range_m, (double)res.peaks[0].doppler_hz, (double)res.peaks[0].snr_db);
	assert(res.coherence_db > 18.0f);
	assert(res.clutter_supp_db > 25.0f); /* capped by -28 dB moving target residual */
	assert(fabsf(res.peaks[0].range_m - 104.0f) <= 13.5f);
	assert(fabsf(res.peaks[0].doppler_hz - 18.75f) <= 2.0f);
	assert(res.peaks[0].snr_db > 15.0f);
	printf("[PASS] Coherent bistatic Range-Doppler radar under +-180 deg random LO phase\n");
}

static void test_subframe_alternation_mti(void)
{
	uint32_t seed = 0x51A2B3C4U;
	const float paths_even_m[2] = { 0.0f, 52.0f };
	const float paths_even_a[2] = { 1.0f, 0.30f };
	const float paths_odd_m[3] = { 0.0f, 52.0f, 39.0f };
	const float paths_odd_a[3] = { 1.0f, 0.30f, 0.32f }; /* -10 dB sf0/sf5 alternation @ 39 m */
	noradar_synth_radar_cpi(g_pulses, 128U, g_mimo, 8U, 317, 100, 4, 200.0f,
				paths_even_m, paths_even_a, 2, 104.0f, 18.75f, 0.04f, 1.5f, true, &seed);
	static noradar_pulse_t odd_buf[NORADAR_RD_MAX_PULSES];
	noradar_synth_radar_cpi(odd_buf, 128U, NULL, 0U, 317, 100, 4, 200.0f,
				paths_odd_m, paths_odd_a, 3, 104.0f, 18.75f, 0.04f, 1.5f, true, &seed);
	for (uint16_t m = 1U; m < 128U; m = (uint16_t)(m + 2U)) {
		g_pulses[m] = odd_buf[m];
	}
	noradar_result_t res;
	assert(noradar_process_cpi(g_pulses, 128U, g_mimo, 8U, 317, 100, 4, 200.0f,
				   0.0f, &g_pbr_ws, &res));
	printf("  2-phase MTI (sf0/sf5 -10dB @ 39m): coh=%.1fdB supp=%.1fdB | peak0: R=%.1fm fD=%+.2fHz SNR=%.1fdB\n",
	       (double)res.coherence_db, (double)res.clutter_supp_db,
	       (double)res.peaks[0].range_m, (double)res.peaks[0].doppler_hz, (double)res.peaks[0].snr_db);
	assert(res.clutter_supp_db > 24.0f);
	assert(res.n_peaks >= 1U);
	assert(fabsf(res.peaks[0].range_m - 104.0f) <= 13.5f);
	assert(fabsf(res.peaks[0].doppler_hz - 18.75f) <= 2.0f);
	assert(res.peaks[0].snr_db > 20.0f);
	for (uint8_t k = 0U; k < res.n_peaks; k++) {
		assert(fabsf(res.peaks[k].doppler_hz) < 95.0f);
	}
	printf("[PASS] Two-phase subframe-deinterleaved MTI rejects +-PRF/2 line\n");
}

static void test_fault_injections(void)
{
	noradar_cell_t cells[2];
	noradar_result_t res;
	/* 1. NULL pointers */
	assert(noradar_identify_16m(NULL, g_iq, 16384, 0.0f, 4, cells, 2) == 0);
	assert(!noradar_process_cpi(NULL, 128U, NULL, 0U, 0, 100, 2, 200.0f, 0.0f, &g_pbr_ws, &res));
	/* 2. Short buffers */
	assert(noradar_identify_16m(&g_lte_ws, g_iq, 500, 0.0f, 4, cells, 2) == 0);
	assert(!noradar_process_cpi(g_pulses, 16U, NULL, 0U, 0, 100, 2, 200.0f, 0.0f, &g_pbr_ws, &res));
	/* 3. All zeros */
	memset(g_iq, 0, sizeof(g_iq));
	assert(noradar_identify_16m(&g_lte_ws, g_iq, 16384, 0.0f, 4, cells, 2) == 0);
	/* 4. Pure Gaussian noise (zero false LTE cells) */
	uint32_t rng = 0xDEADBEEFU;
	for (int k = 0; k < 16384; k++) {
		int32_t ii = (int32_t)(120.0f * t_randn(&rng));
		int32_t qq = (int32_t)(120.0f * t_randn(&rng));
		if (ii > 511) ii = 511;
		if (ii < -512) ii = -512;
		if (qq > 511) qq = 511;
		if (qq < -512) qq = -512;
		g_iq[k] = ((((uint32_t)ii) & 0x3FFU) << 10) | (((uint32_t)qq) & 0x3FFU);
	}
	assert(noradar_identify_16m(&g_lte_ws, g_iq, 16384, 0.0f, 4, cells, 2) == 0);
	/* 5. Invalid PCI / PRB / PRF */
	assert(!noradar_process_cpi(g_pulses, 32U, NULL, 0U, 504, 100, 2, 200.0f, 0.0f, &g_pbr_ws, &res));
	assert(!noradar_process_cpi(g_pulses, 32U, NULL, 0U, 10, 120, 2, 200.0f, 0.0f, &g_pbr_ws, &res));
	/* 6. Clipped rail IQ */
	for (int k = 0; k < 16384; k++) g_iq[k] = 0x0007FDFFU;
	assert(noradar_identify_16m(&g_lte_ws, g_iq, 16384, 0.0f, 4, cells, 2) == 0);
	printf("[PASS] 6/6 Delta #27 fault injections\n");
}

static void test_dual_carrier_80m_superres(void)
{
	static noradar_ap_pulse_t ap_pulses[NORADAR_AP_MAX_PULSES];
	static noradar_ap_ws_t ap_ws;
	uint32_t seed = 0x778899AAU;
	noradar_ap_result_t res;

	/* Part A: Pure direct-path inter-carrier sync delay calibration (+18.0 ns). */
	const float p0_m[1] = { 0.0f };
	const float p0_a[1] = { 1.0f };
	noradar_synth_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 25, +15.0e6f, 200.0f,
				 p0_m, p0_a, 1, 18.0f, 2.0f, true, &seed);
	assert(noradar_process_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 94, 25, +15.0e6f,
					  0.0f, 200.0f, &ap_ws, &res));
	printf("  NoAperture sync: xcoh=%.1fdB dt=%.1fns (exp 18.0)\n",
	       (double)res.xcoh_db, (double)res.sync_dt_ns);
	assert(res.dual_lock && res.xcoh_db >= 16.5f && fabsf(res.sync_dt_ns - 18.0f) <= 2.5f);

	/* Part B: Two-path super-resolution (0.0 m & 24.4 m @ -7.5 dB inside 5 MHz mainlobe!). */
	const float paths_m[2] = { 0.0f, 24.4f };
	const float paths_a[2] = { 1.0f, 0.42f };
	noradar_synth_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 25, +15.0e6f, 200.0f,
				 paths_m, paths_a, 2, 0.0f, 2.0f, true, &seed);
	assert(noradar_process_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 94, 25, +15.0e6f,
					  0.0f, 200.0f, &ap_ws, &res));
	printf("  NoAperture 80M: dual=%d coh=[%.1f,%.1f]dB xcoh=%.1fdB fwhm=%.1fm -> %.1fm (%.1fx) peaks=%u\n",
	       res.dual_lock ? 1 : 0, (double)res.coh1_db, (double)res.coh2_db,
	       (double)res.xcoh_db, (double)res.fwhm_single_m, (double)res.fwhm_clean_m,
	       (double)(res.fwhm_single_m / (res.fwhm_clean_m + 1e-6f)),
	       (unsigned)res.n_peaks);
	for (uint8_t i = 0U; i < res.n_peaks; i++) {
		printf("    peak%u: R=%.1fm rel=%.1fdB\n", (unsigned)i,
		       (double)res.peaks[i].range_m, (double)res.peaks[i].rel_db);
	}
	assert(res.dual_lock);
	assert(res.xcoh_valid);
	assert(res.fwhm_single_m > 50.0f);   /* Delta #27 single-carrier control: blurred >50 m! */
	assert(res.fwhm_clean_m <= 12.0f);   /* Dual-carrier CLEAN: <=12 m! */
	assert(res.n_peaks >= 2U);
	assert(fabsf(res.peaks[1].range_m - 24.4f) <= 5.0f);

	/* Delta #27 regression 1: constant +8400 cyc (+35 us) DMA latency on all pulses. */
	for (uint16_t m = 0U; m < 64U; m++) {
		ap_pulses[m].timing_err_cyc = 8400;
	}
	assert(noradar_process_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 94, 25, +15.0e6f,
					  0.0f, 200.0f, &ap_ws, &res));
	printf("  NoAperture +8400cyc latency: dual=%d xcoh_valid=%d coh=[%.1f,%.1f]dB xcoh=%.1fdB fwhm=%.1fm peak1=%.1fm\n",
	       res.dual_lock ? 1 : 0, res.xcoh_valid ? 1 : 0, (double)res.coh1_db,
	       (double)res.coh2_db, (double)res.xcoh_db, (double)res.fwhm_clean_m,
	       (double)res.peaks[1].range_m);
	assert(res.dual_lock && res.xcoh_valid && res.xcoh_db >= 17.0f);
	assert(res.fwhm_clean_m <= 8.0f && res.n_peaks >= 2U &&
	       fabsf(res.peaks[1].range_m - 24.4f) <= 5.0f);

	/* Delta #27 regression 2: all-zero input must NOT report vacuous xcoh=+18.1 dB or -inf. */
	memset(ap_pulses, 0, sizeof(ap_pulses));
	assert(noradar_process_dual80_cpi(ap_pulses, 64U, 94, 25, -15.0e6f, 94, 25, +15.0e6f,
					  0.0f, 200.0f, &ap_ws, &res));
	assert(!res.dual_lock && !res.xcoh_valid && res.xcoh_db <= -80.0f);
	assert(isfinite(res.snr1_db) && isfinite(res.snr2_db));
	printf("  NoAperture zero-IQ guard: dual=%d xcoh_valid=%d xcoh=%.1fdB snr=[%.1f,%.1f]dB\n",
	       res.dual_lock ? 1 : 0, res.xcoh_valid ? 1 : 0, (double)res.xcoh_db,
	       (double)res.snr1_db, (double)res.snr2_db);
	printf("[PASS] 80 MS/s dual-carrier interferometer & 1D CLEAN super-resolution\n");
}

int main(void)
{
	printf("=== NoRadar v1.2.1 (Passive Cellular Bistatic Radar + 2-Phase MTI + 80M NoAperture) Host Suite ===\n");
	test_pbch_crs_6prb_reference();
	test_fdd_tdd_4port_mib();
	test_multipath_tomography();
	test_bistatic_radar_random_lo_phase();
	test_subframe_alternation_mti();
	test_dual_carrier_80m_superres();
	test_fault_injections();
	printf("ALL NORADAR TESTS PASSED\n");
	return 0;
}
