/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Standalone NoRadar v1.0.0 ESP32-S3 application (receive-only, no_tx.cmake verified). */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdr_os.h"

#include "noradar.h"

#if defined(SDR_ENABLE_TX) && SDR_ENABLE_TX
#include <errno.h>
#include <esp_sdr/esp_sdr_tx.h>
#include "softsim_gate.h"
#include "noradar_ta_anchor.h"

static int sdr_tx_set_gain_gated(const softsim_gate_t *gate, int gain) __attribute__((used));
static int sdr_tx_set_gain_gated(const softsim_gate_t *gate, int gain)
{
    const int rc = softsim_gate_require_tx(gate);
    if (rc != 0) return rc;
    return esp_sdr_tx_set_gain(gain);
}

static void sdr_tx_banner(void)
{
    softsim_gate_t gate = {0};
    const int rc = sdr_tx_set_gain_gated(&gate, 0);
    printf("[SDR-TX] SoftSIM-gated RX/TX variant enabled (unarmed rc=%d; load 130-hex TLV to arm)\n", rc);
}
#endif

void app_main(void)
{
#if defined(SDR_ENABLE_TX) && SDR_ENABLE_TX
    sdr_tx_banner();
#endif

	sdr_os_init();
	printf("[NORADAR] v1.0.0 standalone receive-only passive cellular radar ready\n");
	if (esp_sdr_init() != 0) {
		printf("[NORADAR] esp_sdr_init failed\n");
		return;
	}
	noradar_lte_ws_t *lws = (noradar_lte_ws_t *)heap_caps_malloc(
		sizeof(*lws), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!lws) lws = (noradar_lte_ws_t *)heap_caps_malloc(sizeof(*lws), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if (lws) {
		noradar_lte_init(lws);
		(void)esp_sdr_set_freq(2132u);
		struct esp_sdr_rx_burst burst = { 0 };
		if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, 16380u, &burst, 0u, 0u, NULL) == 0) {
			noradar_cell_t cells[2];
			int n = noradar_identify_16m(lws, burst.words, (int)burst.count, 0.0f, 11, cells, 2);
			printf("[NORADAR] probe 2132 MHz: %d cells\n", n);
		}
		heap_caps_free(lws);
	}
	for (int i = 0; i < 60; i++) vTaskDelay(pdMS_TO_TICKS(1000));
}
