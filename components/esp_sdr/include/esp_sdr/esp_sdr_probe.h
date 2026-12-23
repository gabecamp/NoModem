/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Receive-only experiments (esp_sdr_probe.c). */
#ifndef ESP_SDR_ESP_SDR_PROBE_H_
#define ESP_SDR_ESP_SDR_PROBE_H_

#include <esp_sdr/esp_sdr_rx.h>

/** A burst with the dump engine's four 6-bit byte-lane selectors set to @p config. As esp_sdr_rx_capture_at(). */
int esp_sdr_probe_tap(uint32_t config, enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst);

#define ESP_SDR_PROBE_EST_REGS 10U
struct esp_sdr_probe_est {
	int32_t reg[ESP_SDR_PROBE_EST_REGS];	/* 0x60006148 .. 0x6000616c */
	uint32_t cycles;			/* start to done */
};
/** One run of the hardware estimator over @p len samples, tone step -512..511. 0, -EINVAL, -EAGAIN, -ETIMEDOUT. */
int esp_sdr_probe_est(uint32_t len, int step, struct esp_sdr_probe_est *out);

#endif
