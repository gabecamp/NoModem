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

/** As esp_sdr_probe_est() with the tone generator running as the correlator's reference: reg[0..3] are the products.
 *  Lab builds only (idf.py -D SDR_PROBE_LAB=1), 2320..2450 MHz, else -ENOTSUP / -EPERM; -EBUSY: transmitter not off. */
int esp_sdr_probe_corr(uint32_t len, int step, struct esp_sdr_probe_est *out);

struct esp_sdr_probe_hop {
	uint32_t entry[2];	/* the table's cap word and PLL word */
	uint32_t pll;		/* the PLL word read back from the synthesiser */
	uint32_t now;		/* the entry the hardware reports */
	uint32_t cycles;	/* trigger to idle (not to PLL lock) */
};
/** Retune the receiver from the hardware hop table, 2400..2484 MHz. 0, -EINVAL, -EAGAIN, -ETIMEDOUT, -EIO. */
int esp_sdr_probe_hop(uint32_t mhz, struct esp_sdr_probe_hop *out);
/** Put @p mhz, the frequency now tuned (2320 MHz up), in table slot 0..84: a hop to 2400 + slot then goes there. 0: undo. */
int esp_sdr_probe_hop_load(uint32_t slot, uint32_t mhz);
/** A 16 MS/s burst with a hop started @p delay_us into it, at about sample *@p hop_sample. */
int esp_sdr_probe_hop_capture(uint32_t mhz, uint32_t delay_us, size_t count, struct esp_sdr_rx_burst *burst,
			      uint32_t *hop_sample);
/** During later esp_sdr_probe_trig() calls, change the forced receive gain to index @p gain (82 at most) @p after_us into the
 *  wait: the receiver's own noise then steps like a burst, at any frequency. Needs a fixed gain. -1: off. */
void esp_sdr_probe_trig_step(int gain, uint32_t after_us);
/** A 16 MS/s capture that waits up to @p wait_us (20000 at most) for hardware trigger @p source 1..7 (librftest's adctrig).
 *  @p config: the byte-lane selectors, as esp_sdr_probe_tap(); 0x0c2040 is I/Q.
 *  @p ring: bit 17 of the control word; @p pos: the engine's position register. 0 or -ETIMEDOUT if nothing fired. */
int esp_sdr_probe_trig(uint32_t config, uint32_t source, uint32_t delay, bool ring, size_t count, uint32_t wait_us,
		       struct esp_sdr_rx_burst *burst, uint32_t *waited_us, uint32_t *pos);

#endif
