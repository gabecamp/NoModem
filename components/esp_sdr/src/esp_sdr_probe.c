/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Receive-only experiments on undocumented baseband blocks: the dump engine's source selector and the
 * power / correlation estimator. Register meanings are inferred from Espressif's libphy.a. */

#include <errno.h>

#include "esp_sdr_priv.h"

#include <esp_sdr/esp_sdr_probe.h>

#define EST_MODE_REG   0x60006140U
#define EST_CTRL_REG   0x60006144U
#define EST_CTRL_LEN   GENMASK(16, 2)
#define EST_CTRL_START BIT(1)
#define EST_CTRL_EN    BIT(0)
#define EST_RESULT_REG 0x60006148U
#define EST_STATUS_REG 0x60006174U
#define EST_DONE       BIT(16)
#define EST_TIMEOUT_US 5000U
#define NCO_REG        0x60006040U
#define NCO_STEP       GENMASK(9, 0)

int esp_sdr_probe_tap(uint32_t config, enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst)
{
	esp_sdr_dump_config = config;
	int ret = esp_sdr_rx_capture_at(rate, count, burst, 0, 0, NULL);
	esp_sdr_dump_config = DUMP_CONFIG_IQ;
	return ret;
}

int esp_sdr_probe_est(uint32_t len, int step, struct esp_sdr_probe_est *out)
{
	uint32_t nco, start;
	int ret = 0;

	if (len == 0U || len > 0x7fffU || step < -512 || step > 511) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	/* Only the step field: the tone's enable bit (18) stays clear, so nothing is keyed. */
	nco = REG_READ(NCO_REG);
	REG_WRITE(NCO_REG, (nco & ~NCO_STEP) | ((uint32_t)step & NCO_STEP));
	REG_WRITE(EST_MODE_REG, (REG_READ(EST_MODE_REG) & 0xf3ffffffU) | BIT(26));
	REG_WRITE(EST_CTRL_REG, (REG_READ(EST_CTRL_REG) & 0xffe60000U) | BIT(20) | FIELD_PREP(EST_CTRL_LEN, len) |
				EST_CTRL_EN);
	sdr_busy_wait_us(1);
	start = sdr_cycles32();
	REG_WRITE(EST_CTRL_REG, REG_READ(EST_CTRL_REG) | EST_CTRL_START);
	while ((REG_READ(EST_STATUS_REG) & EST_DONE) == 0U) {
		if (sdr_cycles_to_us(sdr_cycles32() - start) > EST_TIMEOUT_US) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	out->cycles = sdr_cycles32() - start;
	for (unsigned int j = 0; j < ESP_SDR_PROBE_EST_REGS; j++) {
		out->reg[j] = (int32_t)REG_READ(EST_RESULT_REG + 4U * j);
	}
	REG_WRITE(EST_CTRL_REG, REG_READ(EST_CTRL_REG) & ~(EST_CTRL_START | EST_CTRL_EN));
	REG_WRITE(NCO_REG, nco);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}
