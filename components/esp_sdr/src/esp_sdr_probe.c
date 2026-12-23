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
#define NCO_ATT        GENMASK(17, 10)
#define NCO_EN         BIT(18)
#define TONE_DAC_REG   0x60006000U
#define TONE_MUX_REG   0x600061e4U

extern int rom_pbus_rd(int block, int reg);

int esp_sdr_probe_tap(uint32_t config, enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst)
{
	esp_sdr_dump_config = config;
	int ret = esp_sdr_rx_capture_at(rate, count, burst, 0, 0, NULL);
	esp_sdr_dump_config = DUMP_CONFIG_IQ;
	return ret;
}

/* The estimator multiplies by the tone generator (NCO). Only its enable bit is set, for one run; the switches that feed
 * the tone to the DAC (0x60006000 bit 26, 0x600061e4 bit 10) and the transmitter's power are left off. */
static int est_run(uint32_t len, int step, bool tone, struct esp_sdr_probe_est *out)
{
	uint32_t nco, start;
	int ret = 0;

	if (len == 0U || len > 0x7fffU || step < -512 || step > 511) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	nco = REG_READ(NCO_REG);
	if (tone) {
		if (esp_sdr_freq_mhz < 2320U || esp_sdr_freq_mhz > 2450U) ret = -EPERM;
		else if (rom_pbus_rd(4, 1) != 0 || rom_pbus_rd(5, 1) != 0 || (REG_READ(TONE_DAC_REG) & BIT(26)) == 0U ||
			 (REG_READ(TONE_MUX_REG) & BIT(10)) != 0U) ret = -EBUSY;
		if (ret != 0) {
			sdr_mutex_unlock(&esp_sdr_lock);
			return ret;
		}
	}
	REG_WRITE(NCO_REG, (nco & ~(NCO_STEP | NCO_ATT | NCO_EN)) | ((uint32_t)step & NCO_STEP) | (tone ? NCO_EN : 0U));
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

int esp_sdr_probe_est(uint32_t len, int step, struct esp_sdr_probe_est *out)
{
	return est_run(len, step, false, out);
}

int esp_sdr_probe_corr(uint32_t len, int step, struct esp_sdr_probe_est *out)
{
#ifdef SDR_PROBE_LAB
	return est_run(len, step, true, out);
#else
	return -ENOTSUP;
#endif
}

extern uint8_t rom_chip_i2c_readReg(uint8_t block, uint8_t host_id, uint8_t reg_add);

#define HOP_CTRL_REG   0x6000e0c4U
#define HOP_READ_REG   0x6000e0c0U
#define HOP_INDEX_REG  0x6000e150U
#define HOP_BUSY_REG   0x6000e168U
#define HOP_NOW_REG    0x6000e170U
#define HOP_TRIGGER    BIT(8)
#define HOP_HW_OFF     BIT(25)
#define HOP_TIMEOUT_US 1000U

static int hop_wait(void)
{
	const uint32_t start = sdr_cycles32();

	while ((REG_READ(HOP_BUSY_REG) & BIT(31)) != 0U) {
		if (sdr_cycles_to_us(sdr_cycles32() - start) > HOP_TIMEOUT_US) return -ETIMEDOUT;
	}
	return 0;
}

/* The table is only read. The next esp_sdr_set_freq() programs the PLL the normal way again. */
int esp_sdr_probe_hop(uint32_t mhz, struct esp_sdr_probe_hop *out)
{
	const uint32_t i = mhz - 2400U;
	uint32_t ctrl, start;
	int ret;

	if (mhz < 2400U || mhz > 2484U) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	regi2c_enter_critical();
	ctrl = REG_READ(HOP_CTRL_REG) & ~HOP_TRIGGER;
	for (uint32_t k = 0; k < 2U; k++) {
		REG_WRITE(HOP_CTRL_REG, (ctrl & ~0xffU) | (3U * i + k));
		out->entry[k] = REG_READ(HOP_READ_REG);
	}
	REG_WRITE(HOP_INDEX_REG, (REG_READ(HOP_INDEX_REG) & 0xf00fffffU) | i << 20);
	ctrl = (ctrl & ~(0xffU | HOP_HW_OFF)) | (2U * i & 0xffU);
	REG_WRITE(HOP_CTRL_REG, ctrl);
	ret = hop_wait();
	start = sdr_cycles32();
	if (ret == 0) {
		REG_WRITE(HOP_CTRL_REG, ctrl | HOP_TRIGGER);
		REG_WRITE(HOP_CTRL_REG, ctrl);
		sdr_busy_wait_us(1);
		ret = hop_wait();
	}
	out->cycles = sdr_cycles32() - start;
	out->now = REG_READ(HOP_NOW_REG) >> 17 & 127U;
	out->pll = (uint32_t)rom_chip_i2c_readReg(0x63, 1, 3) << 16 | (uint32_t)rom_chip_i2c_readReg(0x63, 1, 4) << 8 |
		   rom_chip_i2c_readReg(0x63, 1, 5);
	regi2c_exit_critical();
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret == 0 && out->now != i ? -EIO : ret;
}
