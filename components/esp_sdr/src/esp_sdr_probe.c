/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Receive-only experiments on undocumented baseband blocks: the dump engine's source selector and the
 * power / correlation estimator. Register meanings are inferred from Espressif's libphy.a. */

#include "esp_heap_caps.h"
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
extern uint16_t read_pll_cap(void);

#define HOP_DATA_REG   0x6000e148U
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

/* Entry i of the table into the PLL. Caller holds esp_sdr_lock. */
IRAM_ATTR static int hop_fire(uint32_t i, uint32_t *cycles)
{
	const uint32_t ctrl = (REG_READ(HOP_CTRL_REG) & ~(0xffU | HOP_HW_OFF | HOP_TRIGGER)) | (2U * i & 0xffU);
	uint32_t start;
	int ret;

	REG_WRITE(HOP_INDEX_REG, (REG_READ(HOP_INDEX_REG) & 0xf00fffffU) | i << 20);
	REG_WRITE(HOP_CTRL_REG, ctrl);
	ret = hop_wait();
	start = sdr_cycles32();
	if (ret == 0) {
		REG_WRITE(HOP_CTRL_REG, ctrl | HOP_TRIGGER);
		REG_WRITE(HOP_CTRL_REG, ctrl);
		sdr_busy_wait_us(1);
		ret = hop_wait();
	}
	*cycles = sdr_cycles32() - start;
	return ret;
}

static uint32_t table_read(uint32_t addr)
{
	REG_WRITE(HOP_CTRL_REG, (REG_READ(HOP_CTRL_REG) & ~0xffU) | addr);
	return REG_READ(HOP_READ_REG);
}

static void table_write(uint32_t addr, uint32_t v)
{
	REG_WRITE(HOP_CTRL_REG, (REG_READ(HOP_CTRL_REG) & ~0xffU) | addr);
	REG_WRITE(HOP_DATA_REG, v);
	REG_WRITE(HOP_CTRL_REG, REG_READ(HOP_CTRL_REG) | BIT(9));
	REG_WRITE(HOP_CTRL_REG, REG_READ(HOP_CTRL_REG) & ~BIT(9));
}

/* The next esp_sdr_set_freq() programs the PLL the normal way again. */
int esp_sdr_probe_hop(uint32_t mhz, struct esp_sdr_probe_hop *out)
{
	const uint32_t i = mhz - 2400U;
	int ret;

	if (mhz < 2400U || mhz > 2484U) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	regi2c_enter_critical();
	for (uint32_t k = 0; k < 2U; k++) out->entry[k] = table_read(3U * i + k);
	ret = hop_fire(i, &out->cycles);
	out->now = REG_READ(HOP_NOW_REG) >> 17 & 127U;
	out->pll = (uint32_t)rom_chip_i2c_readReg(0x63, 1, 3) << 16 | (uint32_t)rom_chip_i2c_readReg(0x63, 1, 4) << 8 |
		   rom_chip_i2c_readReg(0x63, 1, 5);
	regi2c_exit_critical();
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret == 0 && out->now != i ? -EIO : ret;
}

int esp_sdr_probe_hop_load(uint32_t slot, uint32_t mhz)
{
	static uint32_t (*saved)[2];	/* the factory entries, cap word 0: slot not loaded; PSRAM, internal RAM is short */
	int ret = 0;

	if (slot > 84U) return -EINVAL;
	if (!saved) saved = heap_caps_calloc(85, sizeof(*saved), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!saved) return -ENOMEM;
	sdr_mutex_lock(&esp_sdr_lock);
	regi2c_enter_critical();
	if (mhz == 0U) {
		if (saved[slot][0] != 0U) for (uint32_t k = 0; k < 2U; k++) table_write(3U * slot + k, saved[slot][k]);
		saved[slot][0] = 0;
	} else if (!esp_sdr_ready || esp_sdr_freq_mhz != mhz || mhz < 2320U) {
		ret = -EINVAL;	/* the capacitor code comes from a normal tune to mhz, without the 5/6 divider */
	} else {
		const uint32_t cap = read_pll_cap() & 511U;
		if (saved[slot][0] == 0U) for (uint32_t k = 0; k < 2U; k++) saved[slot][k] = table_read(3U * slot + k);
		table_write(3U * slot, (saved[slot][0] & 0x0f00U) | 0x8000U | (cap & 255U) | (cap >> 8) << 12);
		table_write(3U * slot + 1U, (uint32_t)(((uint64_t)mhz << 16) / 30U) - (32U << 16));
	}
	regi2c_exit_critical();
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

int esp_sdr_probe_hop_capture(uint32_t mhz, uint32_t delay_us, size_t count, struct esp_sdr_rx_burst *burst,
			      uint32_t *hop_sample)
{
	const uint32_t ctrl = DUMP_CTRL_RUN | DUMP_CTRL_16MSPS | FIELD_PREP(DUMP_CTRL_COUNT, count);
	uint32_t usage, saved, t0, cycles;
	int ret;

	if (mhz < 2400U || mhz > 2484U || count > ESP_SDR_SAMPLES_MAX || esp_sdr_bank_usage(&usage) != 0) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	(void)esp_sdr_rx_gain_refresh();
	regi2c_enter_critical();
	saved = esp_sdr_dump_arm(usage);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	t0 = sdr_cycles32();
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_TRIGGER);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	sdr_busy_wait_us(delay_us);
	*hop_sample = sdr_cycles_to_us(sdr_cycles32() - t0) * 16U;
	ret = hop_fire(mhz - 2400U, &cycles);
	while ((REG_READ(DUMP_CTRL_REG) & DUMP_CTRL_DONE) == 0U) {
		if (sdr_cycles_to_us(sdr_cycles32() - t0) > DUMP_TIMEOUT_US) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	esp_sdr_dump_disarm(saved);
	regi2c_exit_critical();
	sdr_mutex_unlock(&esp_sdr_lock);
	burst->words = esp_sdr_rx_burst_words();
	burst->count = count;
	return ret;
}

#define DUMP_POS_REG 0x60033d60U

static int trig_step_gain = -1;
static uint32_t trig_step_us;

void esp_sdr_probe_trig_step(int gain, uint32_t after_us)
{
	trig_step_gain = gain;
	trig_step_us = after_us;
}

int esp_sdr_probe_trig(uint32_t config, uint32_t source, uint32_t delay, bool ring, size_t count, uint32_t wait_us,
		       struct esp_sdr_rx_burst *burst, uint32_t *waited_us, uint32_t *pos)
{
	const uint32_t ctrl = DUMP_CTRL_16MSPS | FIELD_PREP(DUMP_CTRL_COUNT, count) | (ring ? BIT(17) : 0U) | source << 28 | delay << 20;
	const uint32_t agc = REG_READ(AGC_FORCE_REG);
	bool stepped = trig_step_gain < 0;
	uint32_t usage, saved, t0;
	int ret = 0;

	if (source < 1U || source > 7U || delay > 255U || count > ESP_SDR_SAMPLES_MAX || wait_us > DUMP_TIMEOUT_US ||
	    esp_sdr_bank_usage(&usage) != 0) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	(void)esp_sdr_rx_gain_refresh();
	regi2c_enter_critical();
	saved = esp_sdr_dump_arm(usage);
	REG_WRITE(DUMP_CONFIG_REG, config);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	t0 = sdr_cycles32();
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_RUN);
	while ((REG_READ(DUMP_CTRL_REG) & DUMP_CTRL_DONE) == 0U) {
		const uint32_t us = sdr_cycles_to_us(sdr_cycles32() - t0);
		if (us > wait_us) {
			ret = -ETIMEDOUT;
			break;
		}
		if (!stepped && us >= trig_step_us) {
			REG_WRITE(AGC_FORCE_REG, (agc & 0x00ffffffU) | (uint32_t)trig_step_gain << 24);
			stepped = true;
		}
	}
	if (trig_step_gain >= 0) REG_WRITE(AGC_FORCE_REG, agc);
	*waited_us = sdr_cycles_to_us(sdr_cycles32() - t0);
	*pos = REG_READ(DUMP_POS_REG);
	esp_sdr_dump_disarm(saved);
	regi2c_exit_critical();
	sdr_mutex_unlock(&esp_sdr_lock);
	burst->words = esp_sdr_rx_burst_words();
	burst->count = count;
	return ret;
}
