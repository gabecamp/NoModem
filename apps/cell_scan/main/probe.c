/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Console side of the receive-only hardware experiments (esp_sdr_probe.h). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr_probe.h>

#include "probe.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "sdr_os.h"
#include "ui.h"

#define P sdr_console_printf

static void tap(uint32_t cfg, enum esp_sdr_rate rate, bool words)
{
	struct esp_sdr_rx_burst b;
	int rc = esp_sdr_probe_tap(cfg, rate, 4096, &b);

	if (rc != 0) { P("tap %06lx: rc %d\n", (unsigned long)cfg, rc); return; }
	P("tap %06lx:", (unsigned long)cfg);
	for (int l = 0; l < 4; l++) {
		uint8_t seen[32] = {0}, lo = 255, hi = 0, prev = 0, tog = 0;
		int distinct = 0, changes = 0;
		for (size_t j = 8; j < b.count; j++) {
			uint8_t v = (uint8_t)(b.words[j] >> (8 * l));
			if (!(seen[v >> 3] & (1 << (v & 7)))) { seen[v >> 3] |= (uint8_t)(1 << (v & 7)); distinct++; }
			if (v < lo) lo = v;
			if (v > hi) hi = v;
			if (j > 8) { tog |= v ^ prev; changes += v != prev; }
			prev = v;
		}
		P("  %d:%02x-%02x n%d t%02x c%d", (int)(cfg >> (6 * l) & 63), lo, hi, distinct, tog, changes);
	}
	P("\n");
	if (words) for (size_t j = 8; j < 40; j++) P("%08lx%s", (unsigned long)b.words[j], j % 8 == 7 ? "\n" : " ");
}

static void est(uint32_t len, int step)
{
	struct esp_sdr_probe_est e;
	struct esp_sdr_rx_burst b;
	int rc = esp_sdr_probe_est(len, step, &e);

	P("est len %lu step %d rc %d cyc %lu:", (unsigned long)len, step, rc, (unsigned long)e.cycles);
	for (unsigned int j = 0; j < ESP_SDR_PROBE_EST_REGS; j++) P(" %ld", (long)e.reg[j]);
	P("\n");
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_80MSPS, 16380, &b, 0, 0, NULL) != 0) return;
	int64_t si = 0, sq = 0, sii = 0, sqq = 0;
	int n = 0;
	for (size_t j = 8; j < b.count; j++, n++) {
		int i = esp_sdr_rx_i(b.words[j]), q = esp_sdr_rx_q(b.words[j]);
		si += i; sq += q; sii += i * i; sqq += q * q;
	}
	P("  soft: dcI %.3f dcQ %.3f I2 %.3f Q2 %.3f pwr %.3f\n", (double)si / n, (double)sq / n, (double)sii / n,
	  (double)sqq / n, (double)(sii + sqq) / n);
}

/* Changes of the receiver's debug word (byte lanes 4..7) over 1 ms, without its 6 sample bits. */
static void trace(int tries, int min_changes)
{
	struct esp_sdr_rx_burst b;

	for (int t = 0; t < tries; t++) {
		int changes = 0, printed = 0;
		if (esp_sdr_probe_tap(0x1c6144, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) return;
		for (size_t j = 9; j < b.count; j++) changes += (b.words[j] ^ b.words[j - 1]) >> 6 != 0;
		if (changes < min_changes) continue;
		P("trace: try %d, %d changes (us: state gain flags)\n", t, changes);
		for (size_t j = 8; j < b.count && printed < 160; j++) {
			if (j > 8 && (b.words[j] ^ b.words[j - 1]) >> 6 == 0) continue;
			P("%7.2f:%04lx g%02lu f%lu%s", (double)j / 16.0, (unsigned long)(b.words[j] >> 16),
			  (unsigned long)(b.words[j] >> 6 & 127), (unsigned long)(b.words[j] >> 13 & 7), ++printed % 6 ? "  " : "\n");
		}
		P("\n");
		return;
	}
	P("trace: nothing in %d tries\n", tries);
}

static void signature(uint32_t and_[16], uint32_t or_[16])
{
	struct esp_sdr_rx_burst b;
	for (uint32_t k = 0; k < 16; k++) {
		const uint32_t s = 4 * k;
		and_[k] = 0xffffffff; or_[k] = 0;
		if (esp_sdr_probe_tap(s | (s + 1) << 6 | (s + 2) << 12 | (s + 3) << 18, ESP_SDR_RATE_80MSPS, 512, &b) != 0) continue;
		for (size_t j = 8; j < b.count; j++) { and_[k] &= b.words[j]; or_[k] |= b.words[j]; }
	}
}

/* Do the registers around the selector switch what words 2..15 show? Each bit flipped once, then restored. */
static void mux(void)
{
	static const uint32_t regs[] = {0x60033d88, 0x60033d8c, 0x60033d94, 0x60033d98};
	uint32_t a0[16], o0[16], a[16], o[16];
	signature(a0, o0);
	for (int k = 0; k < 16; k++) P("word %d: and %08lx or %08lx\n", k, (unsigned long)a0[k], (unsigned long)o0[k]);
	for (int r = 0; r < 4; r++) {
		volatile uint32_t *reg = (volatile uint32_t *)regs[r];
		const uint32_t was = *reg;
		P("reg %08lx = %08lx\n", (unsigned long)regs[r], (unsigned long)was);
		for (int bit = 0; bit < 32; bit++) {
			*reg = was ^ 1UL << bit;
			const bool stuck = *reg != was;
			signature(a, o);
			*reg = was;
			for (int k = 2; k < 16; k++)
				if (a[k] != a0[k] || o[k] != o0[k])
					P("  bit %d (%s) word %d: and %08lx or %08lx\n", bit, stuck ? "rw" : "ro", k,
					  (unsigned long)a[k], (unsigned long)o[k]);
		}
	}
	P("mux: done\n");
}

/* One register bit against its reset value, interleaved, so passing traffic hits both sides alike. */
static void ab(uint32_t addr, int bit)
{
	volatile uint32_t *reg = (volatile uint32_t *)addr;
	const uint32_t was = *reg;
	static uint32_t a[16], o[16];
	int active[2][16] = {{0}}, nonzero[2][16] = {{0}};

	for (int t = 0; t < 80; t++) {
		*reg = t & 1 ? was ^ 1UL << bit : was;
		signature(a, o);
		*reg = was;
		for (int k = 0; k < 16; k++) { active[t & 1][k] += a[k] != o[k]; nonzero[t & 1][k] += o[k] != 0; }
	}
	P("ab %08lx bit %d, of 40: word active(off/on) nonzero(off/on)\n", (unsigned long)addr, bit);
	for (int k = 1; k < 16; k++)
		P(" %d:%d/%d,%d/%d", k, active[0][k], active[1][k], nonzero[0][k], nonzero[1][k]);
	P("\n");
}

/* Wi-Fi packet lengths in bytes, from the received PHY headers (debug lanes 16-17). Lengths only, no contents.
 * n frames of 1314 bytes sent as one burst show as n * 1320 - 2; noise gives false headers with random lengths. */
static void packets(int captures)
{
	struct esp_sdr_rx_burst b;
	int printed = 0;

	for (int c = 0; c < captures && printed < 120; c++) {
		if (esp_sdr_probe_tap(16 | 17 << 6, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) return;
		for (size_t j = 9; j < b.count && printed < 120; j++) {
			const uint32_t v = b.words[j] & 0xffff;
			if (v != 0 && v != (b.words[j - 1] & 0xffff)) P("%lu%s", (unsigned long)v, ++printed % 12 ? " " : "\n");
		}
	}
	P("\npackets: %d\n", printed);
}

/* Every change of one debug word over consecutive 1 ms captures. */
static void words(uint32_t k, int captures)
{
	struct esp_sdr_rx_burst b;
	const uint32_t s = 4 * k;
	uint32_t last = 0;
	int printed = 0;

	for (int c = 0; c < captures && printed < 60; c++) {
		if (esp_sdr_probe_tap(s | (s + 1) << 6 | (s + 2) << 12 | (s + 3) << 18, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) return;
		for (size_t j = 8; j < b.count && printed < 60; j++) {
			if (b.words[j] == last) continue;
			last = b.words[j];
			P("%d.%07.2f:%08lx%s", c, (double)j / 16.0, (unsigned long)last, ++printed % 6 ? "  " : "\n");
		}
	}
	P("\nwords: %d changes shown\n", printed);
}

/* Channel numbers in the DS element (03 01 ch) of 1 Mbit/s beacons, from the received-byte lane. */
static void beacons(int captures)
{
	struct esp_sdr_rx_burst b;
	int seen[15] = {0};

	for (int c = 0; c < captures; c++) {
		if (esp_sdr_probe_tap(0x2ca248, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) return;
		size_t j = 9;
		while (j < b.count && (b.words[j] >> 16 & 255) == (b.words[j - 1] >> 16 & 255)) j++;
		/* one byte per 8 us = 128 words, read mid-byte */
		for (j += 64; j + 256 < b.count; j += 128) {
			const uint32_t ch = (b.words[j + 256] >> 16 & 255);
			if ((b.words[j] >> 16 & 255) == 3 && (b.words[j + 128] >> 16 & 255) == 1 && ch >= 1 && ch <= 14) seen[ch]++;
		}
	}
	P("beacons in %d captures:", captures);
	for (int ch = 1; ch < 15; ch++) if (seen[ch]) P(" ch%d x%d", ch, seen[ch]);
	P("\n");
}

/* Correlator amplitudes at +-step beside a software DFT of a separate capture, both per sample. */
static void corr(int from, int to, int by)
{
	const uint32_t len = 16383;
	struct esp_sdr_probe_est e;
	struct esp_sdr_rx_burst b;

	for (int step = from; step <= to; step += by) {
		int rc = esp_sdr_probe_corr(len, step, &e);
		if (rc != 0) { P("corr: rc %d\n", rc); return; }
		if (esp_sdr_rx_capture_at(ESP_SDR_RATE_80MSPS, 16380, &b, 0, 0, NULL) != 0) return;
		const float r0 = e.reg[0], r1 = e.reg[1], r2 = e.reg[2], r3 = e.reg[3];
		float c = 1, s = 0, pr = 0, pi = 0, mr = 0, mi = 0;
		const float w = 2.0f * (float)M_PI * (float)step / 512.0f, cw = cosf(w), sw = sinf(w);
		int n = 0;
		for (size_t j = 8; j < b.count; j++, n++) {
			const float i = esp_sdr_rx_i(b.words[j]), q = esp_sdr_rx_q(b.words[j]);
			pr += i * c + q * s; pi += q * c - i * s;
			mr += i * c - q * s; mi += q * c + i * s;
			const float t = c * cw - s * sw; s = s * cw + c * sw; c = t;
			if ((n & 511) == 511) { c = 1; s = 0; }	/* the step repeats every 512 samples */
		}
		P("corr %4d %8.3f MHz: %ld %ld %ld %ld  hw+ %.0f hw- %.0f  soft+ %.3f soft- %.3f\n", step, step * 0.15625,
		  (long)e.reg[0], (long)e.reg[1], (long)e.reg[2], (long)e.reg[3], (double)(hypotf(r0 + r3, r1 - r2) / len),
		  (double)(hypotf(r0 - r3, r1 + r2) / len), (double)(hypotf(pr, pi) / n), (double)(hypotf(mr, mi) / n));
	}
}

static void hop(uint32_t mhz)
{
	struct esp_sdr_probe_hop h;
	int rc = esp_sdr_probe_hop(mhz, &h);
	P("hop %lu: rc %d, %lu cycles, now %lu, entry %08lx %06lx, pll %06lx\n", (unsigned long)mhz, rc, (unsigned long)h.cycles,
	  2400UL + h.now, (unsigned long)h.entry[0], (unsigned long)h.entry[1], (unsigned long)h.pll);
}

/* The MAC's diag registers beside dump words 2..5, for each diagsel value. */
static void diag_bus(void)
{
	static const uint32_t regs[4] = {0x60033d78, 0x60033d7c, 0x60033d80, 0x60033d84};
	static uint32_t a[16], o[16];
	volatile uint32_t *sel = (volatile uint32_t *)0x60033d88;
	const uint32_t was = *sel;

	for (uint32_t v = 0; v < 32; v++) {
		*sel = v;
		P("sel %lu(%lu) diag", (unsigned long)v, (unsigned long)*sel);
		for (int k = 0; k < 4; k++) P(" %08lx", (unsigned long)*(volatile uint32_t *)regs[k]);
		signature(a, o);
		P(" words");
		for (int k = 2; k < 7; k++) P(" %08lx%s", (unsigned long)o[k], a[k] == o[k] ? "" : "*");
		P("\n");
	}
	*sel = was;
}

/* PLL settling: a carrier 5 MHz above @p to (a crystal harmonic) through @p hops hops, in 10 us windows. Each hop votes with
 * its phase step only, so passing Wi-Fi bursts do not swamp the rest. */
static void settle(uint32_t from, uint32_t to, int hops)
{
	enum { win = 160, wins = 102 };
	static float dre[wins], dim[wins], pw[wins];
	struct esp_sdr_probe_hop h;
	struct esp_sdr_rx_burst b;
	uint32_t at = 0;

	memset(dre, 0, sizeof(dre)); memset(dim, 0, sizeof(dim)); memset(pw, 0, sizeof(pw));
	for (int k = 0; k < hops; k++) {
		float lr = 0, li = 0;
		int rc = esp_sdr_probe_hop(from, &h);
		sdr_busy_wait_us(1000);
		if (rc == 0) rc = esp_sdr_probe_hop_capture(to, 100, 16380, &b, &at);
		if (rc != 0) { P("settle: rc %d\n", rc); return; }
		for (int w = 0; w < wins; w++) {
			float zr = 0, zi = 0;
			for (int j = 0; j < win; j++) {
				/* 5 MHz at 16 MS/s: 5/16 turn a sample */
				static const float c16[16] = {1, .92388f, .70711f, .38268f, 0, -.38268f, -.70711f, -.92388f,
							      -1, -.92388f, -.70711f, -.38268f, 0, .38268f, .70711f, .92388f};
				const int ph = (w * win + j) * 5 & 15;
				const uint32_t v = b.words[w * win + j];
				const float i = esp_sdr_rx_i(v), q = esp_sdr_rx_q(v), c = c16[ph], s = c16[(ph + 12) & 15];
				zr += i * c + q * s; zi += q * c - i * s;
			}
			pw[w] += zr * zr + zi * zi;
			if (w > 0) {
				const float re = zr * lr + zi * li, im = zi * lr - zr * li, m = hypotf(re, im) + 1e-6f;
				dre[w] += re / m; dim[w] += im / m;
			}
			lr = zr; li = zi;
		}
	}
	P("settle %lu -> %lu, %d hops, hop starts at %.1f us\n", (unsigned long)from, (unsigned long)to, hops, at / 16.0);
	for (int w = 0; w < wins; w += w < 30 ? 1 : 10)
		P("  %4d us: amp %.2f, coherence %.2f, error %.2f kHz\n", w * 10, (double)(sqrtf(pw[w] / hops) / win),
		  (double)(hypotf(dre[w], dim[w]) / hops), (double)(atan2f(dim[w], dre[w]) / (2 * (float)M_PI) * 100));
}

/* The 2.4 GHz band through the hop table: noise power without DC at each MHz, from the hardware estimator. */
static void sweep(uint32_t settle_us, int n)
{
	static float peak[85], low[85];
	struct esp_sdr_probe_hop h;
	struct esp_sdr_probe_est e;
	const int64_t t0 = sdr_uptime_ms();

	for (int k = 0; k < n; k++)
		for (int i = 0; i < 85; i++) {
			int rc = esp_sdr_probe_hop(2400U + i, &h);
			sdr_busy_wait_us(settle_us);
			if (rc == 0) rc = esp_sdr_probe_est(4095, 0, &e);
			if (rc != 0) { P("sweep: rc %d at %d\n", rc, 2400 + i); return; }
			const float di = e.reg[5] / 64.0f / 4096, dq = e.reg[6] / 64.0f / 4096;
			const float p = e.reg[7] * 8.0f / 4096 - di * di - dq * dq;
			if (k == 0 || p > peak[i]) peak[i] = p;
			if (k == 0 || p < low[i]) low[i] = p;
		}
	P("sweep: %d x 85 MHz in %lld ms; MHz: lowest/highest dB\n", n, (long long)(sdr_uptime_ms() - t0));
	for (int i = 0; i < 85; i++)
		P("%d:%.0f/%.0f%s", 2400 + i, (double)(10 * log10f(low[i] > .1f ? low[i] : .1f)),
		  (double)(10 * log10f(peak[i] > .1f ? peak[i] : .1f)), i % 12 == 11 ? "\n" : " ");
	P("\n");
}

/* The receiver's own level registers, as libphy reads them (phy_get_noise_floor, phy_get_rssi, read_hw_noisefloor). */
static void levels(int n)
{
	for (int k = 0; k < n; k++) {
		const int nf = (int)(*(volatile uint32_t *)0x6001c050 & 1023) - 1024;
		const int rssi = (int)(*(volatile uint32_t *)0x6001c06c >> 8 & 255) + (nf >> 2);
		const uint32_t v = *(volatile uint32_t *)0x6001c08c;
		P("levels: noise floor %.2f, last rssi %d, hw floor %.2f, sat field %lu, cca %lu\n", nf / 4.0, rssi,
		  (((int)(v & 4095) - 4096) >> 2) / 4.0, (unsigned long)(v >> 12 & 127), (unsigned long)(*(volatile uint32_t *)0x6001c01c & 255));
		sdr_busy_wait_us(50000);
	}
}

#define IQ_LANES 0x0c2040U

/* Which debug bits change just before trigger @p source fires: for each bit of words 1..4 (lanes 4..19), how often its
 * last change was within 2 us of the trigger, against within the 2 us that ended 100 us earlier. */
static void trigbits(uint32_t source, int tries)
{
	enum { count = 4096, near = 32, back = 1600 };
	for (uint32_t k = 1; k <= 4; k++) {
		const uint32_t s = 4 * k;
		int at[32] = {0}, before[32] = {0}, high[32] = {0}, used = 0;
		for (int t = 0; t < tries; t++) {
			struct esp_sdr_rx_burst b;
			uint32_t us, pos, x = 0, y = 0;
			if (esp_sdr_probe_trig(s | (s + 1) << 6 | (s + 2) << 12 | (s + 3) << 18, source, 0, true, count, 20000, &b, &us, &pos) != 0 ||
			    us < 110) continue;	/* 102 us of history are looked at */
			used++;
			#define BACK(n) b.words[(pos - 1U - (uint32_t)(n)) & (count - 1)]	/* n samples before the stop */
			for (int j = 0; j < near; j++) x |= BACK(j) ^ BACK(j + 1), y |= BACK(back + j) ^ BACK(back + j + 1);
			const uint32_t last = BACK(0);
			#undef BACK
			for (int i = 0; i < 32; i++) at[i] += x >> i & 1, before[i] += y >> i & 1, high[i] += last >> i & 1;
		}
		P("trigbits %lu word %lu, %d used:", (unsigned long)source, (unsigned long)k, used);
		for (int i = 0; i < 32; i++)
			if (used > 0 && (at[i] - before[i]) * 100 / used >= 30)
				P(" lane %lu bit %d %d%% (before %d%%, ends high %d%%)", (unsigned long)(s + (uint32_t)i / 8), i % 8, at[i] * 100 / used,
				  before[i] * 100 / used, high[i] * 100 / used);
		P("\n");
	}
}

/* The quietest of 400 x 51 us at the tuned frequency. */
static float quiet_power(void)
{
	float quiet = 1e9f;
	for (int k = 0; k < 400; k++) {
		const float p = probe_power(4095);
		if (p > 0 && p < quiet) quiet = p;
	}
	return quiet;
}

/* Bursts at the tuned frequency until a key or @p seconds: when, how long, how strong. The capture starts at hardware
 * trigger 1 and lasts 1 ms; a burst still on at its end shows as > and is counted apart; the radio is deaf while each capture is worked on. */
static void bursts(int seconds, float over_db)
{
	enum { count = 16380, len = 64, slices = count / len };	/* 4 us slices */
	static const int edge[] = {20, 50, 100, 200, 500};
	struct esp_sdr_rx_burst b;
	int hist[7] = {0}, n = 0, weak = 0;
	const float quiet = quiet_power();
	int64_t deaf = 0;

	const float limit = quiet * powf(10, over_db / 10);
	P("bursts: %lu MHz, floor %.1f dB, counting %.0f dB over it; any key stops\n", (unsigned long)esp_sdr_get_freq(),
	  (double)(10 * log10f(quiet)), (double)over_db);
	while (sdr_console_getc() >= 0) {
	}
	const int64_t t0 = esp_timer_get_time();
	while (esp_timer_get_time() - t0 < (int64_t)seconds * 1000000 && sdr_console_getc() < 0) {
		uint32_t us, pos;
		const int rc = esp_sdr_probe_trig(IQ_LANES, 1, 0, false, count, 20000, &b, &us, &pos);
		const int64_t end = esp_timer_get_time();
		if (rc == -ETIMEDOUT) continue;
		if (rc != 0) { P("bursts: rc %d\n", rc); break; }
		float sum = 0;
		int first = -1, last = -1, found = 0;
		for (int s = 0; s <= slices; s++) {	/* a burst ends at 8 us of quiet, or with the capture */
			float si = 0, sq = 0, p = 0;
			for (int j = s * len; s < slices && j < s * len + len; j++) {
				const float x = esp_sdr_rx_i(b.words[j]), y = esp_sdr_rx_q(b.words[j]);
				si += x; sq += y; p += x * x + y * y;
			}
			p = p / len - (si * si + sq * sq) / (len * len);
			if (s < slices && p >= limit) {
				if (first < 0) first = s, sum = 0;
				sum += p, last = s;
				continue;
			}
			if (first < 0 || (s < slices && s - last < 2)) continue;
			const int long_us = (last - first + 1) * len / 16;
			const float db = 10 * log10f(sum / (last - first + 1) / quiet);
			int h = 0;
			while (h < 5 && long_us >= edge[h]) h++;
			hist[last == slices - 1 ? 6 : h]++;
			if (n++ < 40) P("%9.3f ms %s%4d us %3.0f dB%s", (double)(end - t0 - count / 16 + first * len / 16) / 1000,
					 last == slices - 1 ? ">" : " ", long_us, (double)db, n % 3 ? "  | " : "\n");
			first = -1, found++;
		}
		if (!found) weak++;
		deaf += esp_timer_get_time() - end;
	}
	const int64_t all = esp_timer_get_time() - t0;
	P("\nbursts: %d in %.1f s, %d triggers under the limit, not listening %.0f%% of the time\n", n, (double)all / 1e6, weak,
	  all > 0 ? 100.0 * (double)deaf / (double)all : 0.0);
	P("bursts by length: <20 us %d, <50 %d, <100 %d, <200 %d, <500 %d, more %d, cut off by the end of a capture %d\n",
	  hist[0], hist[1], hist[2], hist[3], hist[4], hist[5], hist[6]);
}

/* Does the decoder's notch 0 (0x6001d014: 13-bit signed step of 80 MHz / 8192, bit 13 on) reach the I/Q capture?
 * Amplitude of the crystal harmonic 5 MHz above the tuned point with the notch off and on, taking turns. */
static void notch(int step)
{
	volatile uint32_t *reg = (volatile uint32_t *)0x6001d014;
	const uint32_t was = *reg;
	float amp[2] = {0};
	for (int k = 0; k < 400; k++) {
		struct esp_sdr_rx_burst b;
		float zr = 0, zi = 0;
		*reg = k & 1 ? (was & ~0x3fffU) | ((uint32_t)step & 0x1fffU) | BIT(13) : was;
		sdr_busy_wait_us(50);
		if (esp_sdr_probe_tap(IQ_LANES, ESP_SDR_RATE_16MSPS, 1600, &b) != 0) break;
		for (int j = 0; j < 1600; j++) {
			const float a = 2 * (float)M_PI * (j * 5 & 15) / 16, c = cosf(a), s = sinf(a);
			const float i = esp_sdr_rx_i(b.words[j]), q = esp_sdr_rx_q(b.words[j]);
			zr += i * c + q * s; zi += q * c - i * s;
		}
		amp[k & 1] += hypotf(zr, zi) / 1600;
	}
	*reg = was;
	P("notch step %d (%.2f MHz): tone %.2f off, %.2f on; register was %08lx\n", step, step * 80.0 / 8192, (double)(amp[0] / 200),
	  (double)(amp[1] / 200), (unsigned long)was);
}

/* Bluetooth LE adverts in a 16 MS/s capture, on the channel 3 MHz above the tuned point (tune 2399, 2423 or 2477).
 * Returns how many pass their CRC; @p seen counts address matches, @p at is the sample where the first good one starts.
 * @p d is scratch for count floats. Nothing of the packet is kept. */
static int ble_find(const struct esp_sdr_rx_burst *b, uint32_t ch, float *d, int *seen, int *at)
{
	enum { sps = 16, box = 12 };
	static const uint32_t aa = 0x8e89bed6;	/* sent low bit first */
	const int n = (int)b->count - box;
	float zr[16], zi[16], lr = 0, li = 0, mi = 0, mq = 0;
	int good = 0;

	for (int k = 0; k < 16; k++) zr[k] = cosf(2 * (float)M_PI * 3 * k / 16), zi[k] = -sinf(2 * (float)M_PI * 3 * k / 16);
	for (size_t j = 0; j < b->count; j++) mi += esp_sdr_rx_i(b->words[j]), mq += esp_sdr_rx_q(b->words[j]);
	mi /= b->count; mq /= b->count;
	for (int j = 0; j < n; j++) {	/* shift the channel to 0, smooth, take the phase step's sign and size */
		float r = 0, i = 0;
		for (int k = j; k < j + box; k++) {
			const float x = esp_sdr_rx_i(b->words[k]) - mi, y = esp_sdr_rx_q(b->words[k]) - mq;
			r += x * zr[k & 15] - y * zi[k & 15]; i += x * zi[k & 15] + y * zr[k & 15];
		}
		d[j] = (i * lr - r * li) / (r * r + i * i + lr * lr + li * li + 1e-6f);
		lr = r; li = i;
	}
	for (int s = 0; s + 80 * sps < n; s++) {	/* the last 24 address bits, as the trigger may cut into the first */
		float mean = 0;
		int k;
		for (k = 0; k < 24; k++) mean += d[s + k * sps];
		mean /= 24;
		for (k = 0; k < 24 && (d[s + k * sps] > mean) == (aa >> (8 + k) & 1); k++) {
		}
		if (k < 24) continue;
		(*seen)++;
		uint8_t lfsr = 2, len = 0;
		for (int i = 0; i < 6; i++) if (ch >> i & 1) lfsr |= (uint8_t)(0x80 >> i);
		uint32_t crc = 0xaaaaaa, got = 0;
		int bits = 40;	/* header 16 + CRC 24, plus the payload once its length is known */
		for (int i = 0; i < bits && s + (24 + i) * sps < n; i++) {
			uint32_t v = d[s + (24 + i) * sps] > mean;
			if (lfsr & 0x80) lfsr ^= 0x11, v ^= 1;
			lfsr = (uint8_t)(lfsr << 1);
			if (i >= 8 && i < 16) len |= (uint8_t)(v << (i - 8));
			if (i == 15) {
				if (len < 6 || len > 37) break;
				bits += len * 8;
			}
			if (i < bits - 24) crc = (crc ^ v) & 1 ? crc >> 1 ^ 0xda6000 : crc >> 1;
			else got |= v << (i - (bits - 24));
			if (i == bits - 1 && got == crc) {
				if (good++ == 0) *at = s - 16 * sps;	/* start of the preamble */
				s += bits * sps;
			}
		}
	}
	return good;
}

/* What kind of signal fires trigger @p source (0: software, the control)? Each capture is sorted by the start of its burst:
 * 11b repeats its chip pattern every 1 us, OFDM its cyclic prefix after 3.2 us, Bluetooth adverts pass a CRC. */
static void kinds(uint32_t source, int tries)
{
	enum { count = 16380, skip = 64, symbols = 6 };
	struct esp_sdr_rx_burst b;
	const uint32_t mhz = (uint32_t)esp_sdr_get_freq() + 3;
	const uint32_t ch = mhz == 2402 ? 37 : mhz == 2426 ? 38 : mhz == 2480 ? 39 : 0;
	float *d = ch ? heap_caps_malloc(count * sizeof(float), MALLOC_CAP_SPIRAM) : NULL;
	int fired = 0, dsss = 0, ofdm = 0, other = 0, ble = 0, seen = 0, early = 0, weak = 0;
	float at_us = 0;
	const float limit = 10 * quiet_power();	/* 10 dB over the floor; use a fixed gain */

	if (ch && !d) { P("kinds: no memory\n"); return; }
	for (int t = 0; t < tries; t++) {
		uint32_t us, pos;
		const int rc = source ? esp_sdr_probe_trig(IQ_LANES, source, 0, false, count, 20000, &b, &us, &pos)
				      : esp_sdr_probe_tap(IQ_LANES, ESP_SDR_RATE_16MSPS, count, &b);
		if (rc == -ETIMEDOUT) continue;
		if (rc != 0) { P("kinds: rc %d\n", rc); break; }
		fired++;
		float mi = 0, mq = 0, pw = 0;
		for (int j = skip; j < skip + 512; j++) {
			const float x = esp_sdr_rx_i(b.words[j]), y = esp_sdr_rx_q(b.words[j]);
			mi += x / 512; mq += y / 512; pw += (x * x + y * y) / 512;
		}
		pw -= mi * mi + mq * mq;
		#define I(j) (esp_sdr_rx_i(b.words[j]) - mi)
		#define Q(j) (esp_sdr_rx_q(b.words[j]) - mq)
		float best11 = 0, bestcp = 0;
		for (int ph = 0; ph < 16; ph++) {
			float m = 0, e = 0;
			for (int y = 0; y < 4 * symbols; y++) {
				float r = 0, i = 0;
				for (int j = skip + ph + y * 16; j < skip + ph + y * 16 + 16; j++) {
					r += I(j) * I(j + 16) + Q(j) * Q(j + 16); i += Q(j) * I(j + 16) - I(j) * Q(j + 16);
					e += I(j) * I(j) + Q(j) * Q(j);
				}
				m += hypotf(r, i);
			}
			if (m / (e + 1) > best11) best11 = m / (e + 1);
		}
		for (int ph = 0; ph < 64; ph += 2) {
			float r = 0, i = 0, e = 0;
			for (int y = 0; y < symbols; y++)
				for (int j = skip + ph + y * 64; j < skip + ph + y * 64 + 10; j++) {
					r += I(j) * I(j + 51) + Q(j) * Q(j + 51); i += Q(j) * I(j + 51) - I(j) * Q(j + 51);
					e += (I(j) * I(j) + Q(j) * Q(j) + I(j + 51) * I(j + 51) + Q(j + 51) * Q(j + 51)) / 2;
				}
			if (hypotf(r, i) / (e + 1) > bestcp) bestcp = hypotf(r, i) / (e + 1);
		}
		#undef I
		#undef Q
		int at = 0;
		const int good = ch ? ble_find(&b, ch, d, &seen, &at) : 0;
		if (good > 0) {
			ble++;
			if (at < 40 * 16) early++, at_us += (float)at / 16;
		}
		if (good > 0 && at < 40 * 16) continue;	/* the burst that fired it is the advert */
		if (pw < limit) weak++;
		else if (best11 > .7f) dsss++;
		else if (bestcp > .6f) ofdm++;
		else other++;
	}
	P("kinds: source %lu at %lu MHz: fired %d of %d; 11b %d, OFDM %d, neither %d, weak %d", (unsigned long)source, (unsigned long)mhz - 3, fired,
	  tries, dsss, ofdm, other, weak);
	if (ch) P("; Bluetooth ch %lu: %d captures with a good CRC, %d of them at the start (mean %.1f us), %d address matches", (unsigned long)ch,
		  ble, early, (double)(early ? at_us / early : 0), seen);
	P("\n");
	free(d);
}

/* Is the signal here LTE or NR? Their symbols repeat their own end after 66.7 us (15 kHz carriers) or 33.3 us (30 kHz): a
 * correlation of some 7% at just that lag, whatever the cell. Per lag set: the peak (%), its lag, the mean of the others. */
enum { CP_SPAN = 20, CP_N = 2 * CP_SPAN + 1 };
static const int cp_centre[3] = {1067, 533, 800};	/* 15 kHz, 30 kHz, and a lag that means nothing */
static bool cp_measure(int captures, int sets, float *peak, int *lag, float *others)
{
	enum { count = 16380 };
	float *re = calloc(sets * CP_N, sizeof(float)), *im = calloc(sets * CP_N, sizeof(float)), e = 0;
	int8_t *x = heap_caps_malloc(2 * count, MALLOC_CAP_SPIRAM);
	bool ok = re && im && x;

	for (int c = 0; ok && c < captures; c++) {
		struct esp_sdr_rx_burst b;
		int si = 0, sq = 0;
		ok = esp_sdr_probe_tap(IQ_LANES, ESP_SDR_RATE_16MSPS, count, &b) == 0;
		if (!ok) break;
		for (int j = 0; j < count; j++) si += esp_sdr_rx_i(b.words[j]), sq += esp_sdr_rx_q(b.words[j]);
		si /= count; sq /= count;
		for (int j = 0; j < count; j++) {
			const int i = esp_sdr_rx_i(b.words[j]) - si, q = esp_sdr_rx_q(b.words[j]) - sq;
			x[2 * j] = (int8_t)(i > 127 ? 127 : i < -127 ? -127 : i); x[2 * j + 1] = (int8_t)(q > 127 ? 127 : q < -127 ? -127 : q);
		}
		const int m = count - 1100;
		int32_t pw = 0;
		for (int j = 0; j < 2 * m; j++) pw += x[j] * x[j];
		e += pw;
		for (int k = 0; k < sets * CP_N; k++) {
			const int8_t *y = x + 2 * (cp_centre[k / CP_N] - CP_SPAN + k % CP_N);
			int32_t r = 0, i = 0;
			for (int j = 0; j < 2 * m; j += 2) {
				r += x[j] * y[j] + x[j + 1] * y[j + 1];
				i += x[j] * y[j + 1] - x[j + 1] * y[j];
			}
			re[k] += r; im[k] += i;
		}
	}
	for (int s = 0; ok && s < sets; s++) {
		float sum = 0;
		peak[s] = 0;
		for (int k = 0; k < CP_N; k++) {
			const float v = 100 * hypotf(re[s * CP_N + k], im[s * CP_N + k]) / (e + 1);
			sum += v;
			if (v > peak[s]) peak[s] = v, lag[s] = cp_centre[s] - CP_SPAN + k;
		}
		others[s] = (sum - peak[s]) / (CP_N - 1);
	}
	free(re); free(im); free(x);
	return ok;
}

bool probe_lte(void)
{
	float peak, others;
	int lag;
	return cp_measure(20, 1, &peak, &lag, &others) && abs(lag - cp_centre[0]) <= 1 && peak > 2 * others;
}

static void cp(int captures)
{
	static const char *const name[3] = {"66.7 us", "33.3 us", "50 us (control)"};
	float peak[3], others[3];
	int lag[3];
	if (!cp_measure(captures, 3, peak, lag, others)) { P("cp: failed\n"); return; }
	P("cp: %lu MHz:", (unsigned long)esp_sdr_get_freq());
	for (int s = 0; s < 3; s++)
		P(" %s: %.2f%% at %.2f us, others %.2f%%;", name[s], (double)peak[s], lag[s] / 16.0, (double)others[s]);
	P("\n");
}

/* Which detector is behind which trigger? Moves one field of a receiver register (libphy's set_rx_sense writes these
 * thresholds) by @p delta and counts how often each trigger fires within 3 ms, old and new value taking turns. */
static void thr(uint32_t addr, int lsb, int width, int delta, int tries)
{
	volatile uint32_t *const reg = (volatile uint32_t *)addr;
	if ((addr & 0xffffe003U) != 0x6001c000U || lsb < 0 || width < 1 || width > 12 || lsb + width > 32) {
		P("thr: 6001c000-6001dffc, field up to 12 bits\n");
		return;
	}
	const uint32_t mask = ((1U << width) - 1U) << lsb, was = *reg, field = (was & mask) >> lsb;
	const uint32_t now = (was & ~mask) | ((field + (uint32_t)delta) << lsb & mask);
	int fired[5][2] = {{0}}, stuck = 0;	/* stuck: the new value was still there after the capture */
	float us_sum[5][2] = {{0}};
	for (int t = 0; t < 2 * tries; t++)
		for (uint32_t s = 1; s <= 4; s++) {
			struct esp_sdr_rx_burst b;
			uint32_t us, pos;
			*reg = t & 1 ? now : was;
			const int rc = esp_sdr_probe_trig(IQ_LANES, s, 0, false, 256, 3000, &b, &us, &pos);
			if ((t & 1) && (*reg & mask) == (now & mask)) stuck++;
			*reg = was;
			if (rc == 0) fired[s][t & 1]++, us_sum[s][t & 1] += (float)us;
		}
	P("thr %08lx[%d:%d] %lu>%lu, of %d, held %d/%d (old/new, mean us):", (unsigned long)addr, lsb + width - 1, lsb, (unsigned long)field,
	  (unsigned long)((now & mask) >> lsb), tries, stuck, 4 * tries);
	for (int s = 1; s <= 4; s++)
		P("  T%d %d/%d (%.0f/%.0f)", s, fired[s][0], fired[s][1], (double)(fired[s][0] ? us_sum[s][0] / (float)fired[s][0] : 0),
		  (double)(fired[s][1] ? us_sum[s][1] / (float)fired[s][1] : 0));
	P("\n");
}

/* Strongest 8 us in the first 48 us of a capture, dB over the floor of the gain it was taken at (lane 5 is the fourth byte:
 * its low five bits are the live gain index / 4). */
static float hit_score(const struct esp_sdr_rx_burst *b, const float *floor)
{
	float best = -99;
	for (int s = 0; s < 6; s++) {
		float si = 0, sq = 0, p = 0;
		uint32_t top = 0;	/* highest gain in the slice, so the floor is never set too low */
		for (int j = s * 128; j < s * 128 + 128; j++) {
			const float x = esp_sdr_rx_i(b->words[j]), y = esp_sdr_rx_q(b->words[j]);
			const uint32_t k = b->words[j] >> 24 & 31;
			if (k > top) top = k;
			si += x; sq += y; p += x * x + y * y;
		}
		p = p / 128 - (si * si + sq * sq) / (128 * 128);
		if (top > 20) top = 20;
		const float db = 10 * log10f((p > .1f ? p : .1f) / floor[top]);
		if (db > best) best = db;
	}
	return best;
}

/* Do the extra triggers at a lower 0x6001c014 threshold hold signals? Automatic gain; old value, new value and a capture at a
 * random moment take turns. Counts hits by the strength of the signal in them. */
static void hits(int delta, int tries)
{
	volatile uint32_t *const reg = (volatile uint32_t *)0x6001c014U;
	const uint32_t cfg = (IQ_LANES & 0x3ffffU) | 5U << 18, was = *reg;
	const uint32_t now = (was & 0x007fffffU) | ((was >> 23) + (uint32_t)delta) << 23;
	static const char *const name[3] = {"old", "new", "random"};
	static const float edge[4] = {2, 4, 7, 12};
	int hist[5][3][5] = {{{0}}}, miss[5][3] = {{0}};
	float floor[21];
	struct esp_sdr_rx_burst b;

	for (int k = 0; k <= 20; k++) {	/* highest gain of each step of 4, so the floor is never set too low */
		const int g = 4 * k + 3 > 82 ? 82 : 4 * k + 3;
		if (esp_sdr_rx_set_gain(g) != 0) return;
		floor[k] = quiet_power();
	}
	esp_sdr_rx_set_gain(-1);
	P("hits: floor by gain step, dB:");
	for (int k = 0; k <= 20; k++) P(" %.0f", (double)(10 * log10f(floor[k])));
	P("\n");
	for (int t = 0; t < tries && sdr_console_getc() < 0; t++)
		for (uint32_t s = 1; s <= 4; s++)
			for (int m = 0; m < 3; m++) {
				uint32_t us, pos;
				if (m == 1) *reg = now;
				const int rc = m == 2 ? esp_sdr_probe_tap(cfg, ESP_SDR_RATE_16MSPS, 1024, &b)
						      : esp_sdr_probe_trig(cfg, s, 0, false, 1024, 3000, &b, &us, &pos);
				*reg = was;
				if (rc != 0) { miss[s][m]++; continue; }
				const float db = hit_score(&b, floor);
				int h = 0;
				while (h < 4 && db >= edge[h]) h++;
				hist[s][m][h]++;
			}
	for (int s = 1; s <= 4; s++)
		for (int m = 0; m < 3; m++)
			P("hits T%d %-6s of %d: silent %d | <2 dB %d, <4 %d, <7 %d, <12 %d, more %d\n", s, name[m], tries, miss[s][m], hist[s][m][0],
			  hist[s][m][1], hist[s][m][2], hist[s][m][3], hist[s][m][4]);
}

/* Is lane 23's tick only one 80 MHz cycle wide? Then 16 MS/s sees it in 1 capture of 5, 40 MS/s in 1 of 2 and 80 MS/s always. */
static void tickrate(int captures)
{
	static const enum esp_sdr_rate rate[3] = {ESP_SDR_RATE_16MSPS, ESP_SDR_RATE_40MSPS, ESP_SDR_RATE_80MSPS};
	static const int msps[3] = {16, 40, 80};
	for (int r = 0; r < 3; r++) {
		int with[2] = {0}, rises[2] = {0}, high[2] = {0}, both = 0, gap_min = 1 << 30, gap_max = 0;
		for (int c = 0; c < captures; c++) {
			struct esp_sdr_rx_burst b;
			int n[2] = {0}, last = -1;
			if (esp_sdr_probe_tap(23 | 33 << 6 | 5 << 12, rate[r], 16380, &b) != 0) { P("tickrate: failed\n"); return; }
			for (int j = 65; j < (int)b.count; j++) {
				const uint32_t v = b.words[j], up = v & ~b.words[j - 1];
				high[0] += v >> 5 & 1; high[1] += v >> 12 & 1;
				n[1] += up >> 12 & 1;
				if (!(up >> 5 & 1)) continue;
				n[0]++;
				if (last >= 0 && j - last < gap_min) gap_min = j - last;
				if (last >= 0 && j - last > gap_max) gap_max = j - last;
				last = j;
			}
			for (int i = 0; i < 2; i++) with[i] += n[i] > 0, rises[i] += n[i];
			both += n[0] && n[1];
		}
		P("tickrate %d MS/s, %d captures of %d us: tick in %d (width %.2f samples, every %d-%d), pulse in %d (width %.2f), both in %d\n",
		  msps[r], captures, 16380 / msps[r], with[0], (double)high[0] / (rises[0] ? rises[0] : 1), rises[0] ? gap_min : 0, gap_max, with[1],
		  (double)high[1] / (rises[1] ? rises[1] : 1), both);
	}
}

/* When do lane 23's 1 us tick and lane 33's pulse come? One line per capture with either: its end (us), the ticks in it,
 * and the times of the pulses. */
static void ticks(int captures)
{
	for (int c = 0; c < captures && sdr_console_getc() < 0; c++) {
		struct esp_sdr_rx_burst b;
		if (esp_sdr_probe_tap(23 | 33 << 6 | 5 << 12, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) return;
		const int64_t end = esp_timer_get_time();
		int n = 0, at[8], np = 0;
		for (int j = 9; j < (int)b.count; j++) {
			const uint32_t up = b.words[j] & ~b.words[j - 1];
			n += up >> 5 & 1;
			if ((up >> 12 & 1) && np < 8) at[np++] = j;
		}
		if (!n && !np) continue;
		P("T %lld %d", (long long)end, n);
		for (int k = 0; k < np; k++) P(" %lld", (long long)(end - 1024 + at[k] / 16));
		P("\n");
	}
	P("ticks: done\n");
}

/* An artificial burst: does trigger @p source fire when the gain goes from @p from to @p to 500 us into the wait? */
static void step(uint32_t source, int from, int to, int tries)
{
	struct esp_sdr_rx_burst b;
	uint32_t us, pos;
	int before = 0, fast = 0, slow = 0, never = 0;

	if (from < 0 || to < 0 || to > 82 || esp_sdr_rx_set_gain(from) != 0) { P("step: gains 0-82\n"); return; }
	const float p0 = probe_power(4095);
	esp_sdr_rx_set_gain(to);
	const float p1 = probe_power(4095);
	esp_sdr_rx_set_gain(from);
	esp_sdr_probe_trig_step(to, 500);
	for (int t = 0; t < tries; t++) {
		/* waited_us includes the capture itself: 256 samples = 16 us */
		const int rc = esp_sdr_probe_trig(IQ_LANES, source, 0, false, 256, 1500, &b, &us, &pos);
		if (rc != 0 && rc != -ETIMEDOUT) { P("step: rc %d\n", rc); break; }
		if (rc != 0) never++;
		else if (us < 516) before++;
		else if (us < 566) fast++;
		else slow++;
	}
	esp_sdr_probe_trig_step(-1, 0);
	P("step: source %lu at %lu MHz, gain %d>%d (%.0f>%.0f dB): before %d, within 50 us %d, later %d, never %d\n", (unsigned long)source,
	  (unsigned long)esp_sdr_get_freq(), from, to, (double)(10 * log10f(p0 + .1f)), (double)(10 * log10f(p1 + .1f)), before, fast, slow, never);
}

/* Any four debug lanes side by side: which bits change, how often, and the usual gap between rises. */
static void lanes(char **w, int captures)
{
	const uint32_t s[4] = {strtoul(w[0], NULL, 0) & 63, strtoul(w[1], NULL, 0) & 63, strtoul(w[2], NULL, 0) & 63, strtoul(w[3], NULL, 0) & 63};
	static const int edge[] = {8, 24, 80, 240, 280, 800, 4000};	/* samples: .5 1.5 5 15 17.5 50 250 us */
	int rises[32] = {0}, high[32] = {0}, gap[32][8] = {{0}}, all = 0;
	int *const last = calloc(32, sizeof(int));

	if (!last) return;
	for (int c = 0; c < captures; c++) {
		struct esp_sdr_rx_burst b;
		if (esp_sdr_probe_tap(s[0] | s[1] << 6 | s[2] << 12 | s[3] << 18, ESP_SDR_RATE_16MSPS, 16380, &b) != 0) break;
		for (int i = 0; i < 32; i++) last[i] = -1;
		for (int j = 9; j < (int)b.count; j++, all++) {
			const uint32_t v = b.words[j], up = v & ~b.words[j - 1];
			if (v) for (int i = 0; i < 32; i++) high[i] += v >> i & 1;
			for (int i = 0; up && i < 32; i++) {
				if (!(up >> i & 1)) continue;
				rises[i]++;
				if (last[i] >= 0) {
					int h = 0;
					while (h < 7 && j - last[i] >= edge[h]) h++;
					gap[i][h]++;
				}
				last[i] = j;
			}
		}
	}
	P("lanes: %.0f ms; per bit: rises, %% high, gaps <.5 <1.5 <5 <15 <17.5 <50 <250 more us\n", all / 16000.0);
	for (int i = 0; i < 32; i++) {
		if (!rises[i]) continue;
		P("  lane %lu bit %d: %d, %.2f%%,", (unsigned long)s[i / 8], i % 8, rises[i], 100.0 * high[i] / all);
		for (int h = 0; h < 8; h++) P(" %d", gap[i][h]);
		P("\n");
	}
	free(last);
}

/* How long after a burst's power rises does trigger @p source fire? Ring captures, 1 us slices, fixed gain needed. A rise is
 * 10 dB over the floor after 8 us of quiet; the latest one before the trigger counts. */
static void lag(uint32_t source, int tries)
{
	enum { count = 4096, len = 16, slices = count / len };
	static const int edge[] = {2, 4, 8, 12, 16, 24, 32, 64, 128};
	const float limit = 10 * quiet_power();
	int hist[10] = {0}, used = 0, none = 0;

	for (int t = 0; t < tries; t++) {
		struct esp_sdr_rx_burst b;
		uint32_t us, pos;
		if (esp_sdr_probe_trig(IQ_LANES, source, 0, true, count, 20000, &b, &us, &pos) != 0 || us < 300) continue;
		used++;
		int rise = -1, quiet = 0;
		for (int s = 0; s < slices; s++) {	/* oldest first */
			float si = 0, sq = 0, p = 0;
			for (int j = 0; j < len; j++) {
				const uint32_t v = b.words[(pos + (uint32_t)(s * len + j)) & (count - 1)];
				const float x = esp_sdr_rx_i(v), y = esp_sdr_rx_q(v);
				si += x; sq += y; p += x * x + y * y;
			}
			p = p / len - (si * si + sq * sq) / (len * len);
			if (p < limit) quiet++;
			else {
				if (quiet >= 8) rise = s;
				quiet = 0;
			}
		}
		if (rise < 0 || quiet >= 8) { none++; continue; }
		int h = 0;
		while (h < 9 && slices - rise >= edge[h]) h++;
		hist[h]++;
	}
	P("lag: source %lu, %d used, %d with no burst on; us since the rise: <2 %d, <4 %d, <8 %d, <12 %d, <16 %d, <24 %d, <32 %d, <64 %d, "
	  "<128 %d, more %d\n", (unsigned long)source, used, none, hist[0], hist[1], hist[2], hist[3], hist[4], hist[5], hist[6], hist[7],
	  hist[8], hist[9]);
}

/* Which events fire hardware trigger @p source, and the mean power around them in 32 slices of 8 us, oldest first.
 * With ring the engine records all the time and stops @p delay after the trigger: the slices before that are history. */
static void trig(uint32_t source, uint32_t delay, bool ring, int tries)
{
	enum { count = 4096, slices = 32, len = count / slices };
	struct esp_sdr_rx_burst b;
	float slice[slices] = {0};
	uint32_t us, pos, us_sum = 0;
	int fired = 0, used = 0;

	for (int t = 0; t < tries; t++) {
		const int rc = esp_sdr_probe_trig(IQ_LANES, source, delay, ring, count, 20000, &b, &us, &pos);
		if (rc == -ETIMEDOUT) continue;
		if (rc != 0) { P("trig: rc %d\n", rc); return; }
		fired++; us_sum += us;
		if (ring && us < 300) continue;	/* the ring was not full yet */
		used++;
		const uint32_t from = ring ? pos & (count - 1) : 0;
		for (int s = 0; s < slices; s++) {
			float si = 0, sq = 0, p = 0;
			for (int j = 0; j < len; j++) {
				const uint32_t v = b.words[(from + (uint32_t)(s * len + j)) & (count - 1)];
				const float x = esp_sdr_rx_i(v), y = esp_sdr_rx_q(v);
				si += x; sq += y; p += x * x + y * y;
			}
			p = p / len - (si * si + sq * sq) / (len * len);
			slice[s] += 10 * log10f(p > .1f ? p : .1f);
		}
	}
	P("trig %lu delay %lu ring %d: %d of %d, mean %lu us, dB per 8 us:", (unsigned long)source, (unsigned long)delay,
	  ring, fired, tries, (unsigned long)(fired ? us_sum / fired : 0));
	for (int s = 0; s < slices && used; s++) P(" %.0f", (double)(slice[s] / used));
	P("\n");
}

/* The receiver's channel-busy counters (libphy's phy_set_cca_cnt, phy_get_cca_cnt): a window, two counts, a done flag. */
static void busy(uint32_t window, int n)
{
	volatile uint32_t *ctrl = (volatile uint32_t *)0x6001d058, *a = (volatile uint32_t *)0x6001d05c, *b = (volatile uint32_t *)0x6001d060;

	if (window == 0 || window >= BIT(27)) { P("busy: window 1 to %lu\n", (unsigned long)(BIT(27) - 1)); return; }
	for (int k = 0; k < n; k++) {
		*ctrl = (*ctrl & 0xe0000000U) | window;
		*ctrl |= 0x18000000U;
		const int64_t t0 = esp_timer_get_time();
		while (!(*a & BIT(27)) && esp_timer_get_time() - t0 < 1000000) {
		}
		const int64_t us = esp_timer_get_time() - t0;
		const uint32_t c0 = *a, c1 = *b & (BIT(27) - 1);
		P("busy: %s %lld us, %lu (%.1f%%) %lu (%.1f%%) of %lu\n", c0 & BIT(27) ? "done" : "TIMEOUT", (long long)us,
		  (unsigned long)(c0 & (BIT(27) - 1)), 100.0 * (c0 & (BIT(27) - 1)) / window, (unsigned long)c1, 100.0 * c1 / window,
		  (unsigned long)window);
	}
	*ctrl &= 0xe0000000U;
}

float probe_power(uint32_t len)
{
	struct esp_sdr_probe_est e;
	if (esp_sdr_probe_est(len, 0, &e) != 0) return -1;
	const float n = len + 1, di = e.reg[5] / 64.0f / n, dq = e.reg[6] / 64.0f / n;
	return e.reg[7] * 8.0f / n - di * di - dq * dq;
}

/* A waterfall on the screen until a key: 2400..2484 MHz, or the cell bands above 2320 MHz (2349..2360 and 2618..2690)
 * loaded into the hop table for as long as it runs. Each line is the strongest of 8 sweeps. */
#define SCAN_GAIN 40	/* what app_main.c starts the scanner with */
#define SCAN_LPF 0
static void waterfall(bool cells)
{
	enum { per_line = 8, settle_us = 30, len = 2047 };
	struct esp_sdr_probe_hop h;
	uint16_t mhz[UI_FALL_COLS];
	const uint32_t was = esp_sdr_get_freq();
	int rc = 0, lines = 0;
	float floor_db = 99, sum[UI_FALL_COLS] = {0};

	for (int i = 0; i < UI_FALL_COLS; i++) {
		mhz[i] = (uint16_t)(!cells ? 2400 + i : i < 12 ? 2349 + i : 2606 + i);
		if (cells && rc == 0) rc = esp_sdr_set_freq(mhz[i]);
		if (cells && rc == 0) rc = esp_sdr_probe_hop_load((uint32_t)i, mhz[i]);
	}
	if (rc == 0) rc = esp_sdr_set_freq(2440);	/* off the 5/6 divider */
	if (rc == 0) rc = esp_sdr_rx_set_lpf(ESP_SDR_RX_LPF_MAX);
	if (rc == 0) rc = esp_sdr_rx_set_gain(50);
	P("fall: %d - %d MHz on the screen, any key stops\n", mhz[0], mhz[UI_FALL_COLS - 1]);
	ui_fall_axis(mhz);
	while (sdr_console_getc() >= 0) { /* what is left of the command line */
	}
	ui_state(UI_FALL);
	const int64_t t0 = sdr_uptime_ms();
	while (rc == 0 && sdr_console_getc() < 0) {
		float top[UI_FALL_COLS] = {0};
		uint8_t db[UI_FALL_COLS];
		for (int k = 0; k < per_line && rc == 0; k++)
			for (int i = 0; i < UI_FALL_COLS && rc == 0; i++) {
				rc = esp_sdr_probe_hop(2400U + i, &h);
				sdr_busy_wait_us(settle_us);
				const float p = rc == 0 ? probe_power(len) : 0;
				if (p < 0) rc = -1;
				if (p > top[i]) top[i] = p;
			}
		float low = 99;
		for (int i = 0; i < UI_FALL_COLS; i++) {
			top[i] = 10 * log10f(top[i] > .1f ? top[i] : .1f);
			if (top[i] < low) low = top[i];
		}
		if (low < floor_db) floor_db = low;	/* the quietest line so far is black */
		for (int i = 0; i < UI_FALL_COLS; i++) {
			const float v = top[i] - floor_db;
			sum[i] += top[i];
			db[i] = (uint8_t)(v < 0 ? 0 : v > 99 ? 99 : v);
		}
		if (rc == 0) ui_fall_row(db), lines++;
		if (lines % 32 == 0) vTaskDelay(1);	/* let the idle task run */
	}
	ui_state(UI_IDLE);
	P("fall: rc %d, %d lines in %lld ms, floor %.1f dB\n", rc, lines, (long long)(sdr_uptime_ms() - t0), (double)floor_db);
	for (int i = 0; i < UI_FALL_COLS && lines > 0; i++)	/* the average line, to check the picture against */
		P("%d:%.0f%s", mhz[i], (double)(sum[i] / lines), i % 17 == 16 ? "\n" : " ");
	for (uint32_t i = 0; cells && i < UI_FALL_COLS; i++) (void)esp_sdr_probe_hop_load(i, 0);
	(void)esp_sdr_rx_set_gain(SCAN_GAIN);
	(void)esp_sdr_rx_set_lpf(SCAN_LPF);
	(void)esp_sdr_set_freq(was);
}

bool probe_cmd(char **w, int n)
{
	if (!strcmp(w[0], "tune") && n == 2) P("tune: %d\n", esp_sdr_set_freq((uint32_t)atoi(w[1])));
	else if (!strcmp(w[0], "tap") && n >= 2)
		tap(strtoul(w[1], NULL, 16), n > 2 ? (enum esp_sdr_rate)atoi(w[2]) : ESP_SDR_RATE_80MSPS, true);
	else if (!strcmp(w[0], "tapall"))
		for (uint32_t k = 0; k < 64; k += 4)
			tap(k | (k + 1) << 6 | (k + 2) << 12 | (k + 3) << 18, ESP_SDR_RATE_80MSPS, false);
	else if (!strcmp(w[0], "est") && n >= 2) est(strtoul(w[1], NULL, 0), n > 2 ? atoi(w[2]) : 0);
	else if (!strcmp(w[0], "trace") && n == 3) trace(atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "mux")) mux();
	else if (!strcmp(w[0], "ab") && n == 3) ab(strtoul(w[1], NULL, 16), atoi(w[2]));
	else if (!strcmp(w[0], "words") && n == 3) words(strtoul(w[1], NULL, 10) & 15, atoi(w[2]));
	else if (!strcmp(w[0], "beacons") && n == 2) beacons(atoi(w[1]));
	else if (!strcmp(w[0], "hop") && n == 2) hop((uint32_t)atoi(w[1]));
	else if (!strcmp(w[0], "diagbus")) diag_bus();
	else if (!strcmp(w[0], "fall")) waterfall(n > 1 && !strcmp(w[1], "cells"));
	else if (!strcmp(w[0], "trig") && n == 5) trig((uint32_t)atoi(w[1]), (uint32_t)atoi(w[2]), atoi(w[3]) != 0, atoi(w[4]));
	else if (!strcmp(w[0], "trigbits") && n == 3) trigbits((uint32_t)atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "kinds") && n == 3) kinds((uint32_t)atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "step") && n == 5) step((uint32_t)atoi(w[1]), atoi(w[2]), atoi(w[3]), atoi(w[4]));
	else if (!strcmp(w[0], "lanes") && n == 6) lanes(w + 1, atoi(w[5]));
	else if (!strcmp(w[0], "cp") && n == 2) cp(atoi(w[1]));
	else if (!strcmp(w[0], "thr") && n == 6) thr(strtoul(w[1], NULL, 16), atoi(w[2]), atoi(w[3]), atoi(w[4]), atoi(w[5]));
	else if (!strcmp(w[0], "hits") && n == 3) hits(atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "tickrate") && n == 2) tickrate(atoi(w[1]));
	else if (!strcmp(w[0], "ticks") && n == 2) ticks(atoi(w[1]));
	else if (!strcmp(w[0], "lag") && n == 3) lag((uint32_t)atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "bursts") && n >= 2) bursts(atoi(w[1]), n > 2 ? (float)atof(w[2]) : 10);
	else if (!strcmp(w[0], "notch") && n == 2) notch(atoi(w[1]));
	else if (!strcmp(w[0], "busy") && n == 3) busy(strtoul(w[1], NULL, 0), atoi(w[2]));
	else if (!strcmp(w[0], "packets") && n == 2) packets(atoi(w[1]));
	else if (!strcmp(w[0], "settle") && n == 4) settle((uint32_t)atoi(w[1]), (uint32_t)atoi(w[2]), atoi(w[3]));
	else if (!strcmp(w[0], "sweep") && n == 3) sweep((uint32_t)atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "levels") && n == 2) levels(atoi(w[1]));
	else if (!strcmp(w[0], "hopload") && n == 2) P("hopload: %d\n", esp_sdr_probe_hop_load(84, (uint32_t)atoi(w[1])));
	else if (!strcmp(w[0], "corr") && n == 4) corr(atoi(w[1]), atoi(w[2]), atoi(w[3]) > 0 ? atoi(w[3]) : 1);
	else return false;
	return true;
}
