/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Console side of the receive-only hardware experiments (esp_sdr_probe.h). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr_probe.h>

#include "probe.h"
#include "sdr_os.h"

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
	else if (!strcmp(w[0], "corr") && n == 4) corr(atoi(w[1]), atoi(w[2]), atoi(w[3]) > 0 ? atoi(w[3]) : 1);
	else return false;
	return true;
}
