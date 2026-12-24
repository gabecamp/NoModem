/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them; console commands on the "scan" task (core 1). */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "board_xtal.h"
#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "probe.h"
#include "scan.h"
#include "ui.h"
#include "sdr_os.h"

#define SCAN_CORE 1
#define P sdr_console_printf

static const char build_stamp[] = LTE_BUILD_STAMP;
static struct cell *g_cells;	/* SCAN_CELLS_MAX of them, in PSRAM: 5 KB less of the small internal heap (the PSS and decoder buffers need it) */
static int g_n = -1;		/* cells of the last scan, -1: none yet */
static bool g_stored;		/* the crystal value came from NVS */
static int g_start_rc = -1;	/* scan_task's start: 0 once the radio and the scan buffers are up */

/* Every FDD band the radio reaches (1840-2780 MHz), as kHz ranges. */
static const int32_t all_ranges[][2] = {
	{1840000, 1880000}, {1930000, 2020000}, {2110000, 2200000}, {2350000, 2360000}, {2620000, 2690000},
};

static int32_t mhz_to_khz(const char *s) { return (int32_t)lroundf(strtof(s, NULL) * 10.0f) * 100; }

/* After a scan: the crystal measured again on the strongest cell; stored when new or off by more than the tolerance
 * (cells drift a little). Flash is written here, with the radio idle. */
static void calibrate(void)
{
	enum { tolerance_ppb = 1000 };
	int32_t ppb, stored;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	if (labs(ppb) > SCAN_XTAL_MAX_PPB) {
		ui_error("xtal %ld ppb out of range", (long)ppb);
		P("crystal: %ld ppb is beyond +-%d ppm: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	const bool have = board_xtal_load(&stored) == 0;
	const bool store = !have || labs(stored - ppb) > tolerance_ppb;
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci);
	if (!store) {
		P(", stored %ld ppb is within %d ppb: kept\n", (long)stored, tolerance_ppb);
		ppb = stored;
	} else {
		g_stored = board_xtal_store(ppb) == 0;
		if (!g_stored) ui_error("xtal NOT stored (NVS error)");
		P("%s\n", g_stored ? ", stored" : ", NOT stored (NVS error)");
	}
	(void)esp_sdr_set_freq_corr_ppb(ppb);
	ui_xtal(ppb);
}

/* scan | scan <band> | scan <from MHz> <to MHz> */
static void cmd_scan(char **w, int n)
{
	int32_t r[1][2];
	const int32_t (*ranges)[2] = all_ranges;
	int count = sizeof(all_ranges) / sizeof(all_ranges[0]);
	if (n == 3) {
		r[0][0] = mhz_to_khz(w[1]);
		r[0][1] = mhz_to_khz(w[2]);
		ranges = (const int32_t (*)[2])r, count = 1;
	} else if (n == 2) {
		const int band = atoi(w[1]);
		r[0][0] = r[0][1] = 0;
		for (int32_t k = 1840000; k <= 2780000; k += 100)
			if (scan_band(k) == band) {
				if (!r[0][0]) r[0][0] = k;
				r[0][1] = k;
			}
		if (!r[0][0]) {
			P("scan: band %d is not an FDD band this radio reaches\n", band);
			return;
		}
		ranges = (const int32_t (*)[2])r, count = 1;
	}
	ui_state(UI_SCAN);
	g_n = scan_run(ranges, count, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	scan_print(g_cells, g_n);
	calibrate();
	ui_state(UI_IDLE);
}

/* xtal: show stored crystal; xtal set <ppb>: store and apply; xtal clear: forget it. */
static void cmd_xtal(char **w, int n)
{
	int32_t ppb;
	if (n == 2 && !strcmp(w[1], "clear")) {
		g_stored = false;
		(void)esp_sdr_set_freq_corr_ppb(0); /* a wrong value typed by hand must not spoil the next scan */
		P("xtal: %s\n", board_xtal_clear() == 0 ? "cleared; the next scan measures it again" : "clear failed");
	} else if (n == 3 && !strcmp(w[1], "set")) {
		char *end;
		const long v = strtol(w[2], &end, 10);
		if (end == w[2] || *end || v < -ESP_SDR_FREQ_CORR_MAX_PPB || v > ESP_SDR_FREQ_CORR_MAX_PPB) {
			P("xtal: give a whole number within +-%d ppb\n", ESP_SDR_FREQ_CORR_MAX_PPB);
		} else if (board_xtal_store((int32_t)v) != 0) {
			P("xtal: NOT stored (NVS error)\n");
		} else {
			g_stored = true;
			ui_xtal((int32_t)v);
			(void)esp_sdr_set_freq_corr_ppb((int32_t)v);
			P("xtal: %ld ppb (stored)\n", v);
		}
	} else if (n == 1) {
		if (board_xtal_load(&ppb) == 0)
			P("xtal: %ld ppb (stored)\n", (long)ppb);
		else
			P("xtal: nothing stored yet; a scan that finds a cell measures it\n");
	} else {
		P("usage: xtal [set <ppb> | clear]\n");
	}
}

/* The commands that need the radio or the scan buffers (scan_init). */
static bool needs_radio(const char *c)
{
	return !strcmp(c, "scan") || !strcmp(c, "lock") || !strcmp(c, "selftest") || !strcmp(c, "diag") ||
	       !strcmp(c, "gain") || !strcmp(c, "power") ||
	       !strcmp(c, "tune") || !strcmp(c, "tap") || !strcmp(c, "tapall") || !strcmp(c, "est") || !strcmp(c, "trace") || !strcmp(c, "mux") ||
	       !strcmp(c, "ab") || !strcmp(c, "words") || !strcmp(c, "beacons") || !strcmp(c, "hop") ||
	       !strcmp(c, "diagbus") || !strcmp(c, "corr") || !strcmp(c, "settle") ||
	       !strcmp(c, "sweep") || !strcmp(c, "levels") || !strcmp(c, "hopload") || !strcmp(c, "fall") || !strcmp(c, "packets") || !strcmp(c, "busy") || !strcmp(c, "trig") || !strcmp(c, "trigbits") ||
	       !strcmp(c, "bursts") || !strcmp(c, "kinds") || !strcmp(c, "lag") || !strcmp(c, "cp") || !strcmp(c, "ticks") || !strcmp(c, "thr") || !strcmp(c, "hits") || !strcmp(c, "tickrate") || !strcmp(c, "step") || !strcmp(c, "lanes") || !strcmp(c, "notch");
}

static bool run(char **w, int n)
{
	if (g_start_rc != 0 && needs_radio(w[0])) { /* a failed start leaves the buffers NULL: say so, don't crash */
		P("%s: not available, the start failed (%d); see the lines printed after reset\n", w[0], g_start_rc);
		return true;
	}
	if (!strcmp(w[0], "scan") && n <= 3) cmd_scan(w, n);
	else if (!strcmp(w[0], "lock") && (n == 2 || n == 3))
	{
		ui_state(UI_LOCK);
		scan_lock(mhz_to_khz(w[1]), n == 3 ? atoi(w[2]) : -1, g_stored ? 3 : CS_SHIFTS_WIDE);
		ui_state(UI_IDLE);
	}
	else if (!strcmp(w[0], "xtal")) cmd_xtal(w, n);
	else if (!strcmp(w[0], "ui") && ui_cmd(w, n)) {
	}
	else if (!strcmp(w[0], "selftest")) {
		ui_state(UI_SELFTEST);
		scan_selftest();
		ui_state(UI_IDLE);
	}
	else if (!strcmp(w[0], "diag") && n == 2) { /* one raster point, every step printed; the crystal is not stored */
		const int32_t k = mhz_to_khz(w[1]), r[1][2] = {{k, k}};
		ui_state(UI_SCAN);
		scan_diag = 1;
		P("diag: ppb %ld\n", (long)esp_sdr_get_freq_corr_ppb());
		g_n = scan_run(r, 1, CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
		scan_diag = 0;
		ui_state(UI_IDLE);
		scan_print(g_cells, g_n);
	}
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
	else if (probe_cmd(w, n)) {
	}
	else if (!strcmp(w[0], "power")) {
		int32_t raw;
		int ret = esp_sdr_rx_power_raw(&raw);

		if (ret == 0) P("power: %ld raw (librftest get_iq_est_pwr, not dBm)\n", (long)raw);
		else P("power: failed (%d)\n", ret);
	}
	else if (!strcmp(w[0], "ppb") && n == 2) P("ppb %s: %d\n", w[1], esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "heap"))
		P("heap int_free=%u int_min=%u int_largest=%u psram_free=%u stack_unused=%u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)uxTaskGetStackHighWaterMark(NULL));
	else return false;
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void scan_task(void *arg)
{
	(void)arg;
	P("cell_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	/* The decoders' 27 KB work arena first, while the internal heap is still in one piece. */
	g_cells = heap_caps_calloc(SCAN_CELLS_MAX, sizeof(*g_cells), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	int rc = g_cells ? pusch_arena_init() : -ENOMEM;
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(60); /* 40 missed every cell in a shielded box; in the open try "gain 40" */
	if (rc == 0) rc = scan_init();
	g_start_rc = rc;
	ui_init();	/* after the radio and scan buffers: they need the internal RAM first */
	if (g_stored) ui_xtal(ppb);
	if (rc != 0) ui_error("start failed (%d)", rc);
	if (rc != 0) P("cell_scan: start failed (%d)\n", rc);
	else P("cell_scan: ready; crystal %ld ppb (%s). Commands: scan [band | from to], lock <MHz> [PCI], "
	       "xtal [set <ppb> | clear], selftest, diag <MHz>, power, fall, bursts <s>\n", (long)ppb, g_stored ? "stored" : "not measured yet");
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(scan_task, "scan", 16384, NULL, 5, NULL, SCAN_CORE) != pdPASS)
		P("cell_scan: no memory for the task\n");
}
