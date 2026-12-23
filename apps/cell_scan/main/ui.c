/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan's screen UI (ui.h). An ST7789 panel over esp_lcd, drawn as text strips: every line of the display is a
 * string with a colour per character, kept as the last drawn copy; a line is rendered into one small DMA buffer and
 * pushed only when its text or colours changed. No frame buffer, no LVGL: the UI costs about 12 KB of internal RAM
 * and none of the PSRAM the SIB1 decoder uses. The display task runs at priority 1 on core 0, the scan's task runs
 * on core 1: the scan only stores numbers into g (ui_* below) and never waits for the display. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"

#include "font5x7.h"
#include "scan.h"
#include "sdr_os.h"
#include "ui.h"

#ifdef CONFIG_CELL_SCAN_UI

#define P sdr_console_printf

/* The panel: 172 x 320 portrait glass used sideways (320 x 172). */
#define LCD_W 320
#define LCD_H 172
#define LCD_HOST SPI2_HOST
#define PIN_MOSI CONFIG_CELL_SCAN_UI_MOSI
#define PIN_SCLK CONFIG_CELL_SCAN_UI_SCLK
#define PIN_CS CONFIG_CELL_SCAN_UI_CS
#define PIN_DC CONFIG_CELL_SCAN_UI_DC
#define PIN_RST CONFIG_CELL_SCAN_UI_RST
#define PIN_BL CONFIG_CELL_SCAN_UI_BL
#define PIN_BTN CONFIG_CELL_SCAN_UI_BUTTON
#define UI_CORE 0
#define UI_CELLS 8	/* cells kept (strongest first), 5 are shown */
#define ROWS_CELLS 5
#define XM 4		/* left and right text margin, pixels */
#define COLMAX 40
#define HOLD_MS 800	/* hold: scan (all ranges) or stop */
#define LOCK_MS 2500	/* long hold: lock the strongest cell */

/* Colours: near-black, Division Orange, teal, magenta (RGB565, sent high byte first). */
#define RGB(r, g, b) __builtin_bswap16((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
enum { A_BG, A_TXT, A_DIM, A_ORG, A_TEAL, A_MAG };
static const uint16_t pal[] = {
	[A_BG] = RGB(0x08, 0x08, 0x0A), [A_TXT] = RGB(0xD2, 0xD2, 0xD8), [A_DIM] = RGB(0x6C, 0x6C, 0x78),
	[A_ORG] = RGB(0xFF, 0x7F, 0x00), [A_TEAL] = RGB(0x1F, 0xD1, 0xC4), [A_MAG] = RGB(0xE8, 0x3C, 0xC8),
};

/* ---- what the scan tells us (written under a spinlock by whoever calls ui_*, read by the display task) ---- */
struct row {
	int32_t khz;
	int pci, band;
	float sig, snr;
	char plmn[8];
};
struct data {
	enum ui_state state;
	int32_t khz;
	int done, total;
	uint32_t t0_s;	/* uptime second the sweep started */
	struct row cell[UI_CELLS];
	int ncells;
	bool have_ppb;
	int32_t ppb;
	char err[44];
	bool lock_found;
	float lock_sig, lock_snr;
	int lock_pci;
	bool st_done;
	int st_cells, st_wrong, st_phantoms;
};
/* The UI's state lives in PSRAM, allocated by ui_init() after the radio and scan buffers: the scan needs a 27 KB and a 16 KB
 * block of the small internal heap, and the UI's statics would eat into it. */
static struct data *gp;
#define g (*gp)
static volatile uint32_t g_seq;	/* odd while g is being written */
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static bool g_up;		/* the display task runs */

#define W_BEGIN() do { portENTER_CRITICAL(&g_mux); g_seq++; __sync_synchronize(); } while (0)
#define W_END() do { __sync_synchronize(); g_seq++; portEXIT_CRITICAL(&g_mux); } while (0)

static bool snapshot(struct data *out)
{
	for (int i = 0; i < 4; i++) {
		const uint32_t s = g_seq;
		if (s & 1U) continue;
		__sync_synchronize();
		memcpy(out, &g, sizeof(*out));
		__sync_synchronize();
		if (g_seq == s) return true;
	}
	return false;
}

void ui_state(enum ui_state s)
{
	if (!g_up) return;
	W_BEGIN();
	g.state = s;
	if (s == UI_SCAN) g.done = 0, g.st_done = false, g.t0_s = (uint32_t)(esp_timer_get_time() / 1000000);
	if (s == UI_SELFTEST) g.st_done = false;
	if (s == UI_LOCK) g.lock_found = false;
	W_END();
}

void ui_progress(int32_t khz, int done, int total)
{
	if (!g_up) return;
	W_BEGIN();
	g.khz = khz, g.done = done, g.total = total;
	W_END();
}

void ui_cells_clear(void)
{
	if (!g_up) return;
	W_BEGIN();
	g.ncells = 0;
	W_END();
}

void ui_cell(const struct cell *c)
{
	if (!g_up) return;
	struct row r = {.khz = c->khz, .pci = c->pci, .band = c->sib1 && c->si.band < 64 ? c->si.band : c->band,
			.sig = c->signal_db, .snr = c->snr_db};
	if (c->sib1 && c->si.nplmn > 0)
		snprintf(r.plmn, sizeof(r.plmn), "%03d/%0*d", c->si.plmn[0].mcc, c->si.plmn[0].mnc_digits ? c->si.plmn[0].mnc_digits : 2,
			 c->si.plmn[0].mnc);
	else
		strcpy(r.plmn, "-");
	W_BEGIN();
	int i = 0;
	while (i < g.ncells && !(g.cell[i].khz == r.khz && g.cell[i].pci == r.pci)) i++;
	if (i == g.ncells) {
		if (g.ncells < UI_CELLS) g.ncells++;
		else if (r.sig <= g.cell[UI_CELLS - 1].sig) i = -1; /* weaker than all of the kept ones */
		else i = UI_CELLS - 1;
	}
	if (i >= 0) {
		g.cell[i] = r;
		for (; i > 0 && g.cell[i].sig > g.cell[i - 1].sig; i--) { /* strongest first */
			const struct row t = g.cell[i];
			g.cell[i] = g.cell[i - 1];
			g.cell[i - 1] = t;
		}
		for (; i < g.ncells - 1 && g.cell[i].sig < g.cell[i + 1].sig; i++) {
			const struct row t = g.cell[i];
			g.cell[i] = g.cell[i + 1];
			g.cell[i + 1] = t;
		}
	}
	W_END();
}

void ui_lock(int pci, float signal_db, float snr_db, bool found)
{
	if (!g_up) return;
	W_BEGIN();
	g.lock_found = found, g.lock_pci = pci, g.lock_sig = signal_db, g.lock_snr = snr_db;
	W_END();
}

void ui_xtal(int32_t ppb)
{
	if (!g_up) return;
	W_BEGIN();
	g.have_ppb = true, g.ppb = ppb;
	W_END();
}

void ui_error(const char *fmt, ...)
{
	if (!g_up) return;
	char t[sizeof(g.err)];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(t, sizeof(t), fmt, ap);
	va_end(ap);
	W_BEGIN();
	memcpy(g.err, t, sizeof(t));
	W_END();
}

void ui_selftest(int cells, int wrong, int phantoms)
{
	if (!g_up) return;
	W_BEGIN();
	g.st_done = true, g.st_cells = cells, g.st_wrong = wrong, g.st_phantoms = phantoms;
	W_END();
}

/* The waterfall: a ring of lines in PSRAM, one writer (the scan task), one reader (the display task). */
#define FALL_Y 21		/* below the header line */
#define FALL_H 128		/* one pixel row per line, newest on top */
#define FALL_RING 256		/* twice what is shown: the writer never reaches a line being drawn */
#define FALL_X0 XM
#define FALL_W (LCD_W - 2 * XM)
static uint8_t (*fall)[UI_FALL_COLS];
static volatile uint32_t fall_n;	/* lines written since the axis was set */
static uint16_t *fall_mhz;	/* UI_FALL_COLS of them */

void ui_fall_axis(const uint16_t *mhz)
{
	if (!g_up) return;
	fall_n = 0;
	memcpy(fall_mhz, mhz, UI_FALL_COLS * sizeof(*mhz));
}

void ui_fall_row(const uint8_t *db)
{
	if (!g_up) return;
	memcpy(fall[fall_n % FALL_RING], db, UI_FALL_COLS);
	__sync_synchronize();
	fall_n++;
}

/* ---- the console: the BOOT button types commands, ahead of the USB console's own input ---- */
static char inj[48];
static volatile uint32_t inj_r, inj_w;

static void inject(const char *s)
{
	for (; *s && inj_w - inj_r < sizeof(inj); s++) inj[inj_w++ % sizeof(inj)] = *s;
}

int __real_sdr_console_getc(void);
int __wrap_sdr_console_getc(void) /* link flag --wrap=sdr_console_getc (CMakeLists.txt) */
{
	if (inj_r != inj_w) return (unsigned char)inj[inj_r++ % sizeof(inj)];
	return __real_sdr_console_getc();
}

/* ---- the screen ---- */
static esp_lcd_panel_handle_t panel;
static SemaphoreHandle_t dma_done;
#define BAND 8	/* rows per DMA transfer: the strip is 5 KB, which fits the heap the scan leaves */
static uint16_t *strip;	/* LCD_W x BAND pixels, DMA-capable internal RAM; every strip is written in full before it is sent */

static bool on_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ev, void *ctx)
{
	BaseType_t woken = pdFALSE;
	(void)io, (void)ev, (void)ctx;
	xSemaphoreGiveFromISR(dma_done, &woken);
	return woken == pdTRUE;
}

/* Panel orientation and colour switches: the Kconfig values at start, changeable at run time (`ui inv|bgr|mx|my 0|1`). */
static int opt_inv = CONFIG_CELL_SCAN_UI_INVERT, opt_bgr = CONFIG_CELL_SCAN_UI_BGR;
static int opt_mx = CONFIG_CELL_SCAN_UI_MIRROR_X, opt_my = CONFIG_CELL_SCAN_UI_MIRROR_Y;
static int opt_gx = 0, opt_gy = 34;	/* gap: the visible window inside the controller's 240 x 320 memory (landscape) */

static void panel_apply(void)
{
	(void)esp_lcd_panel_invert_color(panel, opt_inv);
	(void)esp_lcd_panel_swap_xy(panel, true);
	(void)esp_lcd_panel_mirror(panel, opt_mx, opt_my);
	(void)esp_lcd_panel_set_gap(panel, opt_gx, opt_gy);
}

static int panel_init(void)
{
	const spi_bus_config_t bus = {.mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK,
				      .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = LCD_W * BAND * 2};
	esp_err_t e = spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);
	if (e != ESP_OK) return e;
	esp_lcd_panel_io_handle_t io;
	const esp_lcd_panel_io_spi_config_t ioc = {.cs_gpio_num = PIN_CS, .dc_gpio_num = PIN_DC, .spi_mode = 0,
						   .pclk_hz = CONFIG_CELL_SCAN_UI_SPI_MHZ * 1000 * 1000, .trans_queue_depth = 2,
						   .on_color_trans_done = on_done, .lcd_cmd_bits = 8, .lcd_param_bits = 8};
	e = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &ioc, &io);
	if (e != ESP_OK) return e;
	const esp_lcd_panel_dev_config_t pc = {.rgb_ele_order = opt_bgr ? LCD_RGB_ELEMENT_ORDER_BGR : LCD_RGB_ELEMENT_ORDER_RGB,
					       .bits_per_pixel = 16, .reset_gpio_num = PIN_RST};
	e = esp_lcd_new_panel_st7789(io, &pc, &panel);
	if (e != ESP_OK) return e;
	(void)esp_lcd_panel_reset(panel);
	(void)esp_lcd_panel_init(panel);
	panel_apply();
	(void)esp_lcd_panel_disp_on_off(panel, true);
	return ESP_OK;
}

/* One text line: a string with a colour per character, at scale 2 (12 x 16 px cells) or 3 (18 x 24). */
struct line {
	uint16_t y, h;
	uint8_t scale;
	char t[COLMAX + 1];
	uint8_t a[COLMAX + 1];
};
#define NLINES 14
static struct line *cur, *shown;
static int nl, cy;		/* lines built so far, next free pixel row */

static int cols(const struct line *l) { return (LCD_W - 2 * XM) / (6 * l->scale); }

/* Next line at scale s (0: a blank filler of s pixels). */
static struct line *add(int s, int pad)
{
	struct line *l = &cur[nl++];
	memset(l, 0, sizeof(*l));
	l->scale = (uint8_t)(s ? s : 1);
	l->h = (uint16_t)(s ? 8 * s : pad);
	l->y = (uint16_t)cy;
	cy += l->h + (s ? 2 : 0);
	memset(l->t, ' ', COLMAX);
	memset(l->a, A_DIM, COLMAX);
	return l;
}

/* printf text at column col, or right-aligned to end at the last column when col < 0, in one colour. */
static void put(struct line *l, int col, uint8_t attr, const char *fmt, ...)
{
	char t[COLMAX + 1];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(t, sizeof(t), fmt, ap);
	va_end(ap);
	const int max = cols(l), n = (int)strlen(t);
	if (col < 0) col = max - n;
	for (int i = 0; i < n && col + i < max; i++)
		if (col + i >= 0) l->t[col + i] = t[i], l->a[col + i] = attr;
}

#define NVIEWS 5
#define V_FALL 3
#define V_CELLS 4
static int view;	/* 0 status, 1 cells, 2 system, 3 waterfall 2.4 GHz, 4 waterfall cell bands */

static void build(const struct data *d, uint32_t up_s)
{
	static const char *const names[] = {"IDLE", "SCAN", "LOCK", "TEST", "FALL"};
	static const uint8_t colours[] = {A_DIM, A_ORG, A_MAG, A_TEAL, A_TEAL};
	struct line *l;
	nl = 0, cy = 0;
	add(0, 3);
	if (view == 0) {
		l = add(3, 0);
		put(l, 0, A_ORG, "NOMODEM");
		put(l, -1, colours[d->state], "%s", names[d->state]);
		l = add(3, 0);
		if (d->khz) {
			const int band = scan_band(d->khz);
			put(l, 0, A_TXT, "%ld.%ld", (long)(d->khz / 1000), (long)(d->khz % 1000 / 100));
			if (band) put(l, -1, A_ORG, "B%d", band);
		} else {
			put(l, 0, A_DIM, "--- MHz");
		}
		l = add(2, 0);	/* progress: scan = raster points done, lock = SNR 0..20 dB */
		{
			const int bar = 18;
			int fill = 0, pct = 0;
			if (d->state == UI_LOCK) {
				pct = d->lock_found ? (int)(d->lock_snr < 0 ? 0 : d->lock_snr > 20 ? 20 : d->lock_snr) * 5 : 0;
				fill = pct * bar / 100;
			} else if (d->total > 0) {
				pct = (int)((int64_t)d->done * 100 / d->total);
				fill = (int)((int64_t)d->done * bar / d->total);
			}
			for (int i = 0; i < bar; i++) put(l, i, i < fill ? (d->state == UI_LOCK ? A_MAG : A_ORG) : A_DIM, "%c", i < fill ? 1 : 2);
			put(l, -1, A_TXT, "%3d%%", pct);
		}
		l = add(2, 0);
		if (d->state == UI_LOCK && d->lock_found)
			put(l, 0, A_MAG, "PCI %d  %.0fdB  SNR %.0f", d->lock_pci, d->lock_sig, d->lock_snr);
		else if (d->state == UI_SELFTEST)
			put(l, 0, A_TEAL, "selftest running");
		else if (d->st_done)
			put(l, 0, d->st_wrong ? A_MAG : A_TEAL, "test %d, %d wrong", d->st_cells, d->st_wrong);
		else
			put(l, 0, A_TEAL, "%d cell%s found", d->ncells, d->ncells == 1 ? "" : "s");
		l = add(2, 0);
		if (d->state == UI_SCAN) {
			const uint32_t e = up_s - d->t0_s;
			put(l, 0, A_ORG, "sweep %02lu:%02lu", (unsigned long)(e / 60), (unsigned long)(e % 60));
		} else {
			put(l, 0, A_DIM, "up %02lu:%02lu:%02lu", (unsigned long)(up_s / 3600), (unsigned long)(up_s / 60 % 60), (unsigned long)(up_s % 60));
		}
		put(l, -1, A_DIM, "1/%d", NVIEWS);
		l = add(2, 0);
		put(l, 0, A_DIM, "tap=page hold=scan all");
	} else if (view == 1) {
		l = add(2, 0);
		put(l, 0, A_ORG, "STRONGEST CELLS");
		put(l, -1, A_DIM, "2/%d", NVIEWS);
		if (d->ncells == 0) {
			l = add(2, 0);
			put(l, 0, A_DIM, "none yet");
		}
		for (int i = 0; i < 3 && i < d->ncells; i++) {
			const struct row *r = &d->cell[i];
			l = add(2, 0);
			put(l, 0, i == 0 ? A_TEAL : A_TXT, "%d %.1f", i + 1, (double)r->khz / 1000.0);
			put(l, -1, A_ORG, "B%d P%d", r->band, r->pci);
			l = add(2, 0);
			put(l, 2, r->snr < 3 ? A_MAG : A_TXT, "%.0fdB snr %.0f", (double)r->sig, (double)r->snr);
			put(l, -1, A_DIM, "%s", r->plmn);
		}
	} else if (view >= V_FALL) {
		l = add(2, 0);
		put(l, 0, A_ORG, view == V_CELLS ? "CELL BANDS" : "WATERFALL");
		if (d->state == UI_FALL && fall_n) {
			const uint8_t *row = fall[(fall_n - 1) % FALL_RING];
			int best = 0;
			for (int i = 1; i < UI_FALL_COLS; i++) if (row[i] > row[best]) best = i;
			put(l, -1, A_TEAL, "%d MHz +%2d", fall_mhz[best], row[best]);
		} else {
			put(l, -1, A_DIM, d->state == UI_IDLE ? "hold=start" : "%s runs", names[d->state]);
		}
		add(0, FALL_Y + FALL_H - cy);	/* fall_draw() paints over this */
		l = add(2, 0);
		if (view == V_CELLS) {		/* 2349..2360 MHz, then 2618..2690 */
			put(l, 0, A_DIM, "2350");
			put(l, 5, A_DIM, "2620");
			put(l, -1, A_DIM, "2690");
		} else {			/* Wi-Fi channel centres: 2412, 2437, 2462 MHz */
			put(l, 2, A_DIM, "ch1");
			put(l, 10, A_DIM, "ch6");
			put(l, 17, A_DIM, "ch11");
		}
	} else {
		l = add(2, 0);
		put(l, 0, A_ORG, "SYSTEM");
		put(l, -1, A_DIM, "3/%d", NVIEWS);
		l = add(2, 0);
		if (d->have_ppb) put(l, 0, A_TEAL, "xtal %+ld ppb", (long)d->ppb);
		else put(l, 0, A_DIM, "xtal not measured");
		l = add(2, 0);
		put(l, 0, d->err[0] ? A_MAG : A_DIM, "%s", d->err[0] ? "last error" : "no errors");
		if (d->err[0]) {
			char t[COLMAX + 1];
			l = add(2, 0);
			snprintf(t, sizeof(t), "%.*s", cols(l), d->err);
			put(l, 0, A_MAG, "%s", t);
			if (strlen(d->err) > (size_t)cols(l)) {
				l = add(2, 0);
				snprintf(t, sizeof(t), "%.*s", cols(l), d->err + cols(l));
				put(l, 0, A_MAG, "%s", t);
			}
		}
		l = add(2, 0);
		if (d->st_done) put(l, 0, d->st_wrong ? A_MAG : A_TEAL, "test %d, %d wrong", d->st_cells, d->st_wrong);
		l = add(2, 0);
		put(l, 0, A_DIM, "hold 2.5s = lock");
	}
	if (cy < LCD_H) add(0, LCD_H - cy);	/* blank filler to the bottom edge */
	for (; nl < NLINES; nl++) memset(&cur[nl], 0, sizeof(cur[nl]));
}

/* Rows r0 .. r0+rows-1 of the line, every pixel of the strip written (background first). */
static void render(const struct line *l, int r0, int rows)
{
	const uint16_t bg = pal[A_BG];
	const int s = l->scale, yo = (l->h - 7 * s) / 2;
	for (int i = 0; i < LCD_W * rows; i++) strip[i] = bg;
	for (int ci = 0; ci < cols(l); ci++) {
		const uint8_t ch = (uint8_t)l->t[ci];
		if (ch == ' ') continue;
		const uint16_t fg = pal[l->a[ci]];
		for (int cx = 0; cx < 5; cx++)
			for (int ry = 0; ry < 7; ry++) {
				bool on;
				if (ch == 1) on = true;				/* filled bar cell */
				else if (ch == 2) on = cx == 0 || cx == 4 || ry == 0 || ry == 6; /* empty bar cell: outline */
				else if (ch >= 0x20 && ch <= 0x7E) on = (font5x7[ch - 0x20][cx] >> ry) & 1;
				else on = false;
				if (!on) continue;
				for (int dy = 0; dy < s; dy++) {
					const int row = yo + ry * s + dy - r0;
					if (row < 0 || row >= rows) continue;
					for (int dx = 0; dx < s; dx++) strip[row * LCD_W + XM + ci * 6 * s + cx * s + dx] = fg;
				}
			}
	}
}

static bool push(int y, int rows)
{
	xSemaphoreTake(dma_done, portMAX_DELAY);	/* the last strip has left the buffer */
	const bool ok = esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_W, y + rows, strip) == ESP_OK;
	if (!ok) xSemaphoreGive(dma_done);
	return ok;
}

static void flush(void)
{
	for (int i = 0; i < NLINES; i++) {
		if (!cur[i].h || !memcmp(&cur[i], &shown[i], sizeof(cur[i]))) continue;
		bool ok = true;
		for (int r0 = 0; r0 < cur[i].h && ok; r0 += BAND) {
			const int rows = cur[i].h - r0 < BAND ? cur[i].h - r0 : BAND;
			xSemaphoreTake(dma_done, portMAX_DELAY);
			xSemaphoreGive(dma_done);	/* (render only after the previous strip is out) */
			render(&cur[i], r0, rows);
			ok = push(cur[i].y + r0, rows);
		}
		if (ok) shown[i] = cur[i];
	}
}

/* dB above the floor to colour: black, teal, orange, near white. */
static uint16_t heat(int db)
{
	static const uint8_t stop[][4] = {{0, 8, 8, 10}, {4, 8, 34, 40}, {14, 31, 209, 196}, {26, 255, 127, 0}, {38, 255, 240, 220}};
	int k = 0;
	if (db >= 38) db = 38;
	while (k < 3 && db > stop[k + 1][0]) k++;
	const int span = stop[k + 1][0] - stop[k][0], f = db - stop[k][0];
	int c[3];
	for (int i = 0; i < 3; i++) c[i] = stop[k][i + 1] + (stop[k + 1][i + 1] - stop[k][i + 1]) * f / span;
	return RGB(c[0], c[1], c[2]);
}

static void fall_draw(void)
{
	static uint32_t drawn;
	const uint32_t n = fall_n;
	if (n == drawn || n == 0) return;
	drawn = n;
	uint16_t lut[39];
	for (int i = 0; i < 39; i++) lut[i] = heat(i);
	for (int y = 0; y < FALL_H; y += BAND) {
		xSemaphoreTake(dma_done, portMAX_DELAY);
		xSemaphoreGive(dma_done);	/* the previous strip is out */
		for (int r = 0; r < BAND; r++) {
			const uint32_t age = (uint32_t)(y + r);
			const uint8_t *row = age < n ? fall[(n - 1 - age) % FALL_RING] : NULL;
			uint16_t *px = strip + r * LCD_W;
			for (int x = 0; x < LCD_W; x++) {
				const int i = x - FALL_X0;
				const int v = row && i >= 0 && i < FALL_W ? row[i * UI_FALL_COLS / FALL_W] : 0;
				px[x] = lut[v > 38 ? 38 : v];
			}
		}
		push(FALL_Y + y, BAND);
	}
}

static void redraw_all(void) { for (int i = 0; i < NLINES; i++) memset(&shown[i], 0xFF, sizeof(shown[i])); }

/* `ui test`: full-screen red, green, blue, white, black, then a 1 px white frame, 1.5 s each (fills the panel, not just the text area). */
static volatile bool test_req;
static void fill_test(void)
{
	static const uint16_t col[] = {RGB(255, 0, 0), RGB(0, 255, 0), RGB(0, 0, 255), RGB(255, 255, 255), RGB(0, 0, 0), RGB(0, 0, 0)};
	for (int c = 0; c < 6; c++) {
		for (int y = 0; y < LCD_H; y += BAND) {
			const int rows = LCD_H - y < BAND ? LCD_H - y : BAND;
			xSemaphoreTake(dma_done, portMAX_DELAY);
			xSemaphoreGive(dma_done);	/* the previous strip is out */
			for (int i = 0; i < LCD_W * rows; i++) strip[i] = col[c];
			if (c == 5) {
				const uint16_t w = RGB(255, 255, 255);
				for (int r = 0; r < rows; r++) strip[r * LCD_W] = w, strip[r * LCD_W + LCD_W - 1] = w;
				if (y == 0) for (int x = 0; x < LCD_W; x++) strip[x] = w;
				if (y + rows == LCD_H) for (int x = 0; x < LCD_W; x++) strip[(rows - 1) * LCD_W + x] = w;
			}
			push(y, rows);
		}
		vTaskDelay(pdMS_TO_TICKS(1500));
	}
	redraw_all();
}

/* `ui` console commands (run from the scan task): inv|bgr|mx|my|gx|gy <n>, test. */
static volatile bool cfg_req;
bool ui_cmd(char **w, int n)
{
	if (!g_up) return false;
	if (n == 2 && !strcmp(w[1], "test")) test_req = true;
	else if (n == 3 && !strcmp(w[1], "view") && atoi(w[2]) >= 0 && atoi(w[2]) < NVIEWS) view = atoi(w[2]), cfg_req = true;
	else if (n == 3) {
		const int v = atoi(w[2]);
		if (!strcmp(w[1], "inv")) opt_inv = v;
		else if (!strcmp(w[1], "bgr")) opt_bgr = v;
		else if (!strcmp(w[1], "mx")) opt_mx = v;
		else if (!strcmp(w[1], "my")) opt_my = v;
		else if (!strcmp(w[1], "gx")) opt_gx = v;
		else if (!strcmp(w[1], "gy")) opt_gy = v;
		else return false;
		cfg_req = true;
	} else if (n == 1) {
		P("ui: inv %d bgr %d mx %d my %d gap %d,%d view %d spi %d MHz\n", opt_inv, opt_bgr, opt_mx, opt_my, opt_gx, opt_gy, view,
		  CONFIG_CELL_SCAN_UI_SPI_MHZ);
	} else return false;
	return true;
}

/* The waterfall page starts `fall` when it opens and stops it when it is left. BOOT button: tap = next page, hold 0.8 s = scan, all ranges (or stop what runs), hold 2.5 s = lock the strongest cell found. */
static void button(const struct data *d, int64_t now_ms)
{
	static bool down;
	static int64_t t0;
	const bool pressed = gpio_get_level(PIN_BTN) == 0;
	if (pressed && !down) down = true, t0 = now_ms;
	if (down && !pressed) {
		down = false;
		const int64_t held = now_ms - t0;
		if (held < 30) return;
		if (held < HOLD_MS) {
			view = (view + 1) % NVIEWS;
			redraw_all();
			if (d->state == UI_FALL) inject("\r");	/* stop the page left */
			if (view >= V_FALL && (d->state == UI_IDLE || d->state == UI_FALL)) inject(view == V_CELLS ? "fall cells\r" : "fall\r");
		} else if (held < LOCK_MS) {
			inject(d->state != UI_IDLE ? "\r" : view == V_CELLS ? "fall cells\r" : view == V_FALL ? "fall\r" : "scan\r");
		} else if (d->state != UI_IDLE) {
			inject("\r");
		} else if (d->ncells > 0) {
			char c[40];
			snprintf(c, sizeof(c), "lock %ld.%ld %d\r", (long)(d->cell[0].khz / 1000), (long)(d->cell[0].khz % 1000 / 100),
				 d->cell[0].pci);
			inject(c);
		} else {
			ui_error("hold: scan first, no cell to lock");
		}
	}
}

static void ui_task(void *arg)
{
	(void)arg;
	P("ui: running on core %d, priority 1\n", xPortGetCoreID());
	for (;;) {
		struct data d;
		const int64_t ms = esp_timer_get_time() / 1000;
		if (cfg_req) {
			cfg_req = false;
			panel_apply();	/* (the colour order is a start-time setting of the panel driver: `bgr` takes a reboot, or use the Kconfig) */
			redraw_all();
		}
		if (test_req) {
			test_req = false;
			fill_test();
		}
		if (snapshot(&d)) {
			button(&d, ms);
			build(&d, (uint32_t)(ms / 1000));
			flush();
			if (view >= V_FALL) fall_draw();
		}
		vTaskDelay(pdMS_TO_TICKS(40));
	}
}

void ui_init(void)
{
	gp = heap_caps_calloc(1, sizeof(*gp), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	cur = heap_caps_calloc(2 * NLINES, sizeof(*cur), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	shown = cur ? cur + NLINES : NULL;
	strip = heap_caps_malloc(LCD_W * BAND * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	dma_done = xSemaphoreCreateBinary();
	fall_mhz = heap_caps_calloc(UI_FALL_COLS, sizeof(*fall_mhz), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	fall = heap_caps_calloc(FALL_RING, sizeof(*fall), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!gp || !cur || !strip || !dma_done || !fall || !fall_mhz) {
		P("ui: no memory for the display, running without it\n");
		return;
	}
	xSemaphoreGive(dma_done);
	const gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_BL, .mode = GPIO_MODE_OUTPUT};
	const gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_BTN, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
	gpio_config(&out);
	gpio_config(&in);
	const int e = panel_init();
	if (e != ESP_OK) {
		P("ui: panel init failed (%d), running without a display\n", e);
		return;
	}
	redraw_all();
	g.state = UI_IDLE;
	g_up = true;
	gpio_set_level(PIN_BL, 1);
	P("ui: ST7789 %dx%d on SPI2 at %d MHz (mosi %d sclk %d cs %d dc %d rst %d bl %d), button gpio %d\n", LCD_W, LCD_H,
	  CONFIG_CELL_SCAN_UI_SPI_MHZ, PIN_MOSI, PIN_SCLK, PIN_CS, PIN_DC, PIN_RST, PIN_BL, PIN_BTN);
	if (xTaskCreatePinnedToCore(ui_task, "ui", 3072, NULL, 1, NULL, UI_CORE) != pdPASS) {
		g_up = false;
		P("ui: no memory for the task\n");
	}
}

#endif /* CONFIG_CELL_SCAN_UI */
