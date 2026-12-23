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
#define COLS 53		/* 320 / 6 */
#define LONG_PRESS_MS 800

/* Colours: near-black, Division Orange, teal, magenta (RGB565, sent high byte first). */
#define RGB(r, g, b) __builtin_bswap16((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
enum { A_BG, A_TXT, A_DIM, A_ORG, A_TEAL, A_MAG };
static const uint16_t pal[] = {
	[A_BG] = RGB(0x0A, 0x0A, 0x0C), [A_TXT] = RGB(0xD2, 0xD2, 0xD8), [A_DIM] = RGB(0x6C, 0x6C, 0x78),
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
	if (s == UI_SCAN) g.done = 0, g.st_done = false;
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
static uint16_t *strip;	/* LCD_W x BAND pixels, DMA-capable internal RAM */

static bool on_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ev, void *ctx)
{
	BaseType_t woken = pdFALSE;
	(void)io, (void)ev, (void)ctx;
	xSemaphoreGiveFromISR(dma_done, &woken);
	return woken == pdTRUE;
}

static int panel_init(void)
{
	const spi_bus_config_t bus = {.mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK,
				      .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = LCD_W * BAND * 2};
	esp_err_t e = spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);
	if (e != ESP_OK) return e;
	esp_lcd_panel_io_handle_t io;
	const esp_lcd_panel_io_spi_config_t ioc = {.cs_gpio_num = PIN_CS, .dc_gpio_num = PIN_DC, .spi_mode = 0,
						   .pclk_hz = 40 * 1000 * 1000, .trans_queue_depth = 2,
						   .on_color_trans_done = on_done, .lcd_cmd_bits = 8, .lcd_param_bits = 8};
	e = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &ioc, &io);
	if (e != ESP_OK) return e;
	const esp_lcd_panel_dev_config_t pc = {.rgb_ele_order = CONFIG_CELL_SCAN_UI_BGR ? LCD_RGB_ELEMENT_ORDER_BGR : LCD_RGB_ELEMENT_ORDER_RGB,
					       .bits_per_pixel = 16, .reset_gpio_num = PIN_RST};
	e = esp_lcd_new_panel_st7789(io, &pc, &panel);
	if (e != ESP_OK) return e;
	(void)esp_lcd_panel_reset(panel);
	(void)esp_lcd_panel_init(panel);
	(void)esp_lcd_panel_invert_color(panel, CONFIG_CELL_SCAN_UI_INVERT);
	(void)esp_lcd_panel_swap_xy(panel, true);
	(void)esp_lcd_panel_mirror(panel, CONFIG_CELL_SCAN_UI_MIRROR_X, CONFIG_CELL_SCAN_UI_MIRROR_Y);
	(void)esp_lcd_panel_set_gap(panel, 0, 34); /* 172 of the controller's 240 columns, centred */
	(void)esp_lcd_panel_disp_on_off(panel, true);
	return ESP_OK;
}

struct line {
	uint16_t y, h;
	uint8_t scale;
	char t[COLS + 1];
	uint8_t a[COLS + 1];
};
enum { L_TITLE, L_FREQ, L_BAR, L_HEAD, L_CELL0, L_SUM = L_CELL0 + ROWS_CELLS, L_XTAL, L_ERR, L_UP, NLINES };
static struct line *cur, *shown;


static void set_geometry(void)
{
	static const struct { uint16_t y, h; uint8_t s; } geo[NLINES] = {
		[L_TITLE] = {2, 16, 2}, [L_FREQ] = {20, 16, 2}, [L_BAR] = {40, 10, 1}, [L_HEAD] = {56, 10, 1},
		[L_SUM] = {118, 10, 1}, [L_XTAL] = {130, 10, 1}, [L_ERR] = {142, 10, 1}, [L_UP] = {154, 10, 1},
	};
	for (int i = 0; i < NLINES; i++) {
		const int k = i >= L_CELL0 && i < L_SUM ? L_HEAD : i;
		cur[i].y = i >= L_CELL0 && i < L_SUM ? (uint16_t)(66 + 10 * (i - L_CELL0)) : geo[k].y;
		cur[i].h = geo[k].h, cur[i].scale = geo[k].s;
	}
}

static void clear_line(struct line *l) { memset(l->t, ' ', COLS), l->t[COLS] = 0, memset(l->a, A_DIM, sizeof(l->a)); }

/* Write printf text at column col (or right-aligned ending at -col when col < 0) with one colour. */
static void put(struct line *l, int col, uint8_t attr, const char *fmt, ...)
{
	char t[COLS + 1];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(t, sizeof(t), fmt, ap);
	va_end(ap);
	const int max = COLS / l->scale, n = (int)strlen(t);
	if (col < 0) col = max + col - n + 1;
	for (int i = 0; i < n && col + i < max; i++)
		if (col + i >= 0) l->t[col + i] = t[i], l->a[col + i] = attr;
}

static void build(const struct data *d, uint32_t up_s)
{
	static const char *const names[] = {"IDLE", "SCANNING", "LOCK", "SELFTEST"};
	static const uint8_t colours[] = {A_DIM, A_ORG, A_MAG, A_TEAL};
	for (int i = 0; i < NLINES; i++) clear_line(&cur[i]);

	put(&cur[L_TITLE], 0, A_ORG, "NOMODEM");
	put(&cur[L_TITLE], -1, colours[d->state], "%s", names[d->state]);

	if (d->khz) {
		const int band = scan_band(d->khz);
		put(&cur[L_FREQ], 0, A_TXT, "%4ld.%ld", (long)(d->khz / 1000), (long)(d->khz % 1000 / 100));
		put(&cur[L_FREQ], 7, A_DIM, "MHz");
		if (band) put(&cur[L_FREQ], 11, A_ORG, "BAND %d", band);
	} else {
		put(&cur[L_FREQ], 0, A_DIM, "---- MHz");
	}

	{ /* progress bar: scan = raster points done, lock = SNR 0..20 dB */
		const int bar = 36;
		int fill = 0, pct = 0;
		if (d->state == UI_LOCK) {
			pct = d->lock_found ? (int)(d->lock_snr < 0 ? 0 : d->lock_snr > 20 ? 20 : d->lock_snr) * 5 : 0;
			fill = pct * bar / 100;
		} else if (d->total > 0) {
			pct = (int)((int64_t)d->done * 100 / d->total);
			fill = (int)((int64_t)d->done * bar / d->total);
		}
		const uint8_t c = d->state == UI_LOCK ? A_MAG : A_ORG;
		put(&cur[L_BAR], 0, A_DIM, "%s", d->state == UI_LOCK ? "SNR " : d->state == UI_SELFTEST ? "TEST" : "SCAN");
		for (int i = 0; i < bar; i++) put(&cur[L_BAR], 5 + i, i < fill ? c : A_DIM, "%c", i < fill ? 1 : 2);
		put(&cur[L_BAR], 42, A_TXT, "%3d%%", pct);
	}

	if (d->state == UI_LOCK) {
		if (d->lock_found)
			put(&cur[L_HEAD], 0, A_MAG, "PCI %d   signal %.1f dB   SNR %.1f dB", d->lock_pci, d->lock_sig, d->lock_snr);
		else
			put(&cur[L_HEAD], 0, A_DIM, "no cell heard");
	} else {
		put(&cur[L_HEAD], 0, A_DIM, "   MHz B   PCI    SIG   SNR  PLMN");
	}
	for (int i = 0; i < ROWS_CELLS; i++) {
		struct line *l = &cur[L_CELL0 + i];
		if (i >= d->ncells) {
			if (i == 0 && d->state != UI_LOCK) put(l, 0, A_DIM, "%s", d->state == UI_SCAN ? "searching..." : "no cells yet: tap BOOT");
			continue;
		}
		const struct row *r = &d->cell[i];
		const uint8_t c = i == 0 ? A_TEAL : A_TXT;
		put(l, 0, c, "%6.1f", (double)r->khz / 1000.0);
		put(l, 7, A_ORG, "B%-2d", r->band);
		put(l, 11, c, "%4d", r->pci);
		put(l, 16, r->sig > -20 ? c : A_DIM, "%6.1f", (double)r->sig);
		put(l, 23, r->snr < 3 ? A_MAG : c, "%5.1f", (double)r->snr);
		put(l, 30, c, "%s", r->plmn);
	}

	if (d->state == UI_SELFTEST)
		put(&cur[L_SUM], 0, A_TEAL, "selftest running...");
	else if (d->st_done)
		put(&cur[L_SUM], 0, d->st_wrong ? A_MAG : A_TEAL, "selftest %d cells, %d wrong, %d phantoms", d->st_cells,
		    d->st_wrong, d->st_phantoms);
	else
		put(&cur[L_SUM], 0, A_TEAL, "%d cell%s", d->ncells, d->ncells == 1 ? "" : "s");
	if (d->ncells > ROWS_CELLS) put(&cur[L_SUM], -1, A_DIM, "+%d more", d->ncells - ROWS_CELLS);

	if (d->have_ppb) put(&cur[L_XTAL], 0, A_TEAL, "xtal %+ld ppb", (long)d->ppb);
	else put(&cur[L_XTAL], 0, A_DIM, "xtal not measured");

	if (d->err[0]) put(&cur[L_ERR], 0, A_MAG, "err: %s", d->err);
	else put(&cur[L_ERR], 0, A_DIM, "err: none");

	put(&cur[L_UP], 0, A_DIM, "up %02lu:%02lu:%02lu", (unsigned long)(up_s / 3600), (unsigned long)(up_s / 60 % 60), (unsigned long)(up_s % 60));
	put(&cur[L_UP], -1, A_DIM, "BOOT tap scan 1, hold lock");
}

/* Rows r0 .. r0+rows-1 of the line (rows <= BAND). */
static void render(const struct line *l, int r0, int rows)
{
	const uint16_t bg = pal[A_BG];
	const int s = l->scale, yo = (l->h - 7 * s) / 2;
	for (int i = 0; i < LCD_W * rows; i++) strip[i] = bg;
	for (int ci = 0; ci < COLS / s; ci++) {
		const uint8_t ch = (uint8_t)l->t[ci];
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
					for (int dx = 0; dx < s; dx++) strip[row * LCD_W + ci * 6 * s + cx * s + dx] = fg;
				}
			}
	}
}

static void flush(void)
{
	for (int i = 0; i < NLINES; i++) {
		if (!memcmp(&cur[i], &shown[i], sizeof(cur[i]))) continue;
		bool ok = true;
		for (int r0 = 0; r0 < cur[i].h && ok; r0 += BAND) {
			const int rows = cur[i].h - r0 < BAND ? cur[i].h - r0 : BAND;
			xSemaphoreTake(dma_done, portMAX_DELAY);	/* the last strip has left the buffer */
			render(&cur[i], r0, rows);
			ok = esp_lcd_panel_draw_bitmap(panel, 0, cur[i].y + r0, LCD_W, cur[i].y + r0 + rows, strip) == ESP_OK;
			if (!ok) xSemaphoreGive(dma_done);
		}
		if (ok) shown[i] = cur[i];
	}
}

/* BOOT button: tap = scan band 1 (or stop what runs), hold = lock the strongest cell found. */
static void button(const struct data *d, int64_t now_ms)
{
	static bool down, fired;
	static int64_t t0;
	const bool pressed = gpio_get_level(PIN_BTN) == 0;
	if (pressed && !down) down = true, fired = false, t0 = now_ms;
	if (down && pressed && !fired && now_ms - t0 >= LONG_PRESS_MS) {
		fired = true;
		if (d->state != UI_IDLE) inject("\r");
		else if (d->ncells > 0) {
			char c[40];
			snprintf(c, sizeof(c), "lock %ld.%ld %d\r", (long)(d->cell[0].khz / 1000), (long)(d->cell[0].khz % 1000 / 100),
				 d->cell[0].pci);
			inject(c);
		} else {
			ui_error("hold: scan first, no cell to lock");
		}
	}
	if (down && !pressed) {
		down = false;
		if (!fired && now_ms - t0 >= 30) inject(d->state == UI_IDLE ? "scan 1\r" : "\r");
	}
}

static void ui_task(void *arg)
{
	(void)arg;
	P("ui: running on core %d, priority 1\n", xPortGetCoreID());
	for (;;) {
		struct data d;
		const int64_t ms = esp_timer_get_time() / 1000;
		if (snapshot(&d)) {
			button(&d, ms);
			build(&d, (uint32_t)(ms / 1000));
			flush();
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
	if (!gp || !cur || !strip || !dma_done) {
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
	set_geometry();
	for (int i = 0; i < NLINES; i++) memset(&shown[i], 0xFF, sizeof(shown[i])); /* nothing drawn yet: draw it all once */
	g.state = UI_IDLE;
	g_up = true;
	gpio_set_level(PIN_BL, 1);
	P("ui: ST7789 %dx%d on SPI2 (mosi %d sclk %d cs %d dc %d rst %d bl %d), button gpio %d\n", LCD_W, LCD_H, PIN_MOSI, PIN_SCLK,
	  PIN_CS, PIN_DC, PIN_RST, PIN_BL, PIN_BTN);
	if (xTaskCreatePinnedToCore(ui_task, "ui", 3072, NULL, 1, NULL, UI_CORE) != pdPASS) {
		g_up = false;
		P("ui: no memory for the task\n");
	}
}

#endif /* CONFIG_CELL_SCAN_UI */
