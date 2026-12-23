/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ui_lcd: the display layer (ui_lcd.h). Every row of the screen is a string with a colour per character, kept as the
 * last drawn copy; a row is rendered into one small DMA strip (every pixel of it written first) and pushed only when it
 * changed. No frame buffer, no LVGL. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#ifdef CONFIG_UI_LCD_LED
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#endif

#include "font5x7.h"
#include "sdr_os.h"
#include "ui_lcd.h"

#define P sdr_console_printf

/* The panel: 172 x 320 portrait glass used sideways (320 x 172). */
#define LCD_W 320
#define LCD_H 172
#define LCD_HOST SPI2_HOST
#define PIN_MOSI CONFIG_UI_LCD_MOSI
#define PIN_SCLK CONFIG_UI_LCD_SCLK
#define PIN_CS CONFIG_UI_LCD_CS
#define PIN_DC CONFIG_UI_LCD_DC
#define PIN_RST CONFIG_UI_LCD_RST
#define PIN_BL CONFIG_UI_LCD_BL
#define PIN_BTN CONFIG_UI_LCD_BUTTON
#define UI_CORE 0
#define XM 4		/* left and right text margin, pixels */
#define COLMAX 40
#define BAND CONFIG_UI_LCD_BAND	/* rows per DMA transfer: the strip is BAND x 640 bytes */
#define HOLD_MS 800
#define LOCK_MS 2500

/* Colours: near-black, white-ish, grey, Division Orange #FF7F00, teal, magenta (RGB565, sent high byte first). */
#define RGB(r, g, b) __builtin_bswap16((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
static const uint16_t pal[] = {
	[UIC_BG] = RGB(0x08, 0x08, 0x0A), [UIC_TXT] = RGB(0xD2, 0xD2, 0xD8), [UIC_DIM] = RGB(0x6C, 0x6C, 0x78),
	[UIC_ORG] = RGB(0xFF, 0x7F, 0x00), [UIC_TEAL] = RGB(0x1F, 0xD1, 0xC4), [UIC_MAG] = RGB(0xE8, 0x3C, 0xC8),
};

static esp_lcd_panel_handle_t panel;
static SemaphoreHandle_t dma_done;
static uint16_t *strip;	/* LCD_W x BAND pixels, DMA-capable internal RAM */
static const struct ui_app *app;

static bool on_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ev, void *ctx)
{
	BaseType_t woken = pdFALSE;
	(void)io, (void)ev, (void)ctx;
	xSemaphoreGiveFromISR(dma_done, &woken);
	return woken == pdTRUE;
}

/* Panel orientation and colour switches: the Kconfig values at start, changeable at run time (`ui inv|mx|my|gx|gy <n>`). */
static int opt_inv = CONFIG_UI_LCD_INVERT, opt_bgr = CONFIG_UI_LCD_BGR;
static int opt_mx = CONFIG_UI_LCD_MIRROR_X, opt_my = CONFIG_UI_LCD_MIRROR_Y;
static int opt_gx = 0, opt_gy = 34;	/* the visible window inside the controller's 240 x 320 memory (landscape) */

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
						   .pclk_hz = CONFIG_UI_LCD_SPI_MHZ * 1000 * 1000, .trans_queue_depth = 2,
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

/* One text row: scale 2 (12 x 16 px cells) or 3 (18 x 24). */
struct ui_line {
	uint16_t y, h;
	uint8_t scale;
	char t[COLMAX + 1];
	uint8_t a[COLMAX + 1];
};
#define NLINES 16
static struct ui_line *cur, *shown;
static int nl, cy;		/* rows built so far, next free pixel row */
static int view;

int ui_cols(const struct ui_line *l) { return (LCD_W - 2 * XM) / (6 * l->scale); }

static struct ui_line *add(int s, int pad)
{
	if (nl >= NLINES - 1) return &cur[NLINES - 1];	/* too many rows: the last one is overwritten, never overrun */
	struct ui_line *l = &cur[nl++];
	memset(l, 0, sizeof(*l));
	l->scale = (uint8_t)(s ? s : 1);
	l->h = (uint16_t)(s ? 8 * s : pad);
	l->y = (uint16_t)cy;
	cy += l->h + (s ? 2 : 0);
	memset(l->t, ' ', COLMAX);
	memset(l->a, UIC_DIM, COLMAX);
	return l;
}

struct ui_line *ui_row(int scale) { return add(scale == 3 ? 3 : 2, 0); }

void ui_text(struct ui_line *l, int col, int attr, const char *fmt, ...)
{
	char t[COLMAX + 1];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(t, sizeof(t), fmt, ap);
	va_end(ap);
	const int max = ui_cols(l), n = (int)strlen(t);
	if (col < 0) col = max - n;
	for (int i = 0; i < n && col + i < max; i++)
		if (col + i >= 0) l->t[col + i] = t[i], l->a[col + i] = (uint8_t)attr;
}

/* Rows r0 .. r0+rows-1 of the line, every pixel of the strip written (background first). */
static void render(const struct ui_line *l, int r0, int rows)
{
	const uint16_t bg = pal[UIC_BG];
	const int s = l->scale, yo = (l->h - 7 * s) / 2;
	for (int i = 0; i < LCD_W * rows; i++) strip[i] = bg;
	for (int ci = 0; ci < ui_cols(l); ci++) {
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

static void strip_ready(void)
{
	xSemaphoreTake(dma_done, portMAX_DELAY);	/* the last strip has left the buffer */
	xSemaphoreGive(dma_done);
}

static bool push(int y, int rows)
{
	xSemaphoreTake(dma_done, portMAX_DELAY);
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
			strip_ready();
			render(&cur[i], r0, rows);
			ok = push(cur[i].y + r0, rows);
		}
		if (ok) shown[i] = cur[i];
	}
}

static void redraw_all(void) { for (int i = 0; i < NLINES; i++) memset(&shown[i], 0xFF, sizeof(shown[i])); }

/* `ui test`: full-screen red, green, blue, white, black, then a 1 px white frame, 1.5 s each. */
static volatile bool test_req;
static void fill_test(void)
{
	static const uint16_t col[] = {RGB(255, 0, 0), RGB(0, 255, 0), RGB(0, 0, 255), RGB(255, 255, 255), RGB(0, 0, 0), RGB(0, 0, 0)};
	for (int c = 0; c < 6; c++) {
		for (int y = 0; y < LCD_H; y += BAND) {
			const int rows = LCD_H - y < BAND ? LCD_H - y : BAND;
			strip_ready();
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

static volatile bool cfg_req;
bool ui_lcd_cmd(char **w, int n)
{
	if (!app) return false;
	if (n == 2 && !strcmp(w[1], "test")) test_req = true;
	else if (n == 3) {
		const int v = atoi(w[2]);
		if (!strcmp(w[1], "inv")) opt_inv = v;
		else if (!strcmp(w[1], "mx")) opt_mx = v;
		else if (!strcmp(w[1], "my")) opt_my = v;
		else if (!strcmp(w[1], "gx")) opt_gx = v;
		else if (!strcmp(w[1], "gy")) opt_gy = v;
		else return false;
		cfg_req = true;
	} else if (n == 1) {
		P("ui: inv %d bgr %d mx %d my %d gap %d,%d view %d/%d spi %d MHz\n", opt_inv, opt_bgr, opt_mx, opt_my, opt_gx, opt_gy, view + 1,
		  app->nviews, CONFIG_UI_LCD_SPI_MHZ);
	} else return false;
	return true;
}

/* BOOT button: tap = next view, hold 0.8 s = action 1, hold 2.5 s = action 2. */
static void button(int64_t now_ms)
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
			view = (view + 1) % app->nviews;
			redraw_all();
		} else if (app->action) {
			app->action(held < LOCK_MS ? 1 : 2);
		}
	}
}

#ifdef CONFIG_UI_LCD_LED
static rmt_channel_handle_t led_ch;
static rmt_encoder_handle_t led_enc;
static uint8_t led_want[3], led_have[3] = {1, 1, 1};	/* g, r, b */

static void led_init(void)	/* in the display task, so its interrupt is on core 0 */
{
	const rmt_tx_channel_config_t c = {.gpio_num = CONFIG_UI_LCD_LED_GPIO, .clk_src = RMT_CLK_SRC_DEFAULT, .resolution_hz = 10000000,
					   .mem_block_symbols = 48, .trans_queue_depth = 1};
	const rmt_bytes_encoder_config_t b = {.bit0 = {.level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9},
					      .bit1 = {.level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3},
					      .flags.msb_first = 1};
	if (rmt_new_tx_channel(&c, &led_ch) != ESP_OK || rmt_new_bytes_encoder(&b, &led_enc) != ESP_OK || rmt_enable(led_ch) != ESP_OK)
		led_ch = NULL;
}

static void led_flush(void)
{
	if (!led_ch || !memcmp(led_want, led_have, 3)) return;
	const rmt_transmit_config_t t = {.loop_count = 0};
	if (rmt_transmit(led_ch, led_enc, led_want, 3, &t) == ESP_OK) {
		(void)rmt_tx_wait_all_done(led_ch, 50);
		memcpy(led_have, led_want, 3);
	}
}

void ui_lcd_led(uint8_t r, uint8_t g, uint8_t b) { led_want[0] = g, led_want[1] = r, led_want[2] = b; }
#else
void ui_lcd_led(uint8_t r, uint8_t g, uint8_t b) { (void)r, (void)g, (void)b; }
#endif

static void ui_task(void *arg)
{
	(void)arg;
	P("ui: running on core %d, priority 1\n", xPortGetCoreID());
#ifdef CONFIG_UI_LCD_LED
	led_init();
#endif
	for (;;) {
		const int64_t ms = esp_timer_get_time() / 1000;
		if (cfg_req) {
			cfg_req = false;
			panel_apply();
			redraw_all();
		}
		if (test_req) {
			test_req = false;
			fill_test();
		}
		button(ms);
		nl = 0, cy = 0;
		(void)add(0, 3);
		app->build(view);
		if (cy < LCD_H) (void)add(0, LCD_H - cy);	/* blank filler to the bottom edge */
		for (; nl < NLINES; nl++) memset(&cur[nl], 0, sizeof(cur[nl]));
		flush();
#ifdef CONFIG_UI_LCD_LED
		led_flush();
#endif
		vTaskDelay(pdMS_TO_TICKS(40));
	}
}

int ui_lcd_start(const struct ui_app *a)
{
	cur = heap_caps_calloc(2 * NLINES, sizeof(*cur), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); if (!cur) cur = heap_caps_calloc(2 * NLINES, sizeof(*cur), MALLOC_CAP_8BIT);
	shown = cur ? cur + NLINES : NULL;
	strip = heap_caps_malloc(LCD_W * BAND * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	dma_done = xSemaphoreCreateBinary();
	if (!cur || !strip || !dma_done) {
		P("ui: no memory for the display, running without it\n");
		return -1;
	}
	xSemaphoreGive(dma_done);
	const gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_BL, .mode = GPIO_MODE_OUTPUT};
	const gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_BTN, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
	gpio_config(&out);
	gpio_config(&in);
	const int e = panel_init();
	if (e != ESP_OK) {
		P("ui: panel init failed (%d), running without a display\n", e);
		return -1;
	}
	redraw_all();
	app = a;
	gpio_set_level(PIN_BL, 1);
	P("ui: ST7789 %dx%d on SPI2 at %d MHz (mosi %d sclk %d cs %d dc %d rst %d bl %d), button gpio %d\n", LCD_W, LCD_H,
	  CONFIG_UI_LCD_SPI_MHZ, PIN_MOSI, PIN_SCLK, PIN_CS, PIN_DC, PIN_RST, PIN_BL, PIN_BTN);
	if (xTaskCreatePinnedToCore(ui_task, "ui", 3072, NULL, 1, NULL, UI_CORE) != pdPASS) {
		app = NULL;
		P("ui: no memory for the task\n");
		return -1;
	}
	return 0;
}
