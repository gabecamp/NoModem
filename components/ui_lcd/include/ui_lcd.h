/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ui_lcd: a status screen on a 172x320 ST7789 (Waveshare ESP32-S3-LCD-1.47 pins by default), used sideways (320x172).
 * Text only, at 2x (12x16 px cells, 26 columns) or 3x (18x24 px, 17 columns); a line is redrawn only when its text or
 * colours changed, in 5 KB DMA strips. One low-priority task on core 0 calls the app's build() about 25 times a second;
 * the app fills the screen with ui_row()/ui_text() from numbers it keeps itself (nothing here waits on the app's work).
 * BOOT button: tap = next view, hold 0.8 s = app->action(1), hold 2.5 s = app->action(2). Internal RAM cost is about
 * 8 KB (the strip, the SPI/GDMA drivers, the task); the line buffers live in PSRAM. */
#ifndef UI_LCD_H_
#define UI_LCD_H_

#include <stdbool.h>
#include <stdint.h>

enum { UIC_BG, UIC_TXT, UIC_DIM, UIC_ORG, UIC_TEAL, UIC_MAG };
#define UI_BAR_FULL  "\x01"	/* a filled and an outlined bar cell (as a character in ui_text) */
#define UI_BAR_EMPTY "\x02"

struct ui_line;
struct ui_app {
	int nviews;
	void (*build)(int view);	/* between ui_begin and ui_end (called for you): add rows with ui_row, text with ui_text */
	void (*action)(int kind);	/* 1: hold, 2: long hold of the BOOT button (may be NULL) */
};

int ui_lcd_start(const struct ui_app *app);	/* 0 or -1 (no memory or no panel: the app carries on without a screen) */
struct ui_line *ui_row(int scale);		/* next row, scale 2 or 3 (a 2 px gap follows each) */
int ui_cols(const struct ui_line *l);		/* characters that fit */
/* printf text at column col, or right-aligned to the last column when col < 0, in colour UIC_*. */
void ui_text(struct ui_line *l, int col, int colour, const char *fmt, ...) __attribute__((format(printf, 4, 5)));
void ui_lcd_led(uint8_t r, uint8_t g, uint8_t b);	/* the WS2812 (no-op unless CONFIG_UI_LCD_LED) */
bool ui_lcd_cmd(char **w, int n);			/* console `ui [test | inv|bgr|mx|my|gx|gy <n>]`: true if handled */

#endif /* UI_LCD_H_ */
