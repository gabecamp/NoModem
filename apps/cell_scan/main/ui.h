/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan's screen UI (ui.c): a status display on a small SPI LCD, drawn by its own low-priority task on the core
 * the scan does not use. The scan only stores numbers here (lock-free, a few words each); nothing in this file blocks,
 * allocates or waits on the radio. With CONFIG_CELL_SCAN_UI off every call is an empty inline and nothing is linked. */
#ifndef UI_H_
#define UI_H_

#include <stdbool.h>
#include <stdint.h>

#include "scan.h"
#include "sdkconfig.h"

enum ui_state { UI_IDLE, UI_SCAN, UI_LOCK, UI_SELFTEST, UI_FALL };
#define UI_FALL_COLS 85	/* the waterfall's columns, 1 MHz each */

#ifdef CONFIG_CELL_SCAN_UI
void ui_init(void);				/* starts the display task; logs and carries on if there is no panel */
void ui_state(enum ui_state s);
void ui_progress(int32_t khz, int done, int total);	/* the raster point being searched, points done of total */
void ui_cell(const struct cell *c);		/* a cell the scan found (updates the one with the same MHz and PCI) */
void ui_cells_clear(void);
void ui_lock(int pci, float signal_db, float snr_db, bool found);	/* one signal-meter round of `lock` */
void ui_xtal(int32_t ppb);			/* the crystal value in use */
void ui_error(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void ui_selftest(int cells, int wrong, int phantoms);
void ui_fall_axis(const uint16_t *mhz);	/* the MHz of each waterfall column, before its first line */
void ui_fall_row(const uint8_t *db);		/* one waterfall line: dB above the floor per column (the `fall` command) */
bool ui_cmd(char **w, int n);			/* console `ui ...` (panel tuning, `ui test`): true if handled */
#else
static inline void ui_init(void) {}
static inline void ui_state(enum ui_state s) { (void)s; }
static inline void ui_progress(int32_t khz, int done, int total) { (void)khz; (void)done; (void)total; }
static inline void ui_cell(const struct cell *c) { (void)c; }
static inline void ui_cells_clear(void) {}
static inline void ui_lock(int pci, float signal_db, float snr_db, bool found) { (void)pci; (void)signal_db; (void)snr_db; (void)found; }
static inline void ui_xtal(int32_t ppb) { (void)ppb; }
static inline void ui_error(const char *fmt, ...) { (void)fmt; }
static inline void ui_selftest(int cells, int wrong, int phantoms) { (void)cells; (void)wrong; (void)phantoms; }
static inline void ui_fall_axis(const uint16_t *mhz) { (void)mhz; }
static inline void ui_fall_row(const uint8_t *db) { (void)db; }
static inline bool ui_cmd(char **w, int n) { (void)w; (void)n; return false; }
#endif

#endif /* UI_H_ */
