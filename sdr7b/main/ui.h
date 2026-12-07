#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Build the radio screen. Call with the display lock held. */
void ui_create(void);
/** Frames redrawn as a whole because too many small areas changed at once (see ui.c, inv_guard_cb). */
uint32_t ui_full_redraws(void);
/** Show a tab by name (radio, dab, tv, aircraft, ships, messages, 433, sstv, settings). Any task. */
bool ui_show_tab(const char *name);
/** Console tests of the World radio page (ui_radiomap.c request()); done by the LVGL task while it is open. */
void ui_radiomap_request(const char *cmd);
/** Screenshot (RGB565) taken by the LVGL task; waits up to timeout_ms. Free
 *  with ui_snapshot_free(). top: the top layer (fullscreen TV) instead of the screen. */
void *ui_snapshot(bool top, uint32_t timeout_ms, int *w, int *h, int *stride);
void ui_snapshot_free(void *snap);
/** The whole display as shown: the screen with the top layer (pages, icons) over it. Free with ui_snapshot_free(). */
void *ui_snapshot_full(uint32_t timeout_ms, int *w, int *h, int *stride);
/** A tap (or a press of hold_ms) at screen coordinates, from the web page. Any task. */
void ui_remote_touch(int x, int y, int hold_ms);

#ifdef __cplusplus
}
#endif
