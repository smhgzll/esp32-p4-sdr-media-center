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
/** The panel's three frame buffers (app_main.c). */
bool ui_frame_buffers(void *fb[3]);
/** Console test: is the frame on the panel the one LVGL drew? Prints the pixels that differ, `rounds` times. */
void ui_fb_check(int rounds);
/** A tap (or a press of hold_ms) at screen coordinates, from the web page. Any task. */
void ui_remote_touch(int x, int y, int hold_ms);
/** The same with the finger moving from x,y to x2,y2 during hold_ms (console tests). */
void ui_remote_drag(int x, int y, int x2, int y2, int hold_ms);

#ifdef __cplusplus
}
#endif
