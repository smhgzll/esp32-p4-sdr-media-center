#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Build the radio screen. Call with the display lock held. */
void ui_create(void);
/** Show a tab by name (radio, dab, tv, aircraft, ships, messages, 433, sstv, settings). Any task. */
bool ui_show_tab(const char *name);
/** Screenshot (RGB565) taken by the LVGL task; waits up to timeout_ms. Free
 *  with ui_snapshot_free(). top: the top layer (fullscreen TV) instead of the screen. */
void *ui_snapshot(bool top, uint32_t timeout_ms, int *w, int *h, int *stride);
void ui_snapshot_free(void *snap);

#ifdef __cplusplus
}
#endif
