/*
 * microSD card shared by the SSTV and ATV savers. Mounting is attempted on
 * first use and retried at most every 10 s (cards can be inserted later).
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Mount if needed. Thread-safe; true when the card is usable. */
bool sdcard_mount(void);
/** Mount point ("/sdcard"). */
const char *sdcard_root(void);

#ifdef __cplusplus
}
#endif
