/*
 * LVGL memory in PSRAM (CONFIG_LV_USE_CUSTOM_MALLOC).
 *
 * With the C library malloc, every LVGL object is a small allocation, and allocations under
 * CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL (4 KB) go to internal RAM first. Measured on the board: building the UI took
 * ~116 KB of internal heap and left 3 KB, which is too little for the console task, the RTL-SDR USB stream start
 * and Bluetooth. LVGL objects in PSRAM stay in the cache while they are used. The draw buffers are allocated by
 * esp_lvgl_adapter itself and are not affected.
 */
#include "lvgl.h"

#if LV_USE_STDLIB_MALLOC == LV_STDLIB_CUSTOM

#include <stdlib.h>

#include "esp_heap_caps.h"

void lv_mem_init(void)
{
}

void lv_mem_deinit(void)
{
}

lv_mem_pool_t lv_mem_add_pool(void *mem, size_t bytes)
{
    LV_UNUSED(mem);
    LV_UNUSED(bytes);
    return NULL;
}

void lv_mem_remove_pool(lv_mem_pool_t pool)
{
    LV_UNUSED(pool);
}

void *lv_malloc_core(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(size);
}

void *lv_realloc_core(void *p, size_t new_size)
{
    void *q = heap_caps_realloc(p, new_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return q ? q : realloc(p, new_size);
}

void lv_free_core(void *p)
{
    free(p);
}

void lv_mem_monitor_core(lv_mem_monitor_t *mon_p)
{
    LV_UNUSED(mon_p);
}

lv_result_t lv_mem_test_core(void)
{
    return LV_RESULT_OK;
}

#endif
