/*
 * World map renderer for the radio map: land, coast and country borders from Natural Earth (public domain), Web
 * Mercator, drawn into an RGB565 buffer. The data (main/worldmap.bin, made by tools/gen_worldmap.py) is in flash.
 * Land is filled with an even-odd scanline fill; borders are 1-pixel lines. Coarse land below zoom 2.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** World position 0..1 on both axes (Mercator, x east, y south). */
typedef struct {
    float cx, cy;  /* centre of the view */
    float scale;   /* pixels per world width */
    int zoom;      /* level of detail: 0 = the world fits the view width, +1 = twice as large */
} wm_view_t;

typedef struct {
    uint16_t sea, land, border; /* RGB565 */
} wm_colors_t;

/** Attach the map data (the embedded file, or any buffer in that format). false = not a map. */
bool wm_init(const uint8_t *data, uint32_t len);
/** Draw the view into buf (w x h pixels, stride in pixels). false = no data or no memory for the edge list. */
bool wm_render(uint16_t *buf, int w, int h, int stride, const wm_view_t *v, const wm_colors_t *c);
/** Map position of a longitude / latitude (degrees). */
void wm_project(float lon, float lat, float *x, float *y);

#ifdef __cplusplus
}
#endif
