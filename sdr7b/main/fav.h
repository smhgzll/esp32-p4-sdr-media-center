/*
 * Favourite stations (in named lists) and saved songs, kept in NVS (namespace "fav").
 *
 * Changes and playback: LVGL task only (the touch UI, and web requests run by web_server_drain()) - they write
 * NVS right away. Reads (copies) are safe from any task.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fav_store.h"

#ifdef __cplusplus
extern "C" {
#endif

void fav_init(void);

/** What plays now as a station entry (radio: frequency, mode, RDS name; DAB+: service). false = nothing to save. */
bool fav_current_station(fav_station_t *out);
/** Index of the station playing now, -1 if it is not a favourite. */
int fav_current_index(void);
/** Add / remove what plays now (list for a new entry). Returns the index, or -1. */
int fav_add_current(int list);
bool fav_toggle_current(int list);
/** Tune to a favourite. */
bool fav_play(int idx);
/** Next / previous favourite of the list of the station playing now (or of list 0). */
bool fav_step(int dir);
bool fav_delete(int idx);
bool fav_move_entry(int idx, int dir);
bool fav_rename_entry(int idx, const char *name);
bool fav_set_list(int idx, int list);
int fav_list_create(const char *name);
bool fav_list_remove(int list);
bool fav_list_set_name(int list, const char *name);

/** "Now playing" text (RDS radiotext / DAB+ DLS) and the station name. false if there is none. */
bool fav_now_playing(char *text, size_t tcap, char *station, size_t scap);
/** Save the song playing now. */
bool fav_save_song(void);
bool fav_song_remove(int idx);
bool fav_songs_clear(void);

void fav_get_stations(fav_stations_t *out);
void fav_get_songs(fav_songs_t *out);
/** Changes with every change (for views). */
uint32_t fav_gen(void);

#ifdef __cplusplus
}
#endif
