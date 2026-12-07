/*
 * Album text and cover art for Audio CDs: MusicBrainz disc ID lookup and the Cover Art Archive, cached on the
 * microSD card (/sdcard/sdr7b/cdmeta/<discid>.json and .jpg).
 *
 * When a disc is loaded, the cache is read first. Without an entry, the disc is looked up online once Wi-Fi is up
 * (https://musicbrainz.org/ws/2/discid/<id>?toc=...: the TOC lets MusicBrainz match a disc whose exact ID it does not
 * know), then the front cover is fetched (coverartarchive.org, 500 px). Results go to cd_player_set_mb_text() /
 * cd_player_set_cover(). CD-TEXT wins over the online text; for a CD-TEXT disc the lookup still runs for the cover.
 * A <discid>.jpg without a .json on the card is a cover-only entry (a way to give a home-made disc a cover).
 * Failures are retried after 5 s, 15 s, 60 s, 180 s; discs MusicBrainz does not know are not asked again until
 * reboot. One "cd_meta" task (PSRAM stack, no flash writes) does all network and file work.
 *
 * Based on meta.c of esp32_usb_cd_player by Andre Bernet (Unlicense OR CC0-1.0).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "cd_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CD_META_IDLE = 0,    /* no disc */
    CD_META_CACHE,       /* from the card */
    CD_META_WAITING,     /* waiting for Wi-Fi */
    CD_META_LOOKING_UP,
    CD_META_FOUND,       /* found online (and cached when a card is in) */
    CD_META_NOT_FOUND,   /* MusicBrainz does not know the disc */
    CD_META_FAILED,      /* network / server error, retried later */
    CD_META_OFF,         /* online lookups switched off */
    CD_META_COUNT
} cd_meta_state_t;

void cd_meta_init(void);
const char *cd_meta_state_name(cd_meta_state_t s);
/** A disc was loaded (the TOC is copied). */
void cd_meta_disc_loaded(const cd_disc_t *disc, bool has_cdtext);
void cd_meta_disc_unloaded(void);
/** Look the disc up online again (ignores the cache and the not-found memory). */
void cd_meta_refresh(void);
cd_meta_state_t cd_meta_get_state(char *err, size_t cap);
/** Online lookups on / off (NVS "cd"/"online", default on; call from a task with an internal stack). */
void cd_meta_set_online(bool on);
bool cd_meta_get_online(void);

#ifdef __cplusplus
}
#endif
