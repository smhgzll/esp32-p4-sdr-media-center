# Media centre: MEDIA tab, Audio CD, music files, web radio

The MEDIA tab collects every audio source that is not the radio. Each source card shows an honest state (**Not
available**, **Off**, **Not connected**, **Ready**, **Buffering**, **Playing**, **Paused**, **Error**). There is one
Now Playing panel and one bottom bar (EQ, outputs, volume).

> **Status (2026-12-07): partly tried on the board.** Tested with an ASUS SDRW-08D2S-U drive (USB-SATA bridge,
> 1c6b:a223, bus-powered from the USB-A port, no RTL-SDR plugged in):
> - **Audio CD:** 20-track disc found, TOC and disc ID read, autoplay, plays with 0 read errors and 0 underruns; the
>   drive reads in 40-50x bursts and keeps the 11.9 s buffer full. This disc has no CD-TEXT. With Wi-Fi on, the MusicBrainz
>   lookup found its album, artist and track titles, and Cover Art Archive its cover (photos in the README gallery).
> - **Data CD:** ISO 9660 + Joliet mounted at `/cd`, folders and an M3U listed, MP3s (44.1 kHz) played. Playing the
>   top of the disc queues all 185 files of its 10 folders; next, previous and jumping in the queue work.
> - **Screens:** MEDIA tab, CD page, fullscreen view and queue open and update without errors.
> - **microSD with Wi-Fi connected** mounts (it could not before: see internal RAM below).
>
> Not tried yet: whether the sound is right by ear, eject / speed / seek on the drive, USB sticks, playing from microSD,
> FLAC / AAC / WAV files, a USB hub with the RTL-SDR and the drive together,
> getting the radio back after a media session with a dongle plugged in, and tapping and dragging the world map by
> hand (it was driven from the serial console; web radio itself is tried, see below).
>
> Found on the board and fixed:
> - **The MEDIA tab crashed the board.** esp_lvgl_adapter 4.x (partial refresh with the 180° rotation) writes "screen
>   minus the changed areas" into a fixed array on the stack without a bounds check. The 48 spectrum bars, each its
>   own object, overflowed it. Graphs that change every frame are now drawn by one object (`ui_bars_create`). `ui.c`
>   also turns a frame with 10 or more changed areas into one full-screen redraw (`s` on the console counts them;
>   it stays at 0 on every media screen).
> - The MEDIA cards re-set their colours every 0.5 s, which LVGL counts as a change even when nothing changed. They
>   now set them only when the state changes.
> - **Internal RAM:** the CD and file players' state took ~31 KB of internal RAM. It is in PSRAM now. With Wi-Fi
>   connected the DMA-capable internal RAM was still used up (15 bytes free), so the microSD card failed to mount
>   ("not enough mem"). The largest user was the BSP's LVGL draw buffer: 50 lines = 100 KB of internal RAM.
>   `app_main.c` now starts the display itself with a 20-line buffer (40 KB). With Wi-Fi connected: 56 KB DMA-capable
>   free (55 KB in one block), and the card mounts. The console command `mem` prints the heap regions and the
>   DMA-capable blocks in use by size. One 64 KB block is still unaccounted for.
> - The first console command after a reset was lost to a stray byte from the USB-UART bridge (invalid UTF-8 is
>   dropped now), and the USB drivers logged an error at boot while waiting for the USB host (they wait quietly now).
>
> **Web radio and the world map, tried on the board 2026-12-07** (Wi-Fi, -52 dBm): the station list loads
> (23 206 stations, 15.3 MB as CSV in ~5 min the first time, then from the microSD card in a few seconds); MP3 and
> AAC streams over http and https play (TRT Haber, TRT FM, Konya stations, others). Found and fixed:
> - **Some stations reset the board** (blue screen): FAAD2 overflowed the 28 KB stack of the stream player
>   (`dlna_play`) on AAC streams. It now has 96 KB in PSRAM, like the DAB+ AAC task; the music file player too.
> - **The screen froze on some stations**: ICY metadata was never taken out of the audio. `esp_http_client_get_header()`
>   only returns the *request's* headers, so `icy-metaint` was never seen; once a second a damaged frame reached the
>   decoder, and AAC resynchronised byte by byte at a priority above the screen's. The response headers are now read
>   in the client's event handler (titles show again), AAC is decoded one whole ADTS frame at a time (0 errors on the
>   same streams, was ~870 per 10 s), and the player runs below the LVGL task.
> - A stream started on the device opened the "Now playing" page over the page it was started from; it no longer does
>   (a phone or computer starting AirPlay / DLNA still opens it).
> - Wi-Fi throughput through the C6 is the limit for the station list: ~110-140 kB/s even from a PC on the same
>   network, ~50-70 kB/s from radio-browser. The TCP receive window went from 5760 to 65534 bytes (`sdkconfig.defaults`)
>   and the HTTP clients' receive buffers to PSRAM (8 KB; 4 KB went to internal RAM).

## Sources

| Card | State in this firmware | What it does |
|---|---|---|
| **Audio CD** | works (tested 2026-12-07) | USB CD/DVD drive (behind a USB-IDE/SATA bridge). TOC, CD-TEXT, gapless playback, shuffle, repeat (off / all / one), autoplay on insert, eject / close, spin-down after `CONFIG_SDR7B_CD_SPINDOWN_S` (120 s), read speed, de-emphasis, MusicBrainz + Cover Art Archive lookup with a cache on the microSD card. A data disc (ISO 9660 / Joliet / Rock Ridge / UDF) is mounted read-only at `/cd`. |
| **USB** | built, untested | USB stick or card reader with FAT12/16/32, mounted at `/usb`. exFAT is not enabled. |
| **SD** | built, untested | microSD card (`/sdcard`), the same mount as SSTV and TV snapshots. |
| **AirPlay** | works (tested 2026-11-28) | the existing AirPlay receiver ([NETWORK.md](NETWORK.md)). The card opens its page. |
| **Web Radio** | works (tested 2026-12-07) | **World radio**: the world's stations on a map (radio-browser.info). **My list**: your own stations from the card, otherwise 4 built-in examples. HTTP(S) streams (MP3, AAC/ADTS, FLAC) through the DLNA renderer's player. |
| **DLNA** | works for URLs (tested 2026-11-28) | the existing DLNA renderer. |
| **Bluetooth In** | **Not available** | The C6 firmware here is an A2DP *source* (it sends to headphones). A2DP sink (phone to board) is not implemented. |
| **SMB** | **Not available** | No SMB client in this firmware. |
| **Podcasts** | **Not available** | No RSS reader in this firmware. |
| **Library** | **Not available** | No index or database; browse folders instead. |
| **Video** | **Not available** | No video decoder. |
| **Photos** | **Not available** | No photo viewer. |

## Audio path

```
CD drive ─ cd_player (READ CD, 44.1 kHz) ─┐
music file ─ media_file (decoders) ───────┤
AirPlay ─ raop (ALAC) ────────────────────┼─► net_audio (one source at a time, read-ahead buffer)
DLNA / web radio ─ dlna (MP3/FLAC/AAC/WAV)┘        │
                                                   ▼
                       bt_asrc windowed-sinc resampler → 48 kHz (drift correction for AirPlay only)
                                                   ▼
                       equaliser + limiter (audio_eq) → volume → speaker / PCM5102A / Bluetooth
                                                   └─► visualiser tap (after EQ, before volume)
```

- **One source at a time.** Starting a source pauses the RTL-SDR receiver (`radio_pause_for_stream`), and stopping
  it restores the receiver with its previous settings. The CD and file players keep the output reserved while
  stopped; it goes back to the radio when you leave the MEDIA tab (Messages and Settings do not count as leaving).
  Starting the CD stops the file player and the other way round.
- **Read-ahead:** `CONFIG_SDR7B_MEDIA_READAHEAD_KB` (2048 KB of PSRAM, 11.9 s at 44.1 kHz) for CD and files.
  AirPlay and DLNA keep their own, smaller limit.
- **Gapless:** the CD reader runs ahead across track boundaries, and a segment map turns "frames heard" back into
  "track and position". The file player does the same for consecutive files with the same sample rate. When the
  rate changes it lets the old stream play out first, then starts the new one.
- **End of stream:** `net_audio_end_of_stream()` plays the last partial block (padded with silence) instead of
  waiting for more data. Without it a file shorter than the start-up buffer never started, and the end of the last
  track was cut.
- **Bit-perfect output: not available.** Every source is resampled to 48 kHz and passes the equaliser and the volume.
  The I2S outputs run at a fixed 48 kHz. `audio bitperfect` says so on the console.

## Audio CD

- **Drive driver:** [esp_usb_host_atapi](https://github.com/kilrah/esp_usb_host_atapi) 0.2.2 by Andre Bernet
  (Apache-2.0), copied to `components/esp_usb_host_atapi`. The two changes for sdr7b are listed in its
  `SDR7B_CHANGES.md`: it builds on ESP-IDF 5.5, and it adds `atapi_host_scan_existing()` because the RTL-SDR driver
  installs the USB Host Library first.
- **Player logic:** drive polling (GESN / TEST UNIT READY), tray lock, eject, spin-down, read retries and hung
  drives follow [esp32_usb_cd_player](https://github.com/kilrah/esp32_usb_cd_player) by the same author (Unlicense
  OR CC0-1.0). Playback goes through sdr7b's shared media buffer instead of a direct I2S writer.
  Pure logic is in `cd_plan.c`: disc model, play order, segment map, de-emphasis and the MusicBrainz disc ID.
- **USB routing:** every mass storage device is offered to the optical drive driver first (INQUIRY peripheral type
  05h). A device that is not an optical drive goes to `media_usb.c` (espressif `usb_host_msc`). The RTL-SDR is a
  vendor-class device and keeps its own driver. Settings > USB shows "Optical drive: …" and "USB storage: …".
- **Speed:** max / 1x / 2x / 4x (default) / 8x / 16x, via SET CD SPEED and SET STREAMING. Drives may ignore it. The
  status line shows what the drive reports.
- **De-emphasis:** off / auto (tracks with the pre-emphasis flag in the TOC) / always. The 50/15 µs shelf is
  applied at 44.1 kHz before the resampler.
- **Metadata:** CD-TEXT first. With Wi-Fi and `cd online on` (the default), a MusicBrainz disc ID lookup runs, then
  the front cover comes from the Cover Art Archive (500 px). Results are cached under `/sdcard/sdr7b/cdmeta/`. The
  HTTP User-Agent is `sdr7b/<version> ( ESP32-P4 media player )`. Failed lookups are retried after a delay.
- **Not available:** ripping (the Rip button and `cd rip` say so), secure / AccurateRip-verified reading, CD+G,
  SACD layers, DVD-Audio. Data tracks are skipped during playback.

## Music files (USB, SD, data CD)

| Format | Decoder | Notes |
|---|---|---|
| WAV / WAVE | built-in | PCM 8/16/24/32-bit integer, 32-bit float, 1-8 channels (only the first two are played; no downmix). Tags from LIST/INFO, an `id3 ` chunk or a trailing ID3 |
| AIFF / AIFC | built-in | NONE, `twos`, `sowt`, `fl32` |
| FLAC | dr_flac (public domain / MIT-0) | Vorbis comments, embedded PICTURE |
| MP3 (also MPEG layer I / II) | minimp3 (CC0) | ID3v2.2/2.3/2.4 (with unsynchronisation), ID3v1, Xing/Info/LAME gapless trim, VBRI, seeking |
| AAC (ADTS `.aac`) | FAAD2 (GPL-2.0-or-later, already used by DAB+) | HE-AAC: a rate change from SBR restarts the stream |
| M3U / M3U8 | built-in | relative and absolute paths, Windows paths from a PC (`C:\Music\...` is tried on the same card); `#` lines are ignored, titles come from the files' tags; stream URLs are skipped (use the web radio list) |
| **M4A / MP4, ALAC in M4A, OGG Vorbis, Opus, WMA, APE, WavPack, MOD, MIDI** | **not supported** | listed in the browser as "not supported" |

- **Above 48 kHz:** 88.2/96/176.4/192 kHz material is halved with a 79-tap half-band filter until it is ≤ 48 kHz,
  then resampled to 48 kHz. Measured on the PC: 0.00 dB at 20 kHz (96 kHz input), −94.9 dB at 27 kHz (88.2 kHz
  input), −180 dB at 30 kHz (96 kHz input).
- **Queue:** a file plays with the rest of its folder (natural sort: "2" before "10"). **Play all** plays the
  folder shown and all its subfolders: each folder's files first, then its subfolders in order (up to 400 folders).
  Up to 2000 entries. Shuffle and repeat (off / all / one).
- **Resume:** the queue and position are saved to `/sdcard/sdr7b/media_resume.txt` on every track change and
  every 30 s. The Resume button and `media resume` continue from there.
- **Cover art:** an embedded picture (ID3 APIC, front cover first; FLAC PICTURE), otherwise `cover.jpg`,
  `folder.jpg`, `front.jpg`, `albumart.jpg`, `cover.png` or `folder.png` in the folder. JPEG uses the hardware
  decoder, PNG the software decoder.
- **File names:** FatFs with long names and the UTF-8 API, so Turkish and other non-ASCII names show and play.
  The console accepts UTF-8 input.

## Web radio

### World radio (the map)

The Web Radio card opens a world map with the stations of [radio-browser.info](https://www.radio-browser.info), a
free community directory. Kept: stations with a map position that the player can play (MP3, AAC/AAC+ in ADTS, FLAC;
not HLS) - 23 206 of 24 981 on 2026-12-07.

- **Map:** land, coasts and borders from Natural Earth (public domain), drawn on the board (`worldmap.c`, data
  `main/worldmap.bin` made by `tools/gen_worldmap.py`). 1:110m land at the first zoom levels, 1:50m closer in.
  Zoom with + / -, the house goes back to the whole world, drag to move (the drawn map is only shifted while the
  finger moves and drawn again when it lifts: ~30 ms per frame on the board).
- **Bubbles:** the stations in each 56-pixel square of the zoom level make one bubble with their number; bubbles
  that would cover each other become one. Tapping a bubble zooms in on it; a bubble of up to 12 stations (or any
  bubble at the last zoom level) lists its stations; a single station plays.
- **Panel:** *On the map* lists the stations in view, the most listened first (radio-browser's click count; up to 500,
  the header names the country when most of them are in one). *Countries* lists the countries by number of stations;
  a country lists all its stations and moves the map onto most of them. Tapping a station plays it; previous / next
  (here, on the MEDIA tab, on the web page) go through the list it was played from. At the bottom: what plays,
  stop / play, volume.
- **Station list:** fetched over plain HTTP as CSV (half the bytes of the JSON; the host test checks both give the
  same stations) in pages of 2500, most listened first, so the busiest stations appear within half a minute. A page
  that breaks off is fetched again from the next server (all.api, de1, de2, fi1); a list that stays incomplete is
  used but not saved. The complete list is saved to `/sdcard/sdr7b/radiomap.bin` (~2 MB) and read from there next
  time; the refresh button fetches it again. Playing a station tells radio-browser (`/json/url/<uuid>`), as its API
  asks. User agent: `sdr7b/<version>`.
- **Memory:** ~3 MB of PSRAM for the names and addresses, 1.4 MB for the map while the page is open.

### My list

**My list** on the map page opens your own stations. Put them in `/sdcard/sdr7b/webradio.m3u`:

```
#EXTM3U
#EXTINF:-1,My station
http://example.com/stream.mp3
https://example.org/live.aac
```

A line without `#EXTINF` before it uses the URL as its name. **Reload** re-reads the file. Streams play through the
DLNA renderer's player (MP3, AAC/ADTS, FLAC; the current title from ICY metadata is shown). **Next** and **previous** step through the
list. The 4 built-in examples (Radio Paradise, three SomaFM channels) are public streams: whether they stay online
is up to their operators, and they were not tried from the board.

## Screens

- **MEDIA tab:** 12 source cards (4 × 3). Unavailable sources are dimmed. On the right is the Now Playing panel:
  cover, title / artist / album, format line, progress, previous / play-pause / next / stop, shuffle, repeat,
  **Queue**, **Full** (fullscreen view), and a 48-band spectrum strip. The bottom bar has EQ, outputs (speaker / DAC /
  Bluetooth) and volume. The EQ page also holds the limiter. There is no separate "DSP" page.
- **CD page:** a spinning disc (or the cover when one was found), track list, tap-to-seek progress bar, status
  line (drive, speed, buffer, read errors, metadata source). Bottom row: EQ, outputs, speed, shuffle, repeat, Rip
  (not available), eject / close.
- **Queue** (MEDIA panel and the fullscreen view): the folders of the queue on the left, the files under a header
  per folder on the right. The file heard is marked, and the list follows it. Tapping a folder scrolls to it, tapping
  a file plays it. A file named "Artist - Title" in the folder "Artist" shows as "Title". With shuffle on, the list
  keeps folder order. A playlist that mixes folders file by file is shown as one list. Each list is a single object
  that draws only the rows in view: 185 files are read in 4–6 ms on the board. For an audio CD, Queue opens the CD
  page.
- **Player & queue** (one page): Cover / Meters / Spectrum / Disc on the left, the queue on the right, and at the
  bottom title, previous / play / next, shuffle, repeat, progress and volume. **Queue** hides the queue so Meters and
  Spectrum use the whole width.
  - **Meters:** L/R level, RMS with 300 ms integration, peak and peak hold, −60…0 dBFS scale.
  - **Spectrum:** a 2048-point Hann FFT of the real output (after the EQ, before the volume), 48 log-spaced bands,
    peak caps. 0 dB = a full-scale sine.
  - **Disc:** the spinning disc and the clock. The clock is shown only after NTP has set the time.
  - Both meters run from the audio the speaker gets. Nothing is animated without audio.
- **File browser:** folders first, then playable files, playlists and unsupported audio. Up to 300 entries per
  folder are shown. Buttons: Up, Resume, Play all. The CD card of a data disc opens the browser at `/cd`.
- **Web page:** the Now Playing card shows previous / play-pause / next for the CD, music files and DLNA.

## Console

```
media sources | status | stats | ls [dir] | play <file|folder|list.m3u> | resume | pause | stop | next | prev |
      seek <s>|+s|-s | shuffle on|off | repeat off|all|one | queue | goto <n> | radio [list|load|<n>] | release
cd info | toc | play [n] | pause | stop | next | prev | seek <s>|+s|-s | eject | speed 0|1|2|4|8|16 |
   shuffle on|off | repeat off|all|one | autoplay on|off | deemph off|auto|always | online on|off | lookup | rip
audio [source | samplerate | bitperfect]
```

`cd rip` and `audio bitperfect` report "not available" with the reason. `media release` gives the output back to
the radio. `media goto <n>` plays queue entry n. `tab queue|meters|spectrum|radiomap` opens those pages (meters
and spectrum full width), `mem` prints the internal heap.

`rmap` prints the station list's state; `rmap update` fetches it again; `rmap get|parse <url> [priority core]`
measures a download (and the parser). `rmap ui view <zoom> <lon> <lat>`, `rmap ui tap <x> <y>`, `rmap ui country <CC>`,
`rmap ui list <row>`, `rmap ui mode view|countries` and `rmap ui bench` drive the open map page for tests.

Web API (`/api/cmd`): `mediapp`, `medianext`, `mediaprev`, `mediastop`, `mediaseek` (a = ±seconds), `cdplay`
(a = track, optional), `cdeject`, `webradio` (a = index).

## Tests

| Test | Checks | What it covers |
|---|---|---|
| `tests/host/test_cd_plan.c` | 460 | disc model, play order with shuffle / repeat / data tracks, segment map across gapless boundaries, de-emphasis response, MusicBrainz disc ID |
| `tests/host/test_media_tags.c` | 34 | ID3v2.2/2.3/2.4 (Latin-1, UTF-16 BOM / BE, UTF-8, unsync, APIC selection, broken frames), Vorbis comments, FLAC PICTURE, file kinds, natural sort, names from file names |
| `tests/host/test_media_pcm.c` | 41 | WAV / AIFF / AIFC parsing, sample conversion, half-band decimator response, MP3 / ADTS headers, Xing / LAME gapless values, VBRI, seek offsets |
| `tests/host/test_media_viz.c` | 21 | FFT against known tones, band levels in dBFS, VU RMS / peak / hold / fall times |
| `tests/host/test_radiomap.c` | 135 | station list parser, JSON and CSV: escapes, quoting, piece sizes, where a body may end, filters, UUIDs; with saved lists: 24 980 stations / 23 205 usable, and the same 1000 stations from the JSON and the CSV page |
| `tests/host/test_worldmap.c` | 178 | map data file, projection, fill and line drawing, views at every zoom (writes images to look at) |

Build lines are at the top of each file. The test run on 2026-12-07 used clang with `-fsanitize=address,undefined`.

**Not covered by the host tests:** anything that needs hardware: real CD drives (speed commands, CD-TEXT on real
discs, eject on different bridges), USB sticks, hubs, MusicBrainz / Cover Art Archive over the board's TLS stack,
web radio streams, the screens' look on the panel, CPU load and internal RAM. What was tried on the board is in the
status notes at the top.

## Licences

| Part | Licence | Where |
|---|---|---|
| esp_usb_host_atapi 0.2.2 | Apache-2.0 | `components/esp_usb_host_atapi/LICENSE` |
| esp32_usb_cd_player (logic followed, not copied verbatim) | Unlicense OR CC0-1.0 | credited in `cd_player.c`, `cd_meta.c` |
| espressif/usb_host_msc | Apache-2.0 | managed component |
| minimp3 | CC0-1.0 | `components/netcodecs` |
| dr_flac 0.13.5 | Public domain (Unlicense) or MIT-0 | `components/netcodecs` |
| FAAD2 | GPL-2.0-or-later | `components/faad2` (already part of the firmware for DAB+) |
| MusicBrainz data | CC0 (core data); Cover Art Archive images belong to their rights holders | fetched at run time, cached on the user's card |
| Natural Earth (land, borders) | public domain | simplified into `main/worldmap.bin` |
| radio-browser.info station list | community data under radio-browser's terms | fetched at run time, cached on the user's card; not shipped |

All of these are compatible with the project's AGPL-3.0 licence. Nothing closed-source is needed.
