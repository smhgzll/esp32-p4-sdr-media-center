# Network: Wi-Fi, web remote control, AirPlay, DLNA, favourites

All of it runs over the on-board ESP32-C6 (Wi-Fi radio, esp_hosted over SDIO); lwIP, the servers and the decoders run
on the P4. Everything is **off until Wi-Fi is switched on** in Settings > WI-FI.

## Status (tested on the board 2026-11-28)

| Part | State |
|---|---|
| Wi-Fi station | works: scan (13-19 networks), join from the touch keyboard, rejoin at boot, NTP. Host tests `test_wifi.c` (73) |
| Web remote control | works: page (13 KB gzip), status / spectrum / DAB+ / favourites / EQ / ADS-B / AIS / Bluetooth API, live screen as JPEG (hardware encoder, ~0.4 s, 30-65 KB) with remote touch. Host tests `test_web.c` (38); page script smoke-tested against the board's JSON |
| AirPlay (iPhone, iOS AirPlay/1005) | works: ALAC 44.1 kHz encrypted, cover art, title / artist / album, track time, volume. A 5-minute run: 16 299 packets, 0 lost, 32 resend requests all answered. Host tests `test_alac.c` (bit-exact vs ffmpeg), `test_raop.c` (50), `test_aes128.c` (16); `airplay selftest` passes on the board |
| DLNA renderer | plays URLs on the board: WAV, MP3, FLAC served from a PC (web "Play URL"), Turkish titles shown; not yet tried with an Android control point. Host tests `test_dlna.c` (51) |
| Internet radio (2026-12-07) | MP3 and AAC stations over http and https play through the DLNA player from the MEDIA tab's World radio page, with ICY titles ([MEDIA.md](MEDIA.md#web-radio)) |
| Favourites | built; host tests `test_fav.c` (53); not yet exercised on the board |

Found on the board and fixed:
- **Internal RAM:** the new code's static buffers took ~59 KB of internal RAM (8 KB left while FM played, the DSP slowed down and the task watchdog fired). They live in PSRAM now (`EXT_RAM_BSS_ATTR`); 43 KB free with FM + Bluetooth, ~28 KB with Wi-Fi connected too.
- **AES:** the P4's hardware AES needs DMA descriptors in internal RAM for every packet and failed for each one (no sound, the error log froze core 0). AirPlay decrypts in software now (`aes128.c`, a few % of a core).
- **No sound:** the network player kept 80 ms queued before the outputs, audio_out starts at 100 ms - nothing played. 150 ms now.
- **Dropouts:** lwIP's UDP mailbox held 6 packets; AirPlay's bursts overflowed it (~1 % lost). 64 now, and Wi-Fi power save is off while Bluetooth is off.
- **JPEG encoder:** creating it on the first request can fail for internal DMA memory, and IDF's failure path crashes - it is created at boot now.
- **DAB+ restarted the board with Wi-Fi on** (2026-11-30): FAAD2 took its many small HE-AAC / SBR blocks from internal RAM (`malloc` below 4 KB), the last ~26 KB; a few seconds later esp_hosted could not create a semaphore and asserted. `faad_malloc` uses PSRAM now (`components/faad2/src/libfaad/common.c`); DAB+ ran 90 s with Wi-Fi connected, internal heap steady at 25 KB, 0 CRC errors.

**Bluetooth Classic and Wi-Fi:** with the experimental C6 firmware, while Bluetooth Classic runs (paging a headphone), a Wi-Fi scan finds **no networks**. With Bluetooth off since boot it finds them all. Wi-Fi traffic with Bluetooth Classic streaming is not measured yet.

## Wi-Fi

Settings > **WI-FI**: switch on, SCAN, tap a network (tap again to join), type the password on the keyboard. Up to 6
networks are remembered (NVS on the P4, most recently used first; the C6 stores nothing). The station joins the most
recent saved network in range at start-up and after a loss (2 s, doubling to 60 s); a wrong password stops the
retries. HIDDEN... joins a network that does not broadcast its name. Enterprise (802.1X) networks are not supported.

Console: `wifi`, `wifi on|off`, `wifi scan`, `wifi connect "My net" "pass word"`, `wifi forget SSID`, `wifi diag`.

The clock is set from `pool.ntp.org` once connected (time zone `CONFIG_SDR7B_TZ`, default UTC+3).

Safety: the Wi-Fi start has the same crash guard as Bluetooth (a reset during the start keeps Wi-Fi off at the next
boot). Wi-Fi shares the C6 link with Bluetooth (`c6_link.c`); it never resets the C6 while a C6 firmware install runs.

## Web remote control

Open `http://<address>/` (shown in Settings and on the WI-FI page) or `http://sdr7b.local/`:
- **Radio**: frequency, step, mode, gain, squelch, volume, live spectrum (tap to tune), RDS, apps (FM/AM, DAB+, TV,
  ADS-B, AIS, 433 MHz), favourites back / add / forward, save song.
- **DAB+**: channel, Band III scan, ensembles, services, DLS.
- **Favourites**: lists, stations (play, reorder, rename, move, delete), saved songs.
- **Audio**: outputs (speaker, PCM5102A, Bluetooth), equaliser (on/off, presets, 10 bands, limiter).
- **Screen**: a screenshot of the display (BMP), optionally every 5 s.
- **Messages**: the decoder / system log.
- **System**: brightness, theme, de-emphasis, ppm, bias-T, Bluetooth on/off, AirPlay / DLNA on/off, play a URL.

There is no password: anyone on the same network can use it. It cannot change Wi-Fi, Bluetooth pairing or the C6
firmware. Changes run on the UI task like a touch (they write NVS, which the server's PSRAM-stack task must not do).

API: `GET /api/status`, `/api/spectrum`, `/api/dab`, `/api/eq`, `/api/favs`, `/api/log?after=N`,
`/api/screen.bmp[?top=1]`; `POST /api/cmd?op=...&a=..&b=..&s=..`; `POST /api/playurl?url=...`.

## AirPlay (iPhone, iPad, Mac)

Control Centre > AirPlay (or the AirPlay button of any app) > **SDR7B**. Any app plays: **YouTube Music**, Spotify,
Apple Music, podcasts. The phone's volume buttons work; title / artist / album appear on the "Now playing" page
(SAVE SONG keeps them in the favourites). A new sender takes over from the current one.

This is AirPlay 1 (RAOP): RTSP on TCP 5000, RTP on UDP 6000-6002, ALAC, AES-128 with the key the sender encrypts
for the AirPort Express RSA key (`main/raop_key.h`, the key every open-source AirPlay receiver carries). No AirPlay 2
(multi-room, HomeKit). Latency: about 1-2 s (fine for music, not for video lip-sync).

Console: `airplay` (status), `airplay on|off`, `airplay selftest` (RSA-OAEP, PKCS#1 signature and AES against fixed
vectors), `stream`, `stream stop`.

## DLNA (Android, Windows)

The board appears as the media renderer **SDR7B** in apps that can "cast" to DLNA/UPnP: BubbleUPnP, VLC, Hi-Fi
Cast, foobar2000, Windows Media Player / "Cast to device". They send a URL; the board fetches and plays it.

Formats: MP3, AAC (ADTS, HE-AAC), FLAC, WAV, L16. Not MP4/M4A (AAC in an MP4 container) or Ogg/Opus. Internet radio
works (ICY titles are shown and can be saved as songs). Seek: FLAC (exact), WAV / L16 (exact), MP3 / AAC (by byte
position). Gapless next track (SetNextAVTransportURI) is followed. https URLs work (certificate bundle).

YouTube Music on Android uses Google Cast, which an open device cannot receive; play YouTube Music from an iPhone over
AirPlay, or use an Android app that sends the phone's audio to a DLNA renderer.

Console: `dlna`, `dlna on|off`, `dlna play http://...`, `dlna stop`.

## While a network stream plays

The output switches from the radio to the stream (speaker, PCM5102A and Bluetooth all work; the equaliser applies).
If the radio is on FM/AM, DAB+ or TV, its RTL-SDR stream pauses (nothing to hear, frees both cores); ADS-B, AIS and
433 MHz keep decoding. STOP on the "Now playing" page (or `stream stop`) gives the output back to the radio.

## Favourites

FAV on the radio and DAB+ screens. Stations: FM/AM/SSB (frequency + mode, RDS name) and DAB+ services (channel +
service id), in up to 6 named lists (40 stations). Tap to select, tap again to play. Songs: SAVE SONG keeps what plays
now - RDS radiotext, DAB+ DLS, AirPlay / DLNA / ICY title - with the station and the time (50 songs). Kept in NVS.

## Resources

| | |
|---|---|
| Tasks (all PSRAM stacks, core 0) | `wifi_mgr` 5, `httpd` 4, `net_play` 15, `raop_rtsp` 6, `raop_rtp` 14, `dlna_play` 5 (96 KB stack for FAAD2; below LVGL's 6), `dlna_ssdp` 5, `radiomap` 4 (World radio list), mDNS |
| lwIP TCP | receive window 65534 bytes, receive mailbox 48 (`sdkconfig.defaults`) |
| PSRAM | network buffer 512 KB (allocated at the first stream), AirPlay ~380 KB, DLNA ~100 KB, web ~80 KB |
| Sockets | `CONFIG_LWIP_MAX_SOCKETS=20` |
| lwIP / TLS memory | PSRAM first (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP`, `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC`) |
| Third-party code | minimp3 (CC0), dr_flac (public domain / MIT-0) in `components/netcodecs`; FAAD2 (already used by DAB+) |
