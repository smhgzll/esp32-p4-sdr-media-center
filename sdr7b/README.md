# sdr7b firmware: developer notes

User documentation (features, flashing, wiring) is in the [main README](../README.md).
This file is for people who want to change the code.

## Source layout (`main/`)

| File | Role |
| --- | --- |
| `app_main.c` | start-up: NVS, display (BSP), audio, Bluetooth manager, radio, SSTV, UI, console |
| `radio.c` | owns the esp_rtl_sdr driver: start/retune/gain, IQ block pool, DSP task, apps (listen / ADS-B / AIS / ISM / DAB), DAB scan, settings in NVS |
| `dsp.c`, `dsp_util.c` | NCO, decimating FIRs, WFM (+ stereo PLL), NFM, AM, SSB, spectrum FFT, zoomed spectrum (shift, half-band decimators, 2048-point FFT) |
| `audio_out.c` | audio router: converts once, stereo ring for the ES8311 speaker and the optional PCM5102A (second I2S), copy into the Bluetooth queue; output set and fallback from `audio_route.c` |
| `ui_theme.c` | themes: semantic palettes (Graphite, Nord, Mocha, Tokyo Night, two night themes) through `ui_hex` / `ui_col565`, one widget style for every page (a child LVGL theme), one type scale (14/16/20/48) with Latin Extended fallback fonts (`fonts/`); costs nothing per frame; switching rebuilds the UI in place (`ui_rebuild`) |
| `audio_eq.c`, `ui_eq.c` | audio DSP for every source before the volume: 10-band graphic EQ (RBJ peaking, band-interaction compensation), auto preamp, peak limiter; lock-free settings hand-over; EQ page |
| `audio_route.c` | pure output-selection rules (speaker / PCM5102A / Bluetooth, fallback while a Bluetooth device is away) |
| `bt_manager.c` | Bluetooth manager: one worker task for the C6 link, both audio hosts, scan / pair / connect / forget, auto-reconnect, modes (STANDARD / LE AUDIO / CLASSIC AUDIO), bond store in NVS (`bt_kvcache.c` RAM cache), C6 firmware check / install, crash guard |
| `bt_sm.c` | pure connection state machine, reconnect backoff, mode-change (HCI ownership) rules |
| `bt_audio_sink.c`, `bt_sink_core.c`, `bt_pcm_ring.c`, `bt_asrc.c` | Bluetooth output: SPSC queue, prefill / underrun / stale-cut logic, drift-correcting windowed-sinc resampler, worker that feeds LC3 / SBC |
| `bt_firmware.c`, `bt_fwcheck.c` | ESP32-C6 firmware: version over RPC, HCI capability probe, carried image check (SHA-256), install rules, `bt c6 reset` for UART recovery |
| `bt_console.c`, `ui_bt.c` | `bt` / `out` console commands; Bluetooth and C6 firmware pages, tab-bar indicator |
| `ui.c` | LVGL 9 user interface (all tabs) |
| `console.c` | serial commands |
| `rds.c`, `aprs.c`, `pocsag.c`, `acars.c` | decoders on the radio audio / FM multiplex |
| `adsb.c`, `ais.c`, `ism.c` | decoders that take over the tuner |
| `dab_ofdm.c`, `dab_fic.c`, `dab_msc.c`, `dab_viterbi.c`, `dab_rx.c` | DAB physical layer, FIC (ensemble, services, PTy, time) |
| `dabplus.c`, `dab_player.c` | DAB+ superframes, RS, PAD/DLS; FAAD2 decoding to 48 kHz stereo |
| `dab_mot.c`, `dab_sls.c` | MOT slideshow reassembly; JPEG (hardware decoder) / PNG decoding |
| `sstv.c`, `sstv_rx.c` | SSTV decoder; microphone / radio input and microSD saving |
| `atv.c`, `atv_sync.c`, `atv_channels.c` | analog TV decoder (portable C): AM demodulation, sync slicer, line PLL, vertical sync, frame rendering; standards and channel plans |
| `atv_rx.c` | analog TV on the board: settings / stored channels (NVS), scan, AFC, gain, frame triple buffer, snapshots, IQ capture |
| `ui_atv.c`, `ui_priv.h` | TV tab and fullscreen view; helpers shared with `ui.c` |
| `sdr_perf.c`, `ui_perf.c` | sample-rate benchmark (runs as `RADIO_APP_BENCH`), per-dongle profiles in NVS, STANDARD / PERFORMANCE / MANUAL modes, adaptive fallback for TV, per-core CPU load (idle hooks); the SDR PERFORMANCE page |
| `sdcard.c` | microSD mount shared by SSTV and TV |
| `usb_info.c` | read-only USB descriptor inventory (second USB host client) |
| `msglog.c` | message log shown on the MESSAGES tab |
| `net_audio.c` | the media source manager: one non-radio source at a time (AirPlay, DLNA / web radio, Audio CD, music files), read-ahead buffer, resampling to 48 kHz, metadata and cover art, end of stream |
| `cd_player.c`, `cd_plan.c`, `cd_meta.c` | Audio CD: drive task (esp_usb_host_atapi), reader with gapless read-ahead, data discs at `/cd`; pure play logic (order, segment map, de-emphasis, disc ID); MusicBrainz / Cover Art Archive with a cache on the card |
| `media_usb.c` | USB sticks at `/usb` (usb_host_msc); mass storage that is not an optical drive is routed here |
| `media_file.c`, `media_pcm.c`, `media_tags.c` | music file player (WAV, AIFF, FLAC, MP3, AAC/ADTS, M3U), queue, shuffle / repeat, resume; pure PCM / header parsers, half-band decimator, tag parsers |
| `media.c` | MEDIA tab source list and states, transport for whichever source plays, web radio list, `media` / `cd` / `audio` console commands |
| `media_viz.c` | spectrum (2048-point FFT, log bands) and VU meter maths for the visualisers |
| `ui_media.c`, `ui_cd.c`, `ui_files.c`, `ui_np.c`, `ui_queue.c`, `ui_art.c`, `ui_net.c` | MEDIA tab, CD page, file browser and web radio list, player & queue page, shared cover art, AirPlay / DLNA page |
| `ui_vlist.c` | long lists drawn by one object, only the rows in view (queue, CD tracks, radio stations) |
| `radiomap.c`, `radiomap_parse.c`, `worldmap.c`, `ui_radiomap.c` | World radio: radio-browser.info's station list (paged CSV download, card cache), its streaming JSON / CSV parser, the Natural Earth map renderer (`worldmap.bin` from `tools/gen_worldmap.py`), the map page |

Components (`components/`): `faad2`; Bluetooth from
[esp32-p4-c6-le-audio](https://github.com/ernimen7/esp32-p4-c6-le-audio) 0.2.1 - `p4_le_audio` (with liblc3
v1.1.3), `p4_bt_classic` (with three `br_ll` sources) and the patched `espressif__esp_hosted` 1.4.0. Every change
sdr7b made to them is listed in their `PATCHES*.md`. `bt_c6/` holds the experimental C6 image and how it was
built. Design, safety rules and the hardware test plan: [docs/BLUETOOTH.md](docs/BLUETOOTH.md).
Media: `esp_usb_host_atapi` (USB optical drives, Apache-2.0, changes in its `SDR7B_CHANGES.md`) and `netcodecs`
(minimp3, dr_flac). Network audio: [docs/NETWORK.md](docs/NETWORK.md); media centre: [docs/MEDIA.md](docs/MEDIA.md).

## Tasks and memory

- **Core 0:** the USB driver (its task is pinned there: `usb_task_core_id = 0`), LVGL,
  audio and the AAC, slideshow and SSTV tasks.
- **Core 1:** the DSP task, which runs the active receiver. With the USB task on core 1 the
  TV decoder lost blocks; pinned to core 0, 0 drops at 2.4 MS/s.
- **Every task that runs FAAD2 needs ~96 KB of stack** (HE-AAC v2 with SBR / PS takes ~60 KB): `dab_player`,
  `dlna_play` (streams, web radio) and `media_file`, all in PSRAM. 28 KB overflowed on an AAC web radio stream.
- **Stream player below LVGL:** `dlna_play` runs at priority 5, under the LVGL task (6). At a higher priority a
  decoder stuck on a broken stream froze the screen (task watchdog on IDLE0); the network buffer carries the sound.
- **HTTP response headers:** in IDF 5.5 `esp_http_client_get_header()` returns the *request's* headers. Read
  response headers (`icy-metaint`, `Content-Type`) in `HTTP_EVENT_ON_HEADER`.
- **`malloc` up to 4 KB goes to internal RAM** (`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=4096`). HTTP clients use an
  8 KB `buffer_size` so their buffers land in PSRAM.
- **Wi-Fi through the C6** (esp_hosted over SDIO) reaches ~110-140 kB/s on TCP even from the local network; the
  lwIP receive window is 65534 bytes (`sdkconfig.defaults`). The bottleneck is not found yet.
- **`MALLOC_CAP_INTERNAL` can return LP RAM** (0x5010xxxx), which costs ~200 cycles per load.
  Hot buffers use `dsp_alloc_fast()` (TCM, then internal DMA-capable RAM, then PSRAM).
  Decoder buffers that end up in PSRAM measured no slower (they stay in cache).
- **Delivered samples:** `radio_rx_bytes()` counts what the driver delivered. The RTL2832U
  drops samples silently when its FIFO overflows (seen at 3.0 MS/s), so `sdr_perf.c`
  compares it with the programmed rate.
- **Internal RAM is tight.** Large buffers live in PSRAM: `dsp_alloc()` puts anything over
  2 KB there. LVGL allocates from PSRAM (`lv_mem_psram.c`, `CONFIG_LV_USE_CUSTOM_MALLOC`). With the C library
  malloc, the UI took ~116 KB of internal heap and left 3 KB at boot, and 8.6 KB while FM streamed. With PSRAM
  it leaves 74 KB (FM) and 61 KB (TV, largest block 30 KB).
- **USB:** bulk buffers are in PSRAM (`CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM`).
- **JPEG engine:** the hardware JPEG engine is created at boot, while internal DMA memory is
  still free.
- **Bluetooth:** nothing of esp_hosted runs until Bluetooth is switched on (patch 11); its tasks are pinned to
  core 0 (patch 12), the LC3 / SBC encoders run on core 0 at priority 17 (below the USB tasks at 18..20), the
  sink worker at 16. The manager's worker exists only once Bluetooth was switched on; its stack is in PSRAM and
  it never writes flash (`bt_manager_service()` does, from the UI timer). The esp_hosted transport costs 10 KB of
  internal heap (stacks in PSRAM, patch 13); the manager refuses to start it below 32 KB free / an 8 KB block. The microSD card shares the SDMMC controller
  with the C6 (slot 0 / slot 1) and is mounted under esp_hosted's SDMMC lock.

## Build variants

- `sdkconfig.defaults` builds for ESP32-P4 silicon rev v3.x.
- For rev v1.x, add `sdkconfig.defaults.rev1` and build into `build-rev1/`. `flash.sh`
  picks the right one by itself.
- After changing `sdkconfig.defaults`, delete `sdkconfig` and `build-rev1/sdkconfig` so the
  new defaults take effect.

## Host tests

The decoders are plain C and are tested on a PC with stubs in `tests/host/stubs`.
Each test file has its build command at the top. For example:

```bash
cd tests/host
cc -O2 -I stubs -I ../../main test_dsp.c ../../main/dsp.c ../../main/dsp_util.c -lm -o test_dsp && ./test_dsp
cc -O2 -I stubs -I ../../main test_sstv.c ../../main/sstv.c ../../main/dsp_util.c -lm -o test_sstv && ./test_sstv
```

Tests: `test_dsp` (all demodulators, FM stereo), `test_rds`, `test_aprs`, `test_pocsag`,
`test_acars`, `test_adsb`, `test_ais`, `test_ism`, `test_dabplus`, `test_dab_mot`,
`test_sstv`, `test_atv` (178 checks; 181 with a HackTV capture as argument), `test_bt_audio` (143 checks with the
C6 image as argument: ring, resampler, sink against drifting clocks, routing, state machine, arbitration, C6 image
and compatibility rules, bond cache - build line at the top of the file), `test_audio_eq` (67 checks: band gains
measured with sines, curve vs. measurement, auto preamp, limiter ceiling, mono == stereo, live changes, extremes).
`test_cd_plan` (460: CD play order, gapless segment map, de-emphasis, disc ID), `test_media_tags` (34),
`test_media_pcm` (41), `test_media_viz` (21), `test_radiomap` (135: station list parser, JSON and CSV),
`test_worldmap` (178: map data, projection, drawing) - see [docs/MEDIA.md](docs/MEDIA.md).
`test_dab_rx` needs a DAB IQ recording (CU8, 2.048 MS/s). `atv_tool` makes test captures and
replays recordings (`atv_tool decode cap.cu8 --notch <Hz> --notch2 <Hz>`).

Analog TV tools (see [docs/ATV.md](docs/ATV.md)):
- `atv_sim.c`: TV transmitter and RTL-SDR front-end model used by `test_atv`.
- `atv_tool`: `gen` makes a test capture, `rtl` passes an external IQ file (for example
  from HackTV) through the RTL-SDR model, `decode` decodes any CU8 recording to PGM frames.
- `atv_dump.py`: fetches raw IQ from the board over the USB-UART (`atv dump`).

```bash
cc -O2 -I stubs -I ../../main test_atv.c atv_sim.c ../../main/atv.c ../../main/atv_sync.c \
   ../../main/atv_channels.c ../../main/dsp_util.c -lm -o test_atv && ./test_atv [hacktv.cu8]
```
