# SDR7B – ESP32-P4 SDR & Media Center

A standalone RTL-SDR receiver and multimedia center for the Waveshare ESP32-P4-WIFI6-Touch-LCD-7B, powered entirely by ESP32-P4 — no Linux or Raspberry Pi required.

**This project is built with AI:** the code and the documentation are written with an AI coding agent and tried on
a real board where possible. What has and has not been tested is listed in
[Status and known limits](#status-and-known-limits).

![DAB+ with slideshow](gallery/dab-number1-fm-slideshow.jpg)

## What's new in v0.3.1

- **Zoom** on the RADIO spectrum: **−** / **+** go from 1x (960 kHz) to 32x (30 kHz, 29 Hz per pixel). It is a finer
  FFT of the zoomed part, not a stretched picture.
- **Waterfall** button: normal, small or off; the spectrum takes the space. **Lock** stops taps and drags on the
  spectrum from tuning. The buttons sit below the pictures, so pressing them never changes the frequency.
- **Stereo / Mono** switch for FM, above the mode.
- **Ham radio:** band presets for 80, 40, 30, 20, 17, 15, 12 and 10 m and a 10 Hz tuning step.
- **Fixed:** the bias-T lost its power when the receiver changed mode (for example FM to DAB+ and back), although
  the switch still said "on". Unplugging the dongle now switches it off. (The voltage on the antenna socket has not
  been measured yet.)
- **RTL-SDR driver** updated from 0.9.4 to 0.99.

## What's new in v0.3.0

| | | |
| --- | --- | --- |
| ![MEDIA tab](gallery/media-tab-audio-cd.jpg) | ![World radio](gallery/world-radio-map.jpg) | ![Audio CD with cover](gallery/player-audio-cd-cover.jpg) |
| MEDIA tab with an Audio CD playing | World radio | Audio CD with its cover from Cover Art Archive |
| ![Spectrum](gallery/player-spectrum.jpg) | ![USB DVD drive](gallery/setup-usb-dvd-drive.jpg) | ![MP3s from a data CD](gallery/media-data-cd-mp3.jpg) |
| Spectrum of the audio sent to the outputs | With an ASUS USB DVD writer | MP3s from a data CD |

- **Media centre** (new MEDIA tab, **partly tested on the board**: an Audio CD, MP3s from a data CD and web radio
  play):
  - **Audio CD** from a USB CD/DVD drive: track list, CD-TEXT, gapless playback, shuffle, repeat, eject, read
    speed, de-emphasis. With Wi-Fi it also looks up the album and its cover on MusicBrainz / Cover Art Archive.
  - **Music files** from a USB stick, the microSD card or a data CD: WAV, AIFF, FLAC, MP3, AAC (ADTS) and M3U
    playlists, with tags, cover art, gapless MP3, shuffle, repeat and resume.
  - **World radio** (needs Wi-Fi): about 23 000 internet radio stations from
    [radio-browser.info](https://www.radio-browser.info) on a world map drawn on the board. Stations close together
    form one bubble with their number. Tap a bubble to zoom in on it and tap a station to play it. The side panel
    lists the stations in view, the most listened first, or all countries by number of stations. The list is kept on
    the microSD card: the first download takes about 5 minutes, after that it loads in seconds.
  - **My list:** your own stations from `webradio.m3u` on the microSD card. Streams play over http and https: MP3,
    AAC and FLAC.
  - **Player & queue** page: cover, level meters, spectrum or a spinning disc on the left, the queue on the right.
    Meters and spectrum come from the real audio and can use the whole width.
  - What is not there yet (M4A, OGG/Opus, ripping, SMB, podcasts, video, photos, Bluetooth input) is listed in
    [sdr7b/docs/MEDIA.md](sdr7b/docs/MEDIA.md).
- **Network** through the board's own ESP32-C6. It stays off until you switch it on in Settings → WI-FI
  ([sdr7b/docs/NETWORK.md](sdr7b/docs/NETWORK.md)):
  - **Wi-Fi:** scan, join from the touch keyboard, up to 6 remembered networks, clock from the internet.
  - **Web remote control:** open `http://sdr7b.local/` in a browser on the same network to tune, pick DAB+
    stations, change the outputs and the equaliser, and see the screen.
  - **AirPlay:** an iPhone or iPad plays to **SDR7B** from any app, with title, artist, cover and volume.
  - **DLNA renderer:** apps that "cast" to DLNA/UPnP (BubbleUPnP, VLC, foobar2000, Windows "Cast to device") play
    MP3, AAC, FLAC and WAV on the board.
  - **Favourites:** the **FAV** button on RADIO and DAB+ keeps stations in up to 6 lists and saves the song that is
    playing.
- **New look:** themes Graphite, Nord, Mocha, Tokyo Night, Night (little blue light) and Red night; one type scale;
  Turkish and other Latin letters (ş ğ İ ı é ü ...) in titles and names.

### v0.2.0

- **Analog TV** (TV tab): PAL, SECAM and NTSC in monochrome, with a channel scan, stored channels and a canceller
  for interfering carriers. On the board, UHF 48 locks at 25 frames/s. Details in
  [sdr7b/docs/ATV.md](sdr7b/docs/ATV.md).
- **SDR PERFORMANCE** (Settings): a benchmark of every sample rate from 0.96 to 3.2 MS/s; STANDARD, PERFORMANCE and
  MANUAL modes, plus an adaptive fallback. It also catches the RTL2832U silently dropping 20 % of the samples at
  3.0 MS/s.
- **Bluetooth audio** (experimental, Settings → BLUETOOTH AUDIO): every source through the board's own ESP32-C6.
  Tested with Soundcore R50i earbuds over Classic A2DP. Needs experimental ESP32-C6 firmware, which you install
  yourself after safety checks ([details](#bluetooth-headphones-and-speakers-experimental)).
- **Equaliser:** 10 bands, presets, automatic preamp and a limiter, for every source and every output. The **EQ**
  button sits next to the volume on RADIO and DAB+.
- **Audio output:** speaker, PCM5102A and Bluetooth in any combination.
- **More free memory:** LVGL keeps its objects in PSRAM, so ~70 KB of internal RAM stays free while FM plays
  (was ~9 KB).

## Features

| Tab | What it does |
| --- | --- |
| **RADIO** | Live spectrum and waterfall (960 kHz wide, **zoom** to 30 kHz). Tap to tune, drag to fine-tune, or lock it. WFM (with **FM stereo** and **RDS**), NFM, AM, USB, LSB. Keypad, presets including the HF ham bands, volume, gain, squelch. |
| **DAB+** | Band III scan, station list with programme type and bitrate. Plays HE-AAC v2. Shows **slideshow** (cover art / logos), scrolling text (DLS), ensemble, country, broadcast time and signal quality. |
| **TV** | **Analog TV** (PAL B/G, I, D/K, SECAM, NTSC; monochrome). Live picture with sync recovery and interlace, fullscreen, signal-based channel scan with stored and named channels, TV sound (one at a time), snapshots. Details in [sdr7b/docs/ATV.md](sdr7b/docs/ATV.md). |
| **AIRCRAFT** | ADS-B (1090 MHz) table and radar view, with distance if you set your location. |
| **SHIPS** | AIS (161.975 / 162.025 MHz) vessel list. |
| **MEDIA** | Audio CD (USB drive), music files (USB stick, microSD, data CD), web radio with a world map of stations, AirPlay and DLNA in one place, with a shared Now Playing panel, a player & queue page, EQ, outputs and volume. Audio CD, MP3s from a data CD and web radio tried on the board, the rest not yet. Details in [sdr7b/docs/MEDIA.md](sdr7b/docs/MEDIA.md). |
| **MESSAGES** | Decoded RDS, APRS, POCSAG, ACARS and system messages, with filters. |
| **433** | 433.92 MHz ISM monitor (remotes, weather sensors). |
| **SSTV** | Slow-scan TV pictures from the **on-board microphones** or from the radio audio (e.g. ISS on 145.800 MHz). Automatic mode detection (VIS), slant correction, saves to microSD. |
| **SETTINGS** | Brightness, **themes** (Graphite, Nord, Mocha, Tokyo Night, Night with little blue light, Red night), **audio output (speaker / PCM5102A / Bluetooth, any combination)**, **10-band equaliser** for every source, **Bluetooth audio** (experimental), **Wi-Fi**, frequency correction, FM de-emphasis, bias-T, your location, USB device info (incl. declared power draw), system status. |

More:

- **External DAC:** optional PCM5102A I2S DAC for real stereo line/headphone output, next to
  the built-in speaker. See [Connecting a PCM5102A DAC](#connecting-a-pcm5102a-dac).
- **Bluetooth audio (experimental):** LE Audio earbuds and Bluetooth Classic (A2DP) headphones
  and speakers through the board's own ESP32-C6, for every source. Tested on the board with
  Classic A2DP earbuds; LE Audio has not been tried with a device. It needs experimental
  ESP32-C6 firmware, which the firmware carries but installs only on your request after safety
  checks. See
  [Bluetooth headphones and speakers](#bluetooth-headphones-and-speakers-experimental).
- **Network (optional):** Wi-Fi, a web remote control, AirPlay and DLNA through the board's own ESP32-C6. See
  [sdr7b/docs/NETWORK.md](sdr7b/docs/NETWORK.md).
- **SSTV modes:** Martin M1/M2, Scottie S1/S2/DX, Robot 36/72, PD 50/90/120/160/180/240/290.
- **Settings are saved** across power cycles. The volume always starts at 5 %.
- **Serial console** to control everything from a PC.
- Only one dongle, so one task at a time: starting DAB+, TV, ADS-B, AIS or 433 takes over the
  tuner, and **STOP** returns to the radio.

## Gallery

| | |
| --- | --- |
| ![DAB+ station list](gallery/dab-station-list.jpg) | ![DAB+ slideshow](gallery/dab-alem-fm-slideshow.jpg) |
| DAB+ station list | DAB+ slideshow and station info |
| ![Settings](gallery/settings-usb-audio-output.jpg) | ![PCM5102A wired up](gallery/dab-with-pcm5102a-wiring.jpg) |
| Settings: audio output, USB devices | Running with a PCM5102A DAC |
| ![Analog TV](gallery/tv-analog-pal-ch48.jpg) | ![Colour themes](gallery/themes-blue-night-red-amber.jpg) |
| Analog TV, PAL UHF 48 (Warm theme) | Colour themes: Blue, Night, Red night, Amber |
| ![Bluetooth audio](gallery/bluetooth-audio.jpg) | ![Equaliser](gallery/equaliser.jpg) |
| Bluetooth audio (experimental C6 firmware 1.5.4) | 10-band equaliser, Loudness preset |
| ![SDR performance](gallery/sdr-performance.jpg) | ![Settings](gallery/settings-theme-eq-bluetooth.jpg) |
| SDR PERFORMANCE: sample-rate benchmark | Settings: theme, outputs, EQ, Bluetooth |

Video: [FM spectrum and waterfall](gallery/fm-spectrum-waterfall.mp4). All pictures are in
[`gallery/`](gallery/). The v0.3.0 photos are under [What's new](#whats-new-in-v030). The screenshots here
were taken on the board with earlier versions (console `shot`), so the themes and some pages look different now.

## What you need

- **Waveshare ESP32-P4-WIFI6-Touch-LCD-7B** (1024×600, ESP32-P4).
- **An RTL-SDR dongle:** RTL-SDR Blog V3, Blog V4 / V4L or Nooelec NESDR SMArt v5. This is the list the
  [esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr) driver supports. **Only the Blog V3 has been tested
  with this project.** For HF (below 24 MHz) see [Status and known limits](#status-and-known-limits).
- **A proper antenna** for the band you want. A Wi-Fi antenna only works for strong signals.
- **A 5 V / 2 A power supply.** A laptop USB port may not be enough for the board plus the
  dongle.
- Optional: a **microSD card** (SSTV pictures) and a **PCM5102A** DAC module.

## Install the firmware (no build needed)

Ready-made images are in [`release/`](release/). Each one is a single file that you write at
address `0x0`.

**1. Pick the right file.** The ESP32-P4 chip comes in two silicon revisions, and their
images are not interchangeable:

| Chip revision | File |
| --- | --- |
| v3.x (current boards) | `sdr7b-v0.3.1-esp32p4-rev3.bin` |
| v1.x (early boards) | `sdr7b-v0.3.1-esp32p4-rev1.bin` |

Not sure which you have? The flasher prints it (`Chip is ESP32-P4 (revision v3.2)`), or run:

```bash
pip install esptool
python -m esptool --chip esp32p4 -p PORT chip_id
```

**2. Connect** the board's Type-C port labelled **"USB to UART"** to your PC.
`PORT` is `/dev/ttyACM0` on Linux, `COM3` (or similar) on Windows, and
`/dev/cu.usbmodem…` on macOS.

**3. Flash.** Use either of these:

- **Browser:** open the [Espressif web flasher](https://espressif.github.io/esptool-js/)
  in Chrome or Edge, click **Connect**, set the address to `0x0`, choose the `.bin` file and
  click **Program**.
- **Command line:**

  ```bash
  python -m esptool --chip esp32p4 -p PORT write_flash 0x0 sdr7b-v0.3.1-esp32p4-rev3.bin
  ```

If the port does not show up, hold **BOOT**, press and release **RESET**, then release
**BOOT** and try again. Check the download with `SHA256SUMS.txt` if you like.

**Writing the full image at `0x0` resets the saved settings.** That includes stations, theme, EQ and
Bluetooth pairings. To update from an older version and keep them, use the app-only file instead. It is on the
[GitHub release](https://github.com/smhgzll/esp32-p4-sdr-media-center/releases): `sdr7b-v0.3.1-esp32p4-rev3-app.bin`, or the
`rev1` one. Write it at `0x20000`:

```bash
python -m esptool --chip esp32p4 -p PORT write_flash 0x20000 sdr7b-v0.3.1-esp32p4-rev3-app.bin
```

The Bluetooth audio feature also needs the experimental ESP32-C6 firmware. The image carries it, but installs
it only when you ask for it; see [Bluetooth](#bluetooth-headphones-and-speakers-experimental).

## Build from source

You need [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/get-started/)
**v5.5.x** (tested with v5.5.6). All other dependencies are downloaded on the first build.

```bash
git clone https://github.com/smhgzll/esp32-p4-sdr-media-center.git
cd esp32-p4-sdr-media-center/sdr7b
. ~/esp/esp-idf-v5.5.6/export.sh        # or the ESP-IDF terminal on Windows

./flash.sh /dev/ttyACM0                 # detects the chip revision, builds, flashes, opens the monitor
```

`flash.sh` needs bash (Linux, macOS). On Windows, or to do it by hand:

```bash
# v3.x chips
idf.py build flash monitor -p PORT

# v1.x chips
idf.py -B build-rev1 -D SDKCONFIG=build-rev1/sdkconfig \
       -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.rev1" \
       build flash monitor -p PORT
```

To make a single release image yourself:

```bash
python -m esptool --chip esp32p4 merge_bin -o sdr7b.bin \
  --flash_mode dio --flash_freq 80m --flash_size 32MB \
  0x2000 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0x20000 build/sdr7b.bin
```

## Connecting a PCM5102A DAC

The board's own speaker is mono. A PCM5102A module (the common purple "GY-PCM5102" board)
gives you stereo output to headphones or an amplifier. Both outputs can work at the same time.

Use the **left 12-pin IO header** on the back (labelled `3V3 GND IO2 IO3 … IO34 IO36`):

| Board (IO header) | PCM5102A | |
| --- | --- | --- |
| `3V3` | `VIN` | power |
| `GND` | `GND` | |
| `IO28` | `BCK` | bit clock |
| `IO29` | `LCK` | word clock (LRCK) |
| `IO30` | `DIN` | audio data |
| `IO31` | `A3V3` | presence detect (see below) |
| — | `SCK` → `GND` | the DAC makes its own clock from BCK |

Solder jumpers on the back of the module: **FLT = L, DEMP = L, XSMT = H, FMT = L**.
If XSMT is left open, the DAC stays muted.

**Presence detect:** the PCM5102A cannot be queried by the firmware, so the IO31 wire tells
it that a powered DAC is there. Any 3.3 V point on the module works if yours has no `A3V3`
pin. Without this wire, type `dac force on` in the serial console once.

**Select it** in **SETTINGS → Audio output**: switch on *Speaker*, *PCM5102A* and/or
*Bluetooth*, in any combination. The PCM5102A button is enabled only while the DAC is detected. If the DAC is unplugged, audio falls
back to the speaker by itself. FM stereo and DAB+ stereo are played in stereo on the DAC; the
speaker gets the mono mix.

Do not use the right-hand IO header (IO46–IO52): it is on a different, adjustable voltage
rail. Also avoid IO34 and IO36, which are boot strapping pins.

Want 5 V for the module instead? Take it from pin `5V` of the CAN or RS485 header. The
signals stay at 3.3 V, which is fine.

## Using it

- **Ports:** the dongle goes into **USB-A**. The **"USB to UART"** Type-C port is for flashing
  and the serial console.
- **SSTV with the microphones:** open the SSTV tab, press **MIC** and play the SSTV sound
  near the board. Keep the level bar about half full; use *Mic gain* if needed. Pictures
  start on their own. If you missed the start, pick the mode and press **START**.
- **SSTV from the radio:** press **ISS 145.800 FM** (or tune anywhere and press **RADIO**).
- **DAB+:** press **SCAN** once to find the ensembles in your area, then tap a station.
- **TV:** see [below](#tv).
- **If the screen is upside down:** run `idf.py menuconfig` → *sdr7b receiver* →
  *Rotate display 180*.

### TV

Analog TV needs a transmitter that is still on air near you. Many countries have switched
off. The scan only stores channels where it finds real TV line and field sync.

1. Open the **TV** tab and press **SCAN**. Pick the bands, or *All bands* (about a minute).
2. **CH ◀ / CH ▶** step through the channels found. **FREQ** tunes any frequency.
   The list button shows stored channels; there you can **name** a channel.
3. Tap the picture for **fullscreen**. Tap again for the control bar (**ASPECT**: 4:3 / fit /
   stretch).
4. **SND** switches to the TV sound and **PIC** back to the picture. One dongle cannot
   receive both at once.
5. Use the **gear** button for the standard (PAL B/G is the default), channel plan, sample
   rate, noise reduction, sync and alignment options.

What to expect:
- **Black and white**, about 125 samples of real detail per line at 2.4 MS/s, 25 frames/s.
  When the decoder is busy (strong interference), every other frame is drawn.
- **Interference** (a steady carrier inside the channel makes diagonal stripes) is removed
  automatically; the line under the controls says which frequency.
- A good outdoor antenna helps a lot. The picture needs roughly 15 dB more signal than FM.
- *NO SIGNAL* means no line sync. *SYNC LOST* means lines are locked but not the fields.

### Sample rate (Settings → SDR PERFORMANCE)

The RTL-SDR's sample rate is set in software only; nothing is overclocked in hardware.
The page shows the live stream (requested / programmed / delivered rate, USB errors,
dropped blocks, DSP and CPU load, free memory) and a **benchmark**:

1. **RUN** tests every rate from 0.96 to 3.2 MS/s: first raw IQ (are all samples
   delivered?), then with the TV decoder working on a generated picture (does the CPU keep
   up?). About 3 minutes; the tuner returns to the previous app afterwards. **EXTENDED**
   also runs the best rate for 90 s.
2. Each rate is classed **stable**, **marginal**, **unstable** or **unsupported**. Results
   are stored per dongle.
3. **STD** uses the TV panel's rate (2.4 MS/s). **PERF** uses the highest verified rate if it
   is higher. **MAN** uses the rate picked in the list (the list shows each rate's result).
4. **Fallback** (on by default) steps the TV rate down if samples are lost or the CPU is
   overloaded for 10 s, at most once every 30 s.

Only analog TV changes its rate this way. DAB+, ADS-B and the radio keep the rates their
decoders need. If a rate loses samples, the TV page says so in red.

On the author's board (RTL-SDR Blog V3): every rate up to 3.2 MS/s delivers all samples
**except 3.0 MS/s, where only 80 % arrive**. The TV decoder is stable up to 2.048 MS/s
and marginal at 2.4 MS/s (see [sdr7b/docs/ATV.md](sdr7b/docs/ATV.md#hardware-results)).

### Equaliser

Tap **EQ** next to the volume on RADIO or DAB+, on the TV tab, or in **SETTINGS → Audio output**.
- **Controls:** 10 bands (31 Hz – 16 kHz, ±12 dB), presets (Bass boost, Loudness, Speech, Small speaker, AM/NFM
  less hiss…), automatic preamp, and a limiter so that a boost never clips. The curve on the page shows the
  result.
- **Where it applies:** to every source (FM, DAB+, AM, NFM, SSB) and on every output (speaker, PCM5102A,
  Bluetooth).
- **Cost:** about 3.4 % of a CPU core for stereo (measured on the board), half that for mono.
- **Console:** `eq`, `eq preset 3`, `eq band 0 +6`, `eq off`.

### Bluetooth headphones and speakers (experimental)

**SETTINGS → BLUETOOTH AUDIO**:
1. Switch Bluetooth on.
2. Choose **LE AUDIO** (LE Audio earbuds) or **CLASSIC AUDIO** (A2DP headphones and speakers).
3. Put your device in pairing mode, then tap **SCAN**, pick it and tap **CONNECT**.
4. Turn on *Bluetooth* under *Audio output*.

The list shows what each device offers, and nothing is paired without your choice. If the
device goes away, audio goes silent and the board reconnects. It moves to the speaker only if
you choose that.

**Before it can work**, the ESP32-C6 needs the experimental firmware from
[esp32-p4-c6-le-audio](https://github.com/ernimen7/esp32-p4-c6-le-audio). The stock C6 firmware
has neither LE Audio nor Classic Bluetooth.
- The firmware carries that image. **C6 FIRMWARE → CHECK COMPATIBILITY** unlocks
  **INSTALL** only after the C6 answers and the image verifies.
- You must also confirm a UART backup of the original C6 flash. This needs a 3.3 V USB-UART
  adapter on the H4 socket.

Classic A2DP is software Bluetooth on a BLE radio: expect some devices not to work. The
procedure, the backup and restore steps and the limits are in
[sdr7b/docs/BLUETOOTH.md](sdr7b/docs/BLUETOOTH.md).

### Serial console

Connect at 115200 baud to the "USB to UART" port and type `help`.

| Command | Action |
| --- | --- |
| `f 100.5` | tune (MHz) |
| `m wfm` | mode: `wfm` `nfm` `am` `usb` `lsb` |
| `v 30` | volume 0–100 |
| `g 29.7` / `g auto` | tuner gain |
| `sql -60` / `sql off` | squelch (dBFS) |
| `step 12500` | tuning step (Hz) |
| `zoom 1\|2\|4\|8\|16\|32`, `fall normal\|small\|off` | spectrum zoom, waterfall size |
| `mono on\|off` | FM: always mono, or stereo when the station has it |
| `tap <x> <y> [<x2> <y2> [ms]]`, `fbcheck [n]` | tests: a finger on the display; compare the panel with the drawn picture |
| `ppm 2` | frequency correction |
| `bias on` / `bias off` | bias-T: puts 4.5 V on the antenna cable, active antennas only |
| `rtlagc auto\|on\|off` | RTL2832 digital AGC; `auto` (default) turns it on only below 24 MHz (direct sampling) |
| `app listen\|adsb\|ais\|ism\|dab\|atv` | give the tuner to a decoder |
| `dab 12C`, `dabscan`, `dabls`, `dabplay <sid>` | DAB+ channel, scan, list, play |
| `atv start`, `atv scan [vhf\|uhf\|<MHz> <MHz>]`, `atv ch 32`, `atv freq 559.25` | analog TV; `atv help` lists the rest |
| `atv stats`, `atv debug on` | TV lock, timing, levels, fps |
| `sdr benchmark [extended\|stop]`, `sdr stats` | sample-rate benchmark and results |
| `sdr performance auto\|standard\|manual`, `sdr rate 2048000`, `sdr fallback on\|off`, `sdr profile reset` | TV sample-rate mode |
| `idle on` / `idle off` | stop / restart the RTL-SDR stream (e.g. before flashing) |
| `sstv off\|mic\|radio` | SSTV input |
| `dac onboard\|ext\|both`, `dac force on\|off` | speaker / PCM5102A output |
| `out speaker,dac,bt`, `out fallback wait\|mute\|speaker\|dac` | output set, and what plays while a Bluetooth device is away |
| `bt on\|off`, `bt mode le-audio\|classic\|standard`, `bt scan`, `bt devices`, `bt connect <n>`, `bt disconnect`, `bt forget <n>` | Bluetooth audio; `bt help` lists the rest |
| `bt stats`, `bt diag`, `bt firmware info\|check` | Bluetooth buffers, losses, latency; C6 firmware and checks |
| `bt connect-addr AA:BB:CC:DD:EE:FF` | connect a Classic headset by its address when the scan does not find it |
| `eq`, `eq on\|off`, `eq preset <n>`, `eq band <0-9> <dB>`, `eq preamp auto\|<dB>`, `eq bench` | equaliser |
| `bri 60` | screen brightness % |
| `tab radio\|dab\|tv\|media\|...\|eq\|bt\|perf\|cd\|player\|files\|webradio\|queue\|meters\|spectrum\|radiomap\|close`, `shot` | switch tab / open or close a page, screenshot (used for the gallery) |
| `theme graphite\|nord\|mocha\|tokyo\|night\|red` | theme |
| `media sources`, `media ls /usb`, `media play <file\|folder\|list.m3u>`, `media pause\|next\|prev\|stop`, `media goto <n>`, `media radio <n>` | music files and web radio; `media help` lists the rest |
| `cd info`, `cd toc`, `cd play [n]`, `cd eject`, `cd speed 4`, `cd deemph auto`, `cd lookup` | Audio CD; `cd help` lists the rest |
| `wifi`, `wifi on\|off`, `wifi scan`, `wifi connect "net" "password"`, `wifi forget <name>` | Wi-Fi |
| `airplay on\|off`, `dlna on\|off`, `dlna play <url>`, `stream`, `stream stop` | AirPlay and DLNA receivers, the stream that plays |
| `rmap`, `rmap load`, `rmap update` | World radio station list: status, load (from the card if it is there), download again |
| `audio`, `audio samplerate`, `audio bitperfect` | what the output is playing and at which rate |
| `usb` | connected USB devices |
| `s` | full status |
| `mem` | internal heap regions and the DMA-capable blocks in use, by size |
| `usbreset` | clear the driver's USB safe mode, then press RESET |

## Status and known limits

- **Tested on the board with real signals:** FM, FM stereo and RDS, DAB+ (audio, slideshow,
  text, programme types, time), PCM5102A output, USB info.
- **Tested with simulated signals:** ADS-B, AIS, APRS, POCSAG, ACARS, 433 MHz and SSTV.
  Real-world tuning may still be needed. Reports are welcome.
- **The rev1 image** is built but has not been tested on a rev1 board.
- **Media centre (MEDIA tab):** tested on a PC (CD play logic, tag and PCM parsers, filters, meters, station list
  parser, world map: 869 checks) and partly on the board:
  - An Audio CD and MP3s from a data CD play from an ASUS USB DVD writer. MusicBrainz and Cover Art Archive found
    the CD's album, titles and cover.
  - World radio: the station list loads (23 206 stations) and MP3 and AAC stations play over http and https. The map
    was driven from the serial console; tapping and dragging it by hand is not tried yet.
  - USB sticks, the microSD card as a music source, other file formats and USB hubs are not tried yet.
  - Output is always resampled to 48 kHz, so it is **not bit-perfect**.
- **Network:** tested on the board: Wi-Fi, the web remote control, AirPlay from an iPhone (a 5-minute run with
  0 packets lost) and DLNA with URLs from a PC. Not tried yet: favourites and DLNA from an Android app. The web
  remote control has no password, so anyone on the same network can use it. While Bluetooth Classic runs, a Wi-Fi
  scan finds no networks.
- **Wi-Fi is slow:** through the board's ESP32-C6, downloads reach about 110-140 KB/s even from a PC on the same
  network, and 50-70 KB/s from radio-browser. That is plenty for radio streams, but the first download of the world
  radio list (about 15 MB) takes about 5 minutes. The cause is not found yet.
- **Analog TV:** received on the board from real transmitters (UHF 48 and 23, PAL B/G): full
  lock, 25 frames/s decoded, interference cancelled. The TV decoder uses most of a CPU core
  at 2.4 MS/s, so higher sample rates (more detail) do not keep up.
  Monochrome only, and the picture and the TV sound cannot be received at the same time
  (see [sdr7b/docs/ATV.md](sdr7b/docs/ATV.md)).
- **Bluetooth audio (experimental):** tested on a PC (143 checks) and on the board:
  - **The test setup:** the experimental C6 firmware 1.5.4, installed from the board, and a pair of Soundcore
    R50i earbuds over Classic A2DP.
  - **What works:** FM stereo plays with 0 packets lost (SBC 44.1 kHz, bitpool up to 34, about 180 ms
    latency), the earbuds reconnect automatically, and the bitpool adapts to the link.
  - **Known limits:**
    - The inquiry did not find the R50i; connecting by address worked.
    - After the board restarts, the earbuds may not accept a reconnect until they are taken out of the case
      again.
    - LE Audio has not been tried with a device.
- **AM below 24 MHz (long, medium and short wave):** the RTL-SDR's tuner starts at about 24 MHz. Below that a
  Blog V3 (or Nooelec v5) samples the antenna directly with its 8-bit converter: no tuner, no amplifier, no
  filter. The board turns on the RTL2832's digital AGC there (the gain reads "HF auto"). Expect:
  - **A long wire is needed** - 10 m or more, outdoors if possible. The small whip or dipole of an RTL-SDR kit
    hears nothing on medium wave. Tested on the board with the kit antenna: no medium- or short-wave station,
    only the board's own interference (lines every 40-60 kHz). A pocket radio with a ferrite rod does much better
    on medium wave.
  - **FM stations can show up on HF** without a low-pass or FM band-stop filter: the 28.8 MHz converter folds
    88-108 MHz onto HF, and between 24 and about 30 MHz the tuner itself picks FM up on its harmonics.
  - **The spectrum folds at 14.4 MHz** in direct sampling: a signal at 10 MHz also shows up at 18.8 MHz. Only a
    filter in front of the dongle tells them apart.
  - **Blog V4 / V4L** have a real 28.8 MHz upconverter for HF, which the driver uses by itself, so the tuner with its
    amplifier and filters works below 24 MHz too. That should be clearly better than direct sampling, but it is not
    tested with this project. A strong medium-wave station can appear mirrored at 28.8 MHz minus its frequency
    (27.2-28.3 MHz, the lower end of 10 m).
  - **SSB on HF** (80-10 m) has only been checked with test signals on a PC, not with a real station.
- **Not supported:** old DAB (MP2) stations; only DAB+ is decoded.
- **One task at a time:** with one dongle, only one band can be received.
- **Power and hot-plugging:** plugging the dongle in while the board runs from a weak USB port
  can reset the board. The board's USB-A port always supplies 5 V.
- **Power draw:** the board has no current sensor. The USB page shows the dongle's *declared*
  maximum (500 mA for RTL-SDR sticks), not a measurement.

## Project layout

```
sdr7b/      firmware (ESP-IDF project): sources in main/, FAAD2, the Bluetooth stacks, the
            CD drive driver and the MP3 / FLAC decoders in components/, the experimental C6
            image in bt_c6/, host tests in tests/host/, the world map generator in tools/,
            detailed docs in docs/. See sdr7b/README.md for developer notes.
release/    ready-to-flash images
gallery/    photos and video
```

## Credits

This project stands on the work of others. Thank you!

- **[esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr)** by hardcoreerik: the
  RTL-SDR USB driver for the ESP32-P4 that makes all of this possible (AGPL-3.0).
- **[OrcSDR](https://github.com/hardcoreerik/OrcSDR)** by hardcoreerik: the original
  RTL-SDR-on-ESP32-P4 receiver
  ([rtl-sdr.com article](https://www.rtl-sdr.com/orcsdr-running-rtl-sdr-directly-on-an-esp32-p4/))
  and the inspiration for this port.
- **[FAAD2](https://github.com/knik0/faad2)**: AAC / HE-AAC v2 decoder used for DAB+
  (GPL-2.0-or-later). The source is in `sdr7b/components/faad2`.
- **[esp32-p4-c6-le-audio](https://github.com/ernimen7/esp32-p4-c6-le-audio)** by Ernest
  Domaradzki (visual_form): the LE Audio and Bluetooth Classic hosts, the patched esp_hosted
  host and the experimental ESP32-C6 firmware used for Bluetooth audio (MIT). Copies with
  sdr7b's changes listed are in `sdr7b/components/` (`PATCHES*.md`) and `sdr7b/bt_c6/`.
- **[esp-hosted-mcu](https://github.com/espressif/esp-hosted-mcu)** (Espressif, Apache-2.0)
  and **[liblc3](https://github.com/google/liblc3)** v1.1.3 (Google, Apache-2.0).
- **Media centre:**
  - [esp_usb_host_atapi](https://github.com/kilrah/esp_usb_host_atapi) by Andre Bernet: the USB CD/DVD drive driver
    (Apache-2.0; a copy with sdr7b's changes is in `sdr7b/components/esp_usb_host_atapi`).
  - The drive handling follows his [esp32_usb_cd_player](https://github.com/kilrah/esp32_usb_cd_player) (Unlicense
    or CC0-1.0).
  - [minimp3](https://github.com/lieff/minimp3) (CC0-1.0) and [dr_flac](https://github.com/mackron/dr_libs)
    (public domain or MIT-0) decode MP3 and FLAC.
  - [MusicBrainz](https://musicbrainz.org) and [Cover Art Archive](https://coverartarchive.org) provide the CD
    album data and covers.
  - [radio-browser.info](https://www.radio-browser.info) is the community directory behind World radio. The station
    list is fetched at run time and is not part of this repository.
  - [Natural Earth](https://www.naturalearthdata.com) (public domain) provides the land and borders of the world map
    (`sdr7b/main/worldmap.bin`, made by `sdr7b/tools/gen_worldmap.py`).
- **[LVGL](https://lvgl.io)**: graphics library (MIT), with its Montserrat font (SIL OFL 1.1), from which
  `sdr7b/main/fonts` adds the Latin Extended letters.
- **Theme colours:** [Nord](https://www.nordtheme.com) (MIT), [Catppuccin](https://catppuccin.com) Mocha (MIT)
  and [Tokyo Night](https://github.com/folke/tokyonight.nvim) (Apache-2.0).
- **[Waveshare](https://www.waveshare.com)**: the board and its
  [BSP](https://components.espressif.com/components/waveshare/esp32_p4_wifi6_touch_lcd_7b)
  (Apache-2.0) and [examples](https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-7B).
- **[Espressif](https://github.com/espressif)**: ESP-IDF, esp-dsp, esp_codec_dev,
  esp_lvgl_adapter and the display/touch drivers (Apache-2.0); libpng and zlib packages.
- **Analog TV references:** studied for algorithms only, no code copied (details and
  licences in [sdr7b/docs/ATV.md](sdr7b/docs/ATV.md#references-and-licences)):
  [SDRangel](https://github.com/f4exb/sdrangel) ATV demodulator by F4EXB (GPL-3.0),
  [TVSharper](https://github.com/linuxuser2064/TVSharper),
  [RTL-TV](https://github.com/SarahRoseLives/rtltv),
  [atv-receiver-analog](https://github.com/pe1itr/atv-receiver-analog) by PE1ITR.
  [HackTV](https://codeberg.org/fsphil/hacktv) by fsphil (GPL-3.0) generated the independent
  PAL test signals. It is not part of this repository.
- **Standards the decoders follow:**
  - DAB/DAB+: ETSI EN 300 401, TS 102 563
  - MOT slideshow: EN 301 234, TS 101 499
  - RDS: IEC 62106
  - AIS: ITU-R M.1371
  - POCSAG: ITU-R M.584
  - ADS-B: RTCA DO-260
  - ACARS: ARINC 618
  - APRS: AX.25 / APRS 1.0.1
  - SSTV mode timings: as documented by JL Barber, N7CXI
  - Analog TV: ITU-R BT.470-6, BT.1700

## License

Copyright (C) 2026 [smhgzll](https://github.com/smhgzll)

This program is free software: you can redistribute it and/or modify it under the terms of
the **GNU Affero General Public License v3.0**. See [LICENSE](LICENSE).

The firmware links the AGPL-3.0 esp-rtl-sdr driver and the GPL FAAD2 decoder, so the
firmware as a whole, including the images in `release/`, is distributed under AGPL-3.0.
Third-party components keep their own licenses (listed above).
