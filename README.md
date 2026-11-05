# sdr7b

A standalone RTL-SDR receiver for the **Waveshare ESP32-P4-WIFI6-Touch-LCD-7B**.
Plug an RTL-SDR dongle into the board's USB-A port and you get FM radio with RDS, DAB+
digital radio, SSTV pictures, aircraft and ship tracking and more, on a 7" touch screen.
No PC, phone or network needed.

![DAB+ with slideshow](gallery/dab-number1-fm-slideshow.jpg)

## Features

| Tab | What it does |
| --- | --- |
| **RADIO** | Live spectrum and waterfall (960 kHz wide). Tap to tune, drag to fine-tune. WFM (with **FM stereo** and **RDS**), NFM, AM, USB, LSB. Keypad, band presets, volume, gain, squelch. |
| **DAB+** | Band III scan, station list with programme type and bitrate. Plays HE-AAC v2. Shows **slideshow** (cover art / logos), scrolling text (DLS), ensemble, country, broadcast time and signal quality. |
| **AIRCRAFT** | ADS-B (1090 MHz) table and radar view, with distance if you set your location. |
| **SHIPS** | AIS (161.975 / 162.025 MHz) vessel list. |
| **MESSAGES** | Decoded RDS, APRS, POCSAG, ACARS and system messages, with filters. |
| **433** | 433.92 MHz ISM monitor (remotes, weather sensors). |
| **SSTV** | Slow-scan TV pictures from the **on-board microphones** or from the radio audio (e.g. ISS on 145.800 MHz). Automatic mode detection (VIS), slant correction, saves to microSD. |
| **SETTINGS** | Brightness, **audio output (speaker / PCM5102A / both)**, frequency correction, FM de-emphasis, bias-T, your location, USB device info (incl. declared power draw), system status. |

More:

- **External DAC:** optional PCM5102A I2S DAC for real stereo line/headphone output, next to
  the built-in speaker. See [Connecting a PCM5102A DAC](#connecting-a-pcm5102a-dac).
- **SSTV modes:** Martin M1/M2, Scottie S1/S2/DX, Robot 36/72, PD 50/90/120/160/180/240/290.
- **Settings are saved** across power cycles. The volume always starts at 5 %.
- **Serial console** to control everything from a PC.
- Only one dongle, so one task at a time: starting DAB+, ADS-B, AIS or 433 takes over the
  tuner, and **STOP** returns to the radio.

## Gallery

| | |
| --- | --- |
| ![DAB+ station list](gallery/dab-station-list.jpg) | ![DAB+ slideshow](gallery/dab-alem-fm-slideshow.jpg) |
| DAB+ station list | DAB+ slideshow and station info |
| ![Settings](gallery/settings-usb-audio-output.jpg) | ![PCM5102A wired up](gallery/dab-with-pcm5102a-wiring.jpg) |
| Settings: audio output, USB devices | Running with a PCM5102A DAC |

Video: [FM spectrum and waterfall](gallery/fm-spectrum-waterfall.mp4). All pictures are in
[`gallery/`](gallery/).

## What you need

- **Waveshare ESP32-P4-WIFI6-Touch-LCD-7B** (1024×600, ESP32-P4).
- **An RTL-SDR dongle:** RTL-SDR Blog V3 (tested), Blog V4 / V4L, Nooelec NESDR SMArt v5.
  This is the list the [esp-rtl-sdr](https://github.com/hardcoreerik/esp-rtl-sdr) driver
  supports.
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
| v3.x (current boards) | `sdr7b-v0.1.0-esp32p4-rev3.bin` |
| v1.x (early boards) | `sdr7b-v0.1.0-esp32p4-rev1.bin` |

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
  python -m esptool --chip esp32p4 -p PORT write_flash 0x0 sdr7b-v0.1.0-esp32p4-rev3.bin
  ```

If the port does not show up, hold **BOOT**, press and release **RESET**, then release
**BOOT** and try again. Check the download with `SHA256SUMS.txt` if you like.

## Build from source

You need [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/get-started/)
**v5.5.x** (tested with v5.5.6). All other dependencies are downloaded on the first build.

```bash
git clone https://github.com/smhgzll/esp32-p4-rtl-sdr.git
cd esp32-p4-rtl-sdr/sdr7b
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

**Select it** in **SETTINGS → Audio output**: *Speaker*, *PCM5102A* or *Both*. The DAC
options are enabled only while the DAC is detected. If the DAC is unplugged, audio falls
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
- **If the screen is upside down:** run `idf.py menuconfig` → *sdr7b receiver* →
  *Rotate display 180*.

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
| `ppm 2` | frequency correction |
| `bias on` / `bias off` | bias-T: puts 4.5 V on the antenna cable, active antennas only |
| `app listen\|adsb\|ais\|ism\|dab` | give the tuner to a decoder |
| `dab 12C`, `dabscan`, `dabls`, `dabplay <sid>` | DAB+ channel, scan, list, play |
| `sstv off\|mic\|radio` | SSTV input |
| `dac onboard\|ext\|both`, `dac force on\|off` | audio output |
| `bri 60` | screen brightness % |
| `usb` | connected USB devices |
| `s` | full status |
| `usbreset` | clear the driver's USB safe mode, then press RESET |

## Status and known limits

- **Tested on the board with real signals:** FM, FM stereo and RDS, DAB+ (audio, slideshow,
  text, programme types, time), PCM5102A output, USB info.
- **Tested with simulated signals:** ADS-B, AIS, APRS, POCSAG, ACARS, 433 MHz and SSTV.
  Real-world tuning may still be needed. Reports are welcome.
- **The rev1 image** is built but has not been tested on a rev1 board.
- **Not supported:** old DAB (MP2) stations; only DAB+ is decoded.
- **One task at a time:** with one dongle, only one band can be received.
- **Power and hot-plugging:** plugging the dongle in while the board runs from a weak USB port
  can reset the board. The board's USB-A port always supplies 5 V.
- **Power draw:** the board has no current sensor. The USB page shows the dongle's *declared*
  maximum (500 mA for RTL-SDR sticks), not a measurement.

## Project layout

```
sdr7b/      firmware (ESP-IDF project): sources in main/, FAAD2 in components/,
            host tests in tests/host/. See sdr7b/README.md for developer notes.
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
- **[LVGL](https://lvgl.io)**: graphics library (MIT).
- **[Waveshare](https://www.waveshare.com)**: the board and its
  [BSP](https://components.espressif.com/components/waveshare/esp32_p4_wifi6_touch_lcd_7b)
  (Apache-2.0) and [examples](https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-7B).
- **[Espressif](https://github.com/espressif)**: ESP-IDF, esp-dsp, esp_codec_dev,
  esp_lvgl_adapter and the display/touch drivers (Apache-2.0); libpng and zlib packages.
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

## License

Copyright (C) 2026 [smhgzll](https://github.com/smhgzll)

This program is free software: you can redistribute it and/or modify it under the terms of
the **GNU Affero General Public License v3.0**. See [LICENSE](LICENSE).

The firmware links the AGPL-3.0 esp-rtl-sdr driver and the GPL FAAD2 decoder, so the
firmware as a whole, including the images in `release/`, is distributed under AGPL-3.0.
Third-party components keep their own licenses (listed above).
