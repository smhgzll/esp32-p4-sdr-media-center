# Bluetooth audio output (experimental)

sdr7b can send every radio mode's audio (FM mono/stereo, DAB+, AM, NFM, USB/LSB) to Bluetooth headphones and
speakers through the board's own ESP32-C6. No extra hardware is needed. The Bluetooth stack comes from
[esp32-p4-c6-le-audio](https://github.com/ernimen7/esp32-p4-c6-le-audio) 0.2.1 (MIT, Ernest Domaradzki); sdr7b adds
the audio router, the sink, the manager, the UI and the safety rules around the C6 firmware.

**Bluetooth audio needs experimental firmware on the ESP32-C6.** Neither chip can do it with stock firmware: the
P4 has no radio, and the C6's stock controller has no LE isochronous channels (LE Audio) and no Classic radio
(A2DP). The firmware ships inside sdr7b, but it is installed only by an explicit user action after the checks in
[C6 firmware](#c6-firmware) pass. Until then Bluetooth reports "not supported", and the radio works as before.

## Status

| | |
|---|---|
| Implemented | Audio router with any combination of speaker / PCM5102A / Bluetooth; independent Bluetooth queue with drift-correcting resampler; Bluetooth manager (state machine, modes, scan, pair, connect, disconnect, forget, auto-reconnect with backoff, bonds in NVS); LE Audio (BAP unicast client, CSIP, LC3) and experimental Classic A2DP (SBC, AVRCP) hosts from esp32-p4-c6-le-audio; C6 firmware check / install / recovery helpers; Settings pages; `bt` / `out` console commands; tab-bar indicator |
| Builds | rev3 and rev1 images build without warnings (app 3.6 MB of the 8 MB partition, 1.2 MB of it the C6 image) |
| Host tests | `tests/host/test_bt_audio.c`: 143 checks pass (ring, resampler quality, 2 h drift simulations, stalls, routing / fallback, state machine, transport arbitration, C6 image + compatibility, bond cache). Upstream tests of the vendored components: ALL PASS |
| Verified on this board (2026-11-27) | SDIO link to the factory C6 (esp_hosted **1.4.7**), version RPC, HCI probe (no LE Audio, no Classic), the carried image's SHA-256, refusal of LE AUDIO / CLASSIC modes and of the install, private fallback (silence), microSD on the shared controller, crash guard (real reset during the link start), radio and TV unaffected. Details in [Hardware test plan](#hardware-test-plan) |
| Audio to a device (2026-11-28) | The user installed the experimental C6 firmware 1.5.4 from the board (C6 FIRMWARE page). The C6 then reported CIS Central and Soft-BR, and an LE scan saw 33 BLE devices, none of them LE Audio. **Soundcore R50i over Classic A2DP:**<ul><li>The inquiry did not list it. `bt connect-addr` paired it, and the pairing key was stored.</li><li>FM stereo streamed with 3256 / 5000+ packets and 0 lost; SBC 44.1 kHz joint stereo, bitpool 28 → 34 (link 72–81 %).</li><li>Queue 94 ms, 0 underruns or overruns, drift +11 ppm, estimated latency 184 ms. The radio had 0 drops.</li><li>Auto-reconnect worked once. After two board restarts the earbuds did not answer pages until handled again.</li></ul> |

## How it works

```
 radio decoders (DSP task, core 1 / DAB+ AAC task, core 0)
        |  audio_out_push / _push_stereo  (48 kHz float)
        v
 audio_out (router): volume, int16 stereo, once ---------------------> speaker / PCM5102A ring (250 ms, I2S clock)
        |  bt_audio_sink_push: copy, never waits, drop when full
        v
 Bluetooth queue (341 ms, PSRAM)  --> bt_sink worker (core 0, prio 16)
        |  prefill 100 ms, PI-steered resampler (+-3000 ppm), stale-audio cut above 250 ms
        v
 le_audio_write_pcm (LC3, 48 kHz)   or   bt_classic_write_pcm (SBC, 44.1/48 kHz)
        |  encoder threads: core 0, prio 17 (below the RTL-SDR USB tasks 18..20)
        v
 HCI over SDIO (esp_hosted 1.4.0, patched)  -->  ESP32-C6  -->  headphones / speaker / earbuds
```

- **One sink for every source.** Decoders know nothing about Bluetooth. A new audio mode that uses
  `audio_out_push*` plays on Bluetooth automatically.
- **Independent queues.** A slow or stalled Bluetooth link fills only its own queue. The producer drops blocks
  and counts them (`overruns`); the speaker, the DAC and the radio never wait. The router's copy into the
  queue uses a try-lock, so two producers (DSP and DAB+ during a mode change) cannot block each other.
- **Clock drift.** The radio's audio clock (RTL-SDR crystal, or the DAB transmitter) and the Bluetooth clock
  differ by tens of ppm, which is about a second of drift every few hours. The sink holds its queue at 100 ms with a
  PI loop on the resampler ratio. The resampler is a 24-tap Kaiser windowed sinc with 64 phases; it keeps
  75–85 dB SNR from 1 to 15 kHz. Host simulations: ±400 ppm for 2 h, DAB+ bursts of 120 ms, a 2 s link stall
  and a 1 s producer gap were all handled without glitches beyond the stall and gap themselves.
- **Latency** is about 100 ms of queue plus the host's queue and codec delay: LE about 40 ms + 10 ms + the
  presentation delay (40 ms); Classic about 90 ms. `bt stats` shows the estimate.
- **No CPU while off.** With Bluetooth off, no esp_hosted task, SDMMC slot or C6 reset line is touched (sdr7b
  patch 11). Only the idle manager task exists, which wakes every 250 ms.

## Using it

Settings > **BLUETOOTH AUDIO** (or the console):

1. Switch **Bluetooth** on. The C6 link comes up and the page shows the C6 firmware and what it can do.
2. Choose the mode: **LE AUDIO** (LE Audio earbuds) or **CLASSIC AUDIO** (A2DP headphones and speakers,
   experimental). **STANDARD** runs no audio host.
3. Put the device in pairing mode, tap **SCAN**, pick it in the list and tap **CONNECT**. The list shows what each
   device offers: *LE Audio*, *Classic A2DP*, *HID (not supported yet)*, or *BLE, no LE Audio*. A plain BLE device
   is never offered as an audio device. Nothing is paired without your choice.
4. In Settings > *Audio output*, switch **Bluetooth** on. Any combination of Speaker / PCM5102A / Bluetooth is
   allowed.

The page also has **Bluetooth volume** (LE: digital before LC3; Classic: AVRCP absolute volume when the device
takes it, otherwise digital), **Auto-reconnect**, and *When the device is away* (see below). Connection details
are listed when a device is connected:
- device name, transport, codec, sample rate, mono/stereo, bitrate
- SBC bitpool or LC3 frame size
- buffer level, drift, estimated latency
- packets and losses, underruns, overruns
- battery level, if the device reports it

A Bluetooth symbol at the top right of the screen shows the state:
- blue: ready
- cyan: connected
- green: streaming
- amber: busy or reconnecting
- red: error

### When the device goes away

| Setting | Audio | Reconnect |
|---|---|---|
| Silence, reconnect (default) | silence | yes (if Auto-reconnect is on) |
| Mute, no reconnect | silence | no |
| On-board speaker | speaker until it is back | yes |
| PCM5102A | DAC until it is back (silence without a DAC) | yes |

Headphone audio never moves to the speaker unless you chose that. If another selected output is still available
(e.g. Speaker + Bluetooth), it simply keeps playing. Turning Bluetooth off counts as "Bluetooth not selected".

### Console

```
bt on | off | (status) | help
bt mode standard | le-audio | classic [force]
bt scan [stop] | devices | connect <n> [force] | disconnect | forget <n>|all
bt reconnect on | off | now     bt volume <0-100>     bt stats     bt diag
bt firmware info | check | install INSTALL | recovery-confirm I-HAVE-A-VERIFIED-BACKUP | recovery-clear | restore
bt c6 reset                      (UART recovery helper, see below)
out speaker,dac,bt               out fallback wait|mute|speaker|dac
```

Notes on the commands:
- `force` confirms that a connected device may be disconnected. Without it, a mode change or a new connection
  is refused while a device is connected.
- `bt scan stop` cannot cut a running scan short: the hosts' scans run their 6 or 6.5 s.
- `bt diag` prints only key sizes, never key values. It also prints the Classic LMP and L2CAP traces; those hold
  no addresses or keys, though the first characters of a device name can appear in them.

## Operating modes and HCI ownership

The C6 has one HCI channel. The two audio hosts are their own Bluetooth hosts (GAP/ATT/SMP/L2CAP in
`p4_le_audio` and `p4_bt_classic`). Each one takes the HCI packets it recognises. Neither of them arbitrates
against another host.

| Mode | Owner of HCI | Notes |
|---|---|---|
| STANDARD | nobody | The SDIO link may be up for firmware checks. Kept free for a future BLE host. |
| LE AUDIO | LE Audio host | The LE host reconnects saved earbuds and joins the second earbud (CSIP) in the background. |
| CLASSIC AUDIO | Classic host | The manager reconnects the last Classic device with backoff (2 s doubling to 60 s). |

Rules:
- The manager runs every radio action of both hosts on one task, one at a time. Upstream found that a Classic
  page while an LE connection is up can lock the C6.
- Switching modes with a device connected is refused unless you confirm it. The device is then disconnected
  first; it is never dropped silently. Mode changes are also refused during a scan, pairing or firmware update.
- The hosts cannot be unloaded. After an audio host has run, STANDARD frees the HCI channel only after a
  restart (the page says "restart to apply").

**Future HID (gamepads, keyboards, mice, BLE sensors).** sdr7b has no HID host today; the device list marks HID
devices "not supported yet". The path to it:
1. A BLE GATT client registers as a third consumer of the raw HCI channel (`esp_hosted_cyberdeck_add_hci_rx_cb`).
2. The manager arbitrates the channel. It owns command flow control (`Num_HCI_Command_Packets`) and routes ACL
   packets and events per connection handle to the host that owns them.

Until that exists, HID and audio are separate modes. The NimBLE/Bluedroid route
would need esp_hosted's `vhci_drv.c`, which drops ISO packets, so LE Audio and an ESP-IDF BLE host cannot share
the channel in this esp_hosted build. Upstream also does not support simultaneous BLE connections and Classic
audio.

## C6 firmware

### What is on the Waveshare board

These facts come from the schematic and from Waveshare's 7B repository and FAQ. The SDIO wiring, the EN line and
the factory firmware version were confirmed on a board (2026-11-27); the module, H4 and the partition layout were
not.
- **C6 module:** ESP32-C6-MINI-1-N4, with 4 MB of flash.
- **SDIO link:** P4 SDMMC slot 1, 4-bit. CLK GPIO18, CMD GPIO19, D0..D3 GPIO14..17, 51 kΩ pull-ups. This matches
  the esp-hosted ESP32-P4 defaults.
- **C6 EN:** driven by P4 GPIO54 (10 kΩ pull-up, 1 µF). The C6's 3.3 V supply is always on, so EN is the only
  way to reset it.
- **Shared controller:** the microSD card is on slot 0 of the same SDMMC controller. sdr7b mounts the card under
  esp_hosted's shared SDMMC lock (patch 4 of the copied component).
- **C6 UART:** 4-pin SH1.0 socket **H4**. Pin 1 is C6 IO9 (the BOOT strap), pin 2 GND, pin 3 C6 U0RXD, pin 4
  C6 U0TXD. There is no EN and no 3.3 V on it.
- **Factory C6 firmware (measured):** the C6 reports esp_hosted **1.4.7**. Its features are WLAN, HCI over SDIO
  and BLE only. Its controller is HCI version 14, manufacturer 0x02E5 (Espressif), with LE features
  `00001B900F017FFF`: no CIS Central, so no LE Audio, and no Classic.
  - An older image that Waveshare staff posted in their 7B repository (issue 10) is esp-hosted slave 0.0.6, with
    nvs, otadata and ota_0/ota_1 of 1.5 MB each. The board here did not run it.
  - The partition table of the 1.4.7 firmware is not known until a UART backup is read (it is at 0x8000).
  - `bt firmware info` shows what your C6 reports.

### Checks before installing

`bt firmware check`, or **CHECK COMPATIBILITY** in the UI, allows the install only when every check passes:

1. The SDIO link to the C6 is up, and the C6 answered the firmware-version RPC. OTA uses the same RPC path.
2. The carried image is a complete esp_hosted `network_adapter` image for the ESP32-C6, and its appended SHA-256
   matches. It is version 1.5.4, built from source with upstream's checks (RESULT: PASS); see
   [bt_c6/README.md](../bt_c6/README.md).
3. You have confirmed a **verified UART backup** of the original C6 flash.
4. No freshly installed image is still on trial.

The capability probe sends only standard HCI commands: Reset, Read Local Version, and LE Read Local Supported
Features (bit 28 = CIS Central). The experimental firmware's vendor ping is sent only to a controller that already
reports CIS Central. A stock controller never receives a vendor command from sdr7b.

**INSTALL EXPERIMENTAL** stays disabled until the check passes. The UI then asks once more; on the console you
type `bt firmware install INSTALL`. The image goes over esp_hosted OTA into the C6's inactive OTA slot. The C6
verifies the whole image before it switches, and the P4 restarts 8 s later.
- **If the transfer fails or is interrupted**, the C6 keeps its current firmware.
- **After the install**, the new image runs on trial (`fw_guard`). It confirms itself after 60 s of healthy SDIO
  and BLE with HCI traffic both ways. Otherwise it returns to the previous image by itself, after 3 crashes,
  10 boots, 600 s unconfirmed, or an RTC watchdog reset.
- **Rollback is the image's own mechanism**, so it does not need the factory bootloader's rollback support.
  It has not been tried on this board.

### Backup (do this first)

You need a 3.3 V USB-UART adapter and an SH1.0 4-pin cable to H4.

1. Switch Bluetooth **off** and restart the board. With Bluetooth off since boot, sdr7b does not drive GPIO54.
2. Wire the adapter to H4:

   | H4 pin | Signal | Connect to |
   |---|---|---|
   | 2 | GND | adapter GND |
   | 3 | C6 U0RXD | adapter TX |
   | 4 | C6 U0TXD | adapter RX |
   | 1 | C6 IO9 | GND (for download mode) |

3. In the sdr7b console, run `bt c6 reset`. It pulses C6 EN, and because IO9 is low the C6 starts its ROM
   download mode.
4. Read the flash twice:
   ```
   esptool --chip esp32c6 -p <PORT> -b 460800 --before no_reset --after no_reset read_flash 0 0x400000 c6_backup.bin
   esptool --chip esp32c6 -p <PORT> -b 460800 --before no_reset --after no_reset read_flash 0 0x400000 c6_backup2.bin
   sha256sum c6_backup.bin c6_backup2.bin        # must be identical
   ```
   The partition table at 0x8000 should show nvs, otadata, ota_0 and ota_1. You can check it with:
   ```
   dd if=c6_backup.bin of=c6_pt.bin bs=1 skip=$((0x8000)) count=3072
   python $IDF_PATH/components/partition_table/gen_esp32part.py c6_pt.bin
   ```
5. Release IO9 and run `bt c6 reset` again. The C6 boots normally.
6. Keep the file. Then confirm the backup with `bt firmware recovery-confirm I-HAVE-A-VERIFIED-BACKUP`, or with
   **CONFIRM C6 BACKUP...** in the UI.

### Restore

The original firmware cannot be restored over SDIO, for two reasons:
- The P4 does not have the original image.
- `fw_guard`'s automatic rollback covers only the trial.

Restore from the backup over H4 instead. Follow the same wiring and `bt c6 reset` as above, then run:
```
esptool --chip esp32c6 -p <PORT> -b 460800 --before no_reset write_flash 0 c6_backup.bin
```
Release IO9, run `bt c6 reset`, and verify with `bt firmware info`.

sdr7b never touches the C6's eFuses, secure boot, flash encryption, calibration data or bootloader. The OTA writes
only the inactive app slot and otadata.

## Wi-Fi

sdr7b does not use Wi-Fi, and nothing here turns it on. `esp_wifi_remote` is linked only because esp_hosted
registers its channels with it; neither lwIP nor a Wi-Fi task runs. The architecture leaves the path to Wi-Fi open:
`esp_wifi_init()` reuses the transport that Bluetooth started. That is why the Wi-Fi regression measurements the
plan asks for (throughput, ping, loss, reconnects, Wi-Fi during playback and scanning) cannot be made with this
firmware.

The experimental C6 image keeps esp_hosted's Wi-Fi. Upstream played Classic and LE audio with Wi-Fi on, on the
Tab5. Two points matter for other firmware:
- **Host versions:** that image is based on esp_hosted 1.4.1, and the factory C6 runs 1.4.7. Waveshare's
  examples use esp_hosted 1.4.x hosts and Brookesia 1.4.7. sdr7b's 1.4.0 host works with the factory 1.4.7 slave:
  the transport, RPC and HCI were verified. Whether Waveshare's Wi-Fi examples work with the experimental 1.5.4
  image is not verified.
- **Trial confirmation:** a firmware that turns Wi-Fi on must have working Wi-Fi within the first 60 s, or the
  image is not confirmed during its trial.

## Resources

| | |
|---|---|
| Flash | +1.2 MB C6 image (optional: `CONFIG_SDR7B_BT_EMBED_C6_IMAGE`), +0.5 MB code |
| Static internal RAM | ~7 KB (host state lives in PSRAM: `.ext_ram_noinit` 18 KB) |
| Bluetooth off | no task (the manager's worker is created at the first switch-on), no esp_hosted task, nothing on SDMMC slot 1 or GPIO54 |
| Bluetooth on (measured) | esp_hosted takes **10 KB** of internal heap; task stacks are in PSRAM (patch 13), SDIO buffers too. CPU load with the link idle: unchanged (core 0 72 %, core 1 86 % with FM stereo). The manager refuses to start below 32 KB free internal heap / an 8 KB block |
| Queues | Bluetooth sink 64 KB PSRAM |
| Tasks | `bt_mgr` core 0 prio 5 (PSRAM stack; never writes flash - NVS writes run in `bt_manager_service()` from the UI timer); `bt_sink` core 0 prio 16; LC3/SBC encoders core 0 prio 17; esp_hosted core 0 prio 23 (short bursts per packet); core 1 stays with the DSP |

**Internal RAM, and a fix that came with it.** The first build hung the board about 4 s after boot, when the
RTL-SDR stream started. The cause was found by bisecting:
- **What the UI cost.** LVGL allocated every UI object with the C library `malloc`, and allocations under 4 KB
  go to internal RAM first. Building the UI took ~116 KB of internal heap and left 3 KB. The console task could
  not even be created.
- **What tipped it over.** The Bluetooth manager's 6 KB task was enough to make the USB stream start fail.
- **The fix.** LVGL now allocates from PSRAM (`main/lv_mem_psram.c`, `CONFIG_LV_USE_CUSTOM_MALLOC`).

Free internal heap with the RTL-SDR streaming, before and after the fix:

| | before | after |
|---|---|---|
| FM | 8.6 KB | 74 KB |
| TV | largest block 944 B | 61 KB, largest block 30 KB |
| TV with Bluetooth on | – | 51 KB |

A crash guard protects start-up. If the board resets while the C6 link or a host is starting, Bluetooth stays
off at the next boot and the page says why, instead of the board looping.

## Hardware test plan

Steps 1–6 were run on 2026-11-27 (rev v3.2 board, RTL-SDR Blog V3, factory C6 firmware); their results are in
*italics*. Steps 7–8 need a verified UART backup and the experimental firmware and have not been run.

1. Flash, with Bluetooth off. All radio modes, DAB+, TV, SD card and speaker/DAC should behave as before. Check
   that `bt` shows "C6 link not started". *FM stereo: 0 app drops, 0 USB overruns, 0 audio under/overruns. The
   old "both" output setting carried over as speaker + PCM5102A. DAB+, AM/NFM/SSB and the speaker/DAC by ear
   were not checked.*
2. `bt on` in STANDARD mode. Record:
   - the C6 version and HCI probe (`bt firmware info`)
   - the internal heap before and after (log line `esp_hosted started`)
   - USB overruns and IQ drops while FM plays (`s`, `sdr stats`)

   *Link up in 1.4 s. C6 1.4.7, HCI v14, Espressif, no CIS, no Soft-BR. Heap 71 → 61 KB. FM kept 0 drops and
   0 overruns. The carried image verified (SHA-256 `deabad91…`).*
3. `bt mode le-audio`. With the factory C6 firmware, expect "no LE Audio (CIS) support" and an error state with no
   host started. Do the same with `bt mode classic`. *As expected in both modes. A scan was refused. Output
   "Bluetooth" only, with no device, gave silence (the private fallback); back to Speaker it played.*
4. `bt firmware check`. Expect "blocked: no verified UART backup". *As expected.*
5. SD card: with Bluetooth on, insert a card and save an SSTV image or a TV frame (mount under the shared lock).
   *TV running with the link up: the card mounted on the already initialised controller, and `ATV/A0001.BMP` was
   saved. Afterwards the C6 still answered RPC and HCI.*
6. Restart with Bluetooth on: the link should come up at boot. Run `bt off`, restart, and check that nothing
   starts.
   - *Restart with Bluetooth on: the link was up at 3.4 s and the radio streamed at 4.5 s.*
   - *Crash guard: a reset forced 2 s after boot, during the link start, made the next boot keep Bluetooth off,
     with the reason shown.*
   - *`bt off`: the radio was unaffected.*
7. Only with a verified backup:
   1. Run `bt firmware recovery-confirm ...`, then check, then install.
   2. After the restart, look for C6 1.5.4 and LE Audio = yes.
   3. Leave it powered for 10 minutes and check that `fw_guard` does not roll back.
8. With the experimental firmware:
   - **Pairing and streaming:** LE Audio earbuds or a Classic speaker; pair them, then try FM stereo, DAB+ and
     AM/NFM/SSB.
   - **Load:** watch `bt stats` and `sdr stats` while DAB+ HE-AAC plays with the waterfall on.
   - **Recovery:** disconnect by switching the device off, test reconnect, test each fallback setting, and check
     that the speaker stays silent with the default fallback.
   - **Endurance:** a 1-hour session; check drift (ppm), underruns and overruns.

## Known limitations

- **Only one device tried** (Soundcore R50i, Classic). It was not found by the inquiry and needed
  `bt connect-addr`. The fallback names of devices whose name request failed were Polish upstream ("Słuchawki
  BT"); sdr7b now uses English and shows the real name once connected.
- **Bitpool after a link loss:** it drops at once and climbs back step by step. sdr7b shortened the hold and the
  steps (4 + 2 windows instead of 10 + 3, see `p4_bt_classic/PATCHES.sdr7b.md`). Each change is logged
  ("bitpool 34 -> 28").
- **Classic A2DP:**
  - It is basic rate implemented in software on a BLE radio. It is not a qualified BR/EDR controller.
  - SBC only, no EDR, so the bitpool stays modest (upstream saw 20 to 34). Source role only, no microphone or
    hands-free profile.
  - It is tested upstream with one speaker and one pair of headphones; expect devices that do not work.
  - A device held by a phone or laptop refuses the connection.
- **LE Audio:**
  - It needs LE Audio earbuds; ordinary BLE headsets do not qualify.
  - Upstream reports that the second earbud's CIS sometimes drops and is re-joined automatically.
  - No Auracast/broadcast.
- **Battery level** is reported for LE devices only, where the host reads it. Classic shows "n/a".
- **Restart needed:** after Bluetooth was on, switching it off keeps esp_hosted's memory until a restart.
  STANDARD after an audio host has run needs a restart to free HCI.
- **Analog TV audio** is not implemented in sdr7b, so there is nothing to route.
