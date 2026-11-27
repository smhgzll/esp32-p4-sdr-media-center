# p4_bt_classic - vendored copy

Source: https://github.com/ernimen7/esp32-p4-c6-le-audio, `p4_bt_classic/` and the three `br_ll/` sources it
compiles (`br_crypto.c`, `br_proto.c`, `br_hop.c` with their headers) at commit 0fafdd4 (release 0.2.1).
License: MIT, Copyright (c) 2026 Ernest Domaradzki (visual_form) - see `LICENSE`. Not copied: `test/` (upstream
host tests passed for this commit: "ALL PASS", SBC joint-stereo SNR 66.8 / 64.7 dB).

Experimental: Bluetooth Classic basic rate in software on the ESP32-C6's BLE radio ("Soft-BR"), not a qualified
BR/EDR controller; upstream tested it with one speaker and one pair of headphones.

sdr7b changes:
1. `CMakeLists.txt` - `br_ll/` is next to the component.
2. `src/btc_host.cpp` - the SBC stream task runs on `CONFIG_SDR7B_BT_STREAM_CORE` / `CONFIG_SDR7B_BT_STREAM_PRIO`
   (default core 0, priority 17) instead of core 1 / 19 (see p4_le_audio/PATCHES.sdr7b.md).
3. `src/btc_host.cpp` - the names given to devices whose name could not be read are English ("BT headphones
   (12:34:56)") instead of Polish ("Słuchawki BT ..."), which users did not recognise.
4. `src/btc_rate.h` - the bitpool climbs back faster after a loss: a step up after 2 good windows instead of 3, and
   a hold of 4 windows (8 s) instead of 10 (20 s) after a step down. Reported on the Waveshare board with a
   Soundcore R50i: after walking away the sound stayed at the low bitpool when coming back.
