# p4_le_audio - vendored copy

Source: https://github.com/ernimen7/esp32-p4-c6-le-audio, `p4_le_audio/` at commit 0fafdd4 (release 0.2.1).
License: MIT, Copyright (c) 2026 Ernest Domaradzki (visual_form) - see `LICENSE`; the upstream third-party list is
in `NOTICE.upstream`. Not copied: `test/` (the upstream host tests need `cis_ll/` and run in the upstream tree -
they passed for this commit: "ALL PASS", espressif/idf:v5.5.5).

`third_party/liblc3`: google/liblc3 v1.1.3, commit 96a3af0beb5487aca3b98a4b992a539a1f6d80d1 (`src/`, `include/`,
`LICENSE`, `README.md`), Apache License 2.0, unmodified.

sdr7b changes:
1. `CMakeLists.txt` - liblc3 is looked up in `third_party/liblc3` next to the component.
2. `src/le_stream.cpp` - the LC3 stream thread runs on `CONFIG_SDR7B_BT_STREAM_CORE` (default 0) at
   `CONFIG_SDR7B_BT_STREAM_PRIO` (default 17) instead of core 1 / priority 19: core 1 is the SDR DSP task
   (priority 12), the RTL-SDR USB tasks on core 0 run at 18..20.
3. `include/le_audio.h`, `src/le_audio_api.cpp` - `le_audio_device_t` reports `audio_candidate`, `hid` and
   `appearance` from the advertisement (for the device list); `le_audio_set_auto_connect()` switches the background
   reconnect at run time (auto-reconnect setting, Bluetooth mode changes).
