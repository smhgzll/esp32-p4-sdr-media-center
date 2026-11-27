# Experimental ESP32-C6 firmware for Bluetooth audio

`network_adapter_1.5.4.bin` is the ESP32-C6 co-processor firmware of
[esp32-p4-c6-le-audio](https://github.com/ernimen7/esp32-p4-c6-le-audio) 0.2.1 (commit 0fafdd4): an esp-hosted-mcu
slave (Wi-Fi and BLE over SDIO, base esp_hosted 1.4.1) with that project's LE Audio CIS link layer and its
experimental Bluetooth Classic layer ("Soft-BR"), plus `fw_guard` (trial boot, automatic rollback).

| | |
|---|---|
| Version (app descriptor) | 1.5.4, project `network_adapter`, ESP-IDF v5.5.5, chip ESP32-C6 |
| Size | 1 240 352 bytes (fits a 1.5 MB OTA slot) |
| SHA-256 | `deabad9104073009a2913f5566402ef7b8075077f33a8dfbc72b867e23cbf32d` |
| Built | 2026-11-27 from source with the upstream build (`c6_firmware/build.sh` steps) in `espressif/idf:v5.5.5@sha256:a9231d0697ab8f7517cc072e93b7c83e04907bfbfba80b6440d7dbbf90665cf2`: fw_guard, CIS and Classic engine host tests, simulator, `idf.py build`, hook verification - **RESULT: PASS** |
| Licenses | MIT (esp32-p4-c6-le-audio), Apache-2.0 (esp-hosted-mcu, ESP-IDF, Espressif BLE controller and PHY libraries as linked by ESP-IDF) |

sdr7b links it into the P4 app (`CONFIG_SDR7B_BT_EMBED_C6_IMAGE`) and checks it at run time (header, chip, project,
appended SHA-256 - `bt firmware info`). It is **never installed automatically**: only from Settings > BLUETOOTH >
C6 FIRMWARE or `bt firmware install INSTALL`, and only after the compatibility check passed and a verified UART
backup of the original C6 flash was confirmed. See [docs/BLUETOOTH.md](../docs/BLUETOOTH.md).

Not verified on the Waveshare board: installing it over the factory C6 firmware (the C6 of the test board reports
esp_hosted 1.4.7). Upstream verified the install only over its own earlier images on the M5Stack Tab5.
