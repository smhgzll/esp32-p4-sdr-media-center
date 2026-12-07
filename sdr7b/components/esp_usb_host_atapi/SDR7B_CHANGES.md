# Changes made for sdr7b

This is a copy of [esp_usb_host_atapi](https://github.com/kilrah/esp_usb_host_atapi) 0.2.2 (commit `de7cedb`,
Apache-2.0, copyright 2026 Andre Bernet). The upstream files keep their copyright and licence headers.

Changes (2026-12-07):

- `CMakeLists.txt`: no `idf_component.yml`. Upstream depends on ESP-IDF >= 6.0 and the `espressif/usb` component;
  sdr7b uses ESP-IDF 5.5, whose built-in `usb` component has every USB Host API the driver calls.
- `atapi_host_scan_existing()` (`include/usb/atapi_host.h`, `src/atapi_host.c`): a USB Host client that registers
  after a device enumerated gets no `NEW_DEV` event for it. In sdr7b the RTL-SDR driver installs the USB Host Library,
  so a drive that is plugged in at boot is usually enumerated before this driver registers.
- The example (`examples/`) and `idf_component.yml` are not copied.
