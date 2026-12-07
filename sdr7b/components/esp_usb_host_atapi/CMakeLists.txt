# esp_usb_host_atapi 0.2.2 (https://github.com/kilrah/esp_usb_host_atapi, commit de7cedb, Apache-2.0, see LICENSE).
# Modified for sdr7b (2026-12-07), see SDR7B_CHANGES.md: builds against the USB Host Library built into
# ESP-IDF 5.5 (upstream needs IDF >= 6.0 and the espressif/usb component); atapi_host_scan_existing() added.
idf_component_register(SRCS "src/atapi_host.c"
                            "src/atapi_mmc.c"
                            "src/atapi_cdtext.c"
                            "src/atapi_fs.c"
                            "src/atapi_fs_iso9660.c"
                            "src/atapi_fs_udf.c"
                            "src/atapi_fs_vfs.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "private_include"
                       REQUIRES usb
                       PRIV_REQUIRES vfs
                       )
