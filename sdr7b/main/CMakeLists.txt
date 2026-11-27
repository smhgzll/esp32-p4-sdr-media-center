idf_component_register(
    SRCS "app_main.c" "radio.c" "dsp.c" "dsp_util.c" "msglog.c" "audio_out.c" "ui.c" "console.c"
         "rds.c" "aprs.c" "pocsag.c" "acars.c" "adsb.c" "ais.c" "ism.c"
         "dab_ofdm.c" "dab_fic.c" "dab_msc.c" "dab_viterbi.c" "dab_rx.c" "dabplus.c" "dab_player.c"
         "dab_mot.c" "dab_sls.c" "usb_info.c" "sstv.c" "sstv_rx.c"
         "atv.c" "atv_sync.c" "atv_channels.c" "atv_rx.c" "sdcard.c" "ui_atv.c" "sdr_perf.c" "ui_perf.c"
         "audio_route.c" "bt_pcm_ring.c" "bt_asrc.c" "bt_sink_core.c" "bt_sm.c" "bt_fwcheck.c" "bt_kvcache.c"
         "bt_audio_sink.c" "bt_firmware.c" "bt_manager.c" "bt_console.c" "ui_bt.c" "lv_mem_psram.c" "audio_eq.c" "ui_eq.c" "ui_theme.c"
    INCLUDE_DIRS "."
    REQUIRES esp_rtl_sdr nvs_flash esp_timer esp_driver_uart esp_mm
             waveshare__esp32_p4_wifi6_touch_lcd_7b espressif__esp-dsp lvgl__lvgl faad2
             esp_driver_jpeg usb espressif__libpng espressif__esp_codec_dev fatfs
             p4_le_audio p4_bt_classic espressif__esp_hosted esp_wifi mbedtls esp_driver_gpio
)
# Experimental ESP32-C6 image for Bluetooth audio (see bt_c6/README.md); installed only on explicit request.
if(CONFIG_SDR7B_BT_EMBED_C6_IMAGE)
    target_add_binary_data(${COMPONENT_TARGET} "${CMAKE_CURRENT_LIST_DIR}/../bt_c6/network_adapter_1.5.4.bin" BINARY)
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-unused-function -Wno-format-truncation)
# LVGL objects in PSRAM (lv_mem_psram.c, CONFIG_LV_USE_CUSTOM_MALLOC): make sure the linker takes the file
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lv_malloc_core")
