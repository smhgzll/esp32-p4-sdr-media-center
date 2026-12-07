idf_component_register(
    SRCS "app_main.c" "radio.c" "dsp.c" "dsp_util.c" "msglog.c" "audio_out.c" "ui.c" "console.c"
         "rds.c" "aprs.c" "pocsag.c" "acars.c" "adsb.c" "ais.c" "ism.c"
         "dab_ofdm.c" "dab_fic.c" "dab_msc.c" "dab_viterbi.c" "dab_rx.c" "dabplus.c" "dab_player.c"
         "dab_mot.c" "dab_sls.c" "usb_info.c" "sstv.c" "sstv_rx.c"
         "atv.c" "atv_sync.c" "atv_channels.c" "atv_rx.c" "sdcard.c" "ui_atv.c" "sdr_perf.c" "ui_perf.c"
         "audio_route.c" "bt_pcm_ring.c" "bt_asrc.c" "bt_sink_core.c" "bt_sm.c" "bt_fwcheck.c" "bt_kvcache.c"
         "bt_audio_sink.c" "bt_firmware.c" "bt_manager.c" "bt_console.c" "ui_bt.c" "lv_mem_psram.c" "audio_eq.c" "ui_eq.c" "ui_theme.c"
         "c6_link.c" "wifi_util.c" "wifi_manager.c" "wifi_console.c" "ui_wifi.c" "web_util.c" "web_server.c"
         "fav_store.c" "fav.c" "ui_fav.c"
         "net_audio.c" "aes128.c" "alac.c" "raop_util.c" "raop.c" "ui_net.c" "dlna_util.c" "dlna.c"
         "cd_plan.c" "cd_player.c" "cd_meta.c" "media_usb.c" "media_tags.c" "media_pcm.c" "media_file.c" "media.c" "media_viz.c"
         "ui_art.c" "ui_media.c" "ui_cd.c" "ui_files.c" "ui_np.c" "ui_vlist.c" "ui_queue.c"
         "worldmap.c" "radiomap_parse.c" "radiomap.c" "ui_radiomap.c"
         "fonts/ui_latin_14.c" "fonts/ui_latin_16.c" "fonts/ui_latin_20.c" "fonts/ui_latin_48.c"
    INCLUDE_DIRS "."
    REQUIRES esp_rtl_sdr nvs_flash esp_timer esp_driver_uart esp_mm
             waveshare__esp32_p4_wifi6_touch_lcd_7b espressif__esp-dsp lvgl__lvgl faad2
             esp_driver_jpeg usb espressif__libpng espressif__esp_codec_dev fatfs
             p4_le_audio p4_bt_classic espressif__esp_hosted esp_wifi esp_netif esp_event esp_http_server esp_http_client esp_app_format espressif__mdns netcodecs mbedtls esp_driver_gpio
             esp_usb_host_atapi espressif__usb_host_msc json
)
# Web page: gzip-compressed at build time, served with Content-Encoding: gzip (web_server.c)
idf_build_get_property(python PYTHON)
set(WEB_GZ ${CMAKE_CURRENT_BINARY_DIR}/index.html.gz)
add_custom_command(OUTPUT ${WEB_GZ}
    COMMAND ${python} -c "import gzip,sys;open(sys.argv[2],'wb').write(gzip.compress(open(sys.argv[1],'rb').read(),9,mtime=0))"
            ${CMAKE_CURRENT_LIST_DIR}/web/index.html ${WEB_GZ}
    DEPENDS ${CMAKE_CURRENT_LIST_DIR}/web/index.html
    VERBATIM)
add_custom_target(sdr7b_web_gz DEPENDS ${WEB_GZ})
add_dependencies(${COMPONENT_LIB} sdr7b_web_gz)
target_add_binary_data(${COMPONENT_LIB} ${WEB_GZ} BINARY)
# World map of the radio map (Natural Earth, public domain; made by tools/gen_worldmap.py)
target_add_binary_data(${COMPONENT_LIB} "${CMAKE_CURRENT_LIST_DIR}/worldmap.bin" BINARY)
# Experimental ESP32-C6 image for Bluetooth audio (see bt_c6/README.md); installed only on explicit request.
if(CONFIG_SDR7B_BT_EMBED_C6_IMAGE)
    target_add_binary_data(${COMPONENT_TARGET} "${CMAKE_CURRENT_LIST_DIR}/../bt_c6/network_adapter_1.5.4.bin" BINARY)
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-unused-function -Wno-format-truncation)
# LVGL objects in PSRAM (lv_mem_psram.c, CONFIG_LV_USE_CUSTOM_MALLOC): make sure the linker takes the file
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u lv_malloc_core")
