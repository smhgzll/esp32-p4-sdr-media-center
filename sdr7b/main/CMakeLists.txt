idf_component_register(
    SRCS "app_main.c" "radio.c" "dsp.c" "dsp_util.c" "msglog.c" "audio_out.c" "ui.c" "console.c"
         "rds.c" "aprs.c" "pocsag.c" "acars.c" "adsb.c" "ais.c" "ism.c"
         "dab_ofdm.c" "dab_fic.c" "dab_msc.c" "dab_viterbi.c" "dab_rx.c" "dabplus.c" "dab_player.c"
         "dab_mot.c" "dab_sls.c" "usb_info.c" "sstv.c" "sstv_rx.c"
    INCLUDE_DIRS "."
    REQUIRES esp_rtl_sdr nvs_flash esp_timer esp_driver_uart esp_mm
             waveshare__esp32_p4_wifi6_touch_lcd_7b espressif__esp-dsp lvgl__lvgl faad2
             esp_driver_jpeg usb espressif__libpng espressif__esp_codec_dev fatfs
)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wno-unused-function -Wno-format-truncation)
