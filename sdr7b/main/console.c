/*
 * Tiny serial command shell on the USB-UART (CH343) port. Lets you drive and
 * debug the receiver without the touch screen:
 *
 *   f 100.5      tune (MHz)         m nfm        mode wfm|nfm|am|usb|lsb
 *   g 29.7|auto  tuner gain         v 70         volume 0-100
 *   sql -60|off  squelch dBFS       step 12500   tuning step (Hz)
 *   ppm 2        crystal correction bias on|off  bias-T (if supported)
 *   s            status             usbreset     clear USB safe-mode guard
 *   app adsb|ais|ism|listen  give the tuner to a decoder
 *   bri 60       screen brightness %
 */
#include "console.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "sdkconfig.h"

#include "radio.h"
#include "audio_out.h"
#include "usb_info.h"
#include "sstv_rx.h"

#define CONSOLE_UART CONFIG_ESP_CONSOLE_UART_NUM

static void print_status(void)
{
    radio_snapshot_t st;
    radio_get_snapshot(&st);
    static const char *status_names[] = {"no device", "starting", "streaming", "fault", "USB safe mode"};
    unsigned under, over;
    audio_out_get_stats(&under, &over);
    printf("status : %s  app %s  %s\n", status_names[st.status], radio_app_name(st.app), st.message);
    printf("device : %s\n", st.device);
    printf("vfo    : %.6f MHz  lo %.6f MHz  mode %s  step %u Hz\n", st.vfo_hz / 1e6,
           st.center_hz / 1e6, demod_mode_name(st.mode), (unsigned)st.step_hz);
    printf("rate   : %u S/s programmed, %u S/s effective\n", (unsigned)st.sample_rate,
           (unsigned)st.effective_sps);
    printf("drops  : app %u  usb overruns %u  audio under %u over %u\n", (unsigned)st.app_drops,
           (unsigned)st.usb_overruns, under, over);
    printf("signal : %.1f dBFS  squelch %s (%d)%s\n", st.channel_dbfs,
           st.squelch_open ? "open" : "closed", st.squelch_db, st.stereo ? "  STEREO" : "");
    printf("gain   : %s %.1f dB (%d steps)  ppm %d  vol %d\n", st.gain_auto ? "auto" : "manual",
           st.gain_tenth_db / 10.0f, st.gain_count, st.ppm, audio_out_get_volume());
    printf("dsp    : %.0f%% of core 1, free heap int %u psram %u\n", st.dsp_load * 100.0f,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

static void handle(char *line)
{
    char *cmd = strtok(line, " \t");
    char *arg = strtok(NULL, " \t");
    if (!cmd) {
        return;
    }
    if (!strcasecmp(cmd, "f") && arg) {
        radio_set_vfo((uint32_t)llround(atof(arg) * 1e6));
    } else if (!strcasecmp(cmd, "m") && arg) {
        for (int i = 0; i < DEMOD_COUNT; i++) {
            if (!strcasecmp(arg, demod_mode_name((demod_mode_t)i))) {
                radio_set_mode((demod_mode_t)i);
            }
        }
    } else if (!strcasecmp(cmd, "g") && arg) {
        radio_snapshot_t st;
        radio_get_snapshot(&st);
        if (!strcasecmp(arg, "auto")) {
            radio_set_gain(true, st.gain_tenth_db);
        } else {
            radio_set_gain(false, (int)lroundf(atof(arg) * 10.0f));
        }
    } else if (!strcasecmp(cmd, "v") && arg) {
        audio_out_set_volume(atoi(arg));
    } else if (!strcasecmp(cmd, "sql") && arg) {
        radio_set_squelch(!strcasecmp(arg, "off") ? RADIO_SQUELCH_OFF : atoi(arg));
    } else if (!strcasecmp(cmd, "step") && arg) {
        radio_set_step((uint32_t)atoi(arg));
    } else if (!strcasecmp(cmd, "ppm") && arg) {
        radio_set_ppm(atoi(arg));
    } else if (!strcasecmp(cmd, "bias") && arg) {
        radio_set_bias_tee(!strcasecmp(arg, "on"));
    } else if (!strcasecmp(cmd, "app") && arg) {
        static const char *names[] = {"listen", "adsb", "ais", "ism", "dab"};
        for (int i = 0; i < RADIO_APP_COUNT; i++) {
            if (!strcasecmp(arg, names[i])) {
                radio_set_app((radio_app_t)i);
            }
        }
    } else if (!strcasecmp(cmd, "dab") && arg) {
        for (int i = 0; i < DAB_NUM_CHANNELS; i++) {
            if (!strcasecmp(arg, radio_dab_channel_name(i))) {
                radio_dab_set_channel(i);
            }
        }
    } else if (!strcasecmp(cmd, "dabscan")) {
        radio_dab_scan();
    } else if (!strcasecmp(cmd, "dabplay") && arg) {
        radio_dab_play((uint32_t)strtoul(arg, NULL, 16));
    } else if (!strcasecmp(cmd, "dabls")) {
        static dab_ensemble_t ens;
        radio_dab_state_t st;
        dab_rx_status_t rx;
        dabplus_info_t au;
        radio_dab_get(&st, &ens, &rx, &au);
        printf("DAB %s: sync %s  SNR %.1f dB  MER %.1f dB  foff %.0f Hz  FIB %u/%u\n",
               radio_dab_channel_name(st.channel), rx.ofdm.sync == DAB_SYNC_LOCKED ? "LOCK" : "search",
               rx.ofdm.snr_db, rx.ofdm.mer_db, rx.ofdm.freq_offset_hz, (unsigned)rx.fic.fibs_ok,
               (unsigned)rx.fic.fibs);
        printf("ensemble %04X '%s', %d services  ECC %s%02X LTO %+d min  country %s\n", ens.eid, ens.label,
               ens.num_services, ens.ecc_valid ? "" : "?", ens.ecc, ens.lto * 30,
               ens.ecc_valid && dab_country_name(ens.ecc, (uint8_t)(ens.eid >> 12)) ? dab_country_name(ens.ecc, (uint8_t)(ens.eid >> 12)) : "?");
        if (ens.time_valid) {
            printf("time   : MJD %u %02u:%02u:%02u UTC (FIG 0/10 #%u)\n", (unsigned)ens.mjd, ens.hour, ens.minute,
                   ens.second, (unsigned)ens.time_seq);
        }
        for (int i = 0; i < ens.num_services; i++) {
            const dab_service_t *sv = &ens.services[i];
            printf("  %08X %-16s %s subch %d %u kbit/s  %s\n", (unsigned)sv->sid, sv->label,
                   sv->is_dabplus ? "DAB+" : "DAB ", sv->subch.id, sv->subch.bitrate, dab_pty_name(sv->pty));
        }
        printf("playing %08X: subch %d sync %d superframes %u RS fix %u bad %u AU ok %u crc %u | AAC dec %u err %u drop %u\n",
               (unsigned)st.playing_sid, rx.subch, au.sync, (unsigned)au.superframes_ok,
               (unsigned)au.rs_corrected, (unsigned)au.rs_uncorrectable, (unsigned)au.au_ok,
               (unsigned)au.au_crc_fail, (unsigned)st.aac_decoded, (unsigned)st.aac_errors,
               (unsigned)st.aac_dropped);
        if (au.dls[0]) {
            printf("DLS: %s\n", au.dls);
        }
        printf("MOT data groups %u, slides %u received / %u decoded\n", (unsigned)st.mot_groups,
               (unsigned)st.slides_rx, (unsigned)st.slides_ok);
        return;
    } else if (!strcasecmp(cmd, "sstv")) {
        if (arg) {
            sstv_rx_set_source(!strcasecmp(arg, "mic") ? SSTV_SRC_MIC : !strcasecmp(arg, "radio") ? SSTV_SRC_RADIO
                                                                                               : SSTV_SRC_OFF);
        }
        sstv_rx_info_t in;
        sstv_rx_get_info(&in);
        static const char *src[] = {"off", "mic", "radio"};
        printf("SSTV %s (decoder %s, mic %s, gain %d dB, SD %s, saved %d)\n", src[in.source],
               in.ready ? "ready" : "-", in.mic_ok ? "open" : "-", in.mic_gain_db, in.sd_ok ? "yes" : "no", in.saved);
        printf("  %s %s %d/%d lines, level %.1f dBFS, tone %.0f Hz, slant %+.0f ppm, syncs %d, done %u\n",
               in.st.state == SSTV_RECEIVING ? "receiving" : "idle", sstv_mode_name(in.st.mode), in.st.lines_done,
               in.st.lines_total, in.st.level_dbfs, in.st.tone_hz, in.st.slant_ppm, in.st.syncs,
               (unsigned)in.st.images_done);
        return;
    } else if (!strcasecmp(cmd, "dac")) {
        char *arg2 = strtok(NULL, " \t");
        if (arg && !strcasecmp(arg, "onboard")) {
            audio_out_set_route(AUDIO_ROUTE_ONBOARD);
        } else if (arg && !strcasecmp(arg, "ext")) {
            audio_out_set_route(AUDIO_ROUTE_EXT);
        } else if (arg && !strcasecmp(arg, "both")) {
            audio_out_set_route(AUDIO_ROUTE_BOTH);
        } else if (arg && !strcasecmp(arg, "force") && arg2) {
            audio_out_set_ext_force(!strcasecmp(arg2, "on"));
        }
        printf("PCM5102A %s%s, choice: %s, playing: %s\n", audio_out_ext_detected() ? "detected" : "not detected",
               audio_out_get_ext_force() ? " (forced on)" : "", audio_route_name(audio_out_get_route()),
               audio_route_name(audio_out_get_active_route()));
        return;
    } else if (!strcasecmp(cmd, "usb")) {
        static usb_info_dev_t d[USB_INFO_MAX_DEV];
        bool ok = false;
        const size_t n = usb_info_get(d, USB_INFO_MAX_DEV, &ok);
        printf("USB host client %s, %u device(s)\n", ok ? "up" : "not ready", (unsigned)n);
        for (size_t i = 0; i < n; i++) {
            printf("  addr %u port %u %04x:%04x USB %x.%02x rev %x.%02x speed %u '%s' '%s' sn '%s'\n"
                   "     %s-powered, max %u mA, cfg %u, %u ifaces, ep0 %u\n",
                   d[i].addr, d[i].parent_port, d[i].vid, d[i].pid, d[i].bcd_usb >> 8, d[i].bcd_usb & 0xFF,
                   d[i].bcd_device >> 8, d[i].bcd_device & 0xFF, d[i].speed, d[i].manufacturer, d[i].product,
                   d[i].serial, d[i].self_powered ? "self" : "bus", d[i].max_power_ma, d[i].config_value,
                   d[i].num_interfaces, d[i].mps0);
        }
        return;
    } else if (!strcasecmp(cmd, "bri") && arg) {
        radio_set_brightness(atoi(arg));
    } else if (!strcasecmp(cmd, "s")) {
        print_status();
        return;
    } else if (!strcasecmp(cmd, "usbreset")) {
        radio_reset_usb_guard();
        printf("USB fault guard cleared - press RESET to retry USB host\n");
        return;
    } else {
        printf("commands: f <MHz> | m wfm|nfm|am|usb|lsb | g <dB>|auto | v <0-100> |\n"
               "          sql <dBFS>|off | step <Hz> | ppm <n> | bias on|off | s | usbreset |\n"
               "          app listen|adsb|ais|ism|dab | bri <5-100> | dab <12C> | dabscan | dabls | dabplay <sid> | usb |\n"
               "          sstv [off|mic|radio] | dac [onboard|ext|both|force on|off]\n");
        return;
    }
    printf("ok\n");
}

static void console_task(void *arg)
{
    (void)arg;
    char line[96];
    size_t len = 0;
    while (true) {
        uint8_t c;
        if (uart_read_bytes(CONSOLE_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len > 0) {
                line[len] = 0;
                printf("\n");
                handle(line);
                len = 0;
            }
        } else if ((c == 8 || c == 127) && len > 0) {
            len--;
        } else if (c >= 32 && c < 127 && len < sizeof(line) - 1) {
            line[len++] = (char)c;
            putchar(c); /* echo */
            fflush(stdout);
        }
    }
}

void console_start(void)
{
    if (!uart_is_driver_installed(CONSOLE_UART)) {
        if (uart_driver_install(CONSOLE_UART, 512, 0, 0, NULL, 0) != ESP_OK) {
            return;
        }
    }
    xTaskCreatePinnedToCore(console_task, "console", 4096, NULL, 3, NULL, 0);
    printf("\nsdr7b console ready - type 'help'\n");
}
