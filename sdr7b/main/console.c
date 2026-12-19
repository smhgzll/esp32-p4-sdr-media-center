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
 *   atv ...      analog TV (type 'atv help')
 *   bt ...       Bluetooth audio (type 'bt help')   out ...  output set
 *   wifi ...     Wi-Fi station (type 'wifi help')   airplay  AirPlay receiver   dlna  DLNA renderer   stream [stop]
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
#include "esp_memory_utils.h"
#include "sdkconfig.h"

#include "radio.h"
#include "audio_out.h"
#include "usb_info.h"
#include "sstv_rx.h"
#include "atv_rx.h"
#include "ui.h"
#include "sdr_perf.h"
#include "msglog.h"
#include "radiomap.h"
#include "esp_log.h"
#include "lvgl.h"
#include "bsp/display.h"
#include "bsp/esp-bsp.h"

#define CONSOLE_UART CONFIG_ESP_CONSOLE_UART_NUM

/* allocated internal DMA-capable blocks of 2 KB and more, histogram by size (who holds the fast RAM) */
typedef struct {
    uint32_t size[48], count[48];
    int n;
    uint32_t small, small_n;
} memw_t;

static bool mem_walk_cb(walker_heap_into_t h, walker_block_info_t b, void *u)
{
    (void)h;
    memw_t *w = u;
    if (!b.used || !esp_ptr_dma_capable(b.ptr)) {
        return true;
    }
    if (b.size < 2048) {
        w->small += (uint32_t)b.size;
        w->small_n++;
        return true;
    }
    for (int i = 0; i < w->n; i++) {
        if (w->size[i] == b.size) {
            w->count[i]++;
            return true;
        }
    }
    if (w->n < 48) {
        w->size[w->n] = (uint32_t)b.size;
        w->count[w->n++] = 1;
    }
    return true;
}

static void mem_blocks(void)
{
    memw_t *w = heap_caps_calloc(1, sizeof(memw_t), MALLOC_CAP_SPIRAM);
    if (!w) {
        return;
    }
    heap_caps_walk(MALLOC_CAP_INTERNAL, mem_walk_cb, w);
    uint32_t total = w->small;
    printf("DMA-capable internal blocks in use:\n");
    for (int i = 0; i < w->n; i++) {
        printf("  %6u B x %u\n", (unsigned)w->size[i], (unsigned)w->count[i]);
        total += w->size[i] * w->count[i];
    }
    printf("  small (< 2 KB): %u B in %u blocks; total %u B\n", (unsigned)w->small, (unsigned)w->small_n,
           (unsigned)total);
    heap_caps_free(w);
}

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
    /* MALLOC_CAP_INTERNAL includes LP RAM (~31 KB, slow, no DMA): show the DMA-capable part separately */
    printf("memory : internal %u (DMA-capable %u, largest DMA block %u), PSRAM largest %u\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    printf("ui     : %u full-screen redraws (too many small changes in one frame)\n", (unsigned)ui_full_redraws());
}

/* ---------------------------------------------------------------- analog TV */

static uint32_t crc32_buf(const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) {
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }
    return ~c;
}

/* Capture IQ into PSRAM, then send it with bin_dump() (info: "atv <rate>
 * <center_hz> <picture_offset_hz>"). tests/host/atv_dump.py is the PC side. */
/* Raw binary transfer: "BINDUMP <bytes> <baud> <info>\n", pause, data,
 * CRC-32 (LE), back to the normal baud rate. */
static void bin_dump(const uint8_t *d, size_t bytes, int baud, const char *info)
{
    const uint32_t crc = crc32_buf(d, bytes);
    atv_rx_set_debug(false);
    printf("BINDUMP %u %d %s\n", (unsigned)bytes, baud, info);
    fflush(stdout);
    uart_wait_tx_done(CONSOLE_UART, pdMS_TO_TICKS(500));
    msglog_mute(true);
    esp_log_level_set("*", ESP_LOG_NONE);
    vTaskDelay(pdMS_TO_TICKS(100));
    uart_set_baudrate(CONSOLE_UART, (uint32_t)baud);
    vTaskDelay(pdMS_TO_TICKS(400)); /* PC switches too */
    for (size_t o = 0; o < bytes; o += 4096) {
        const size_t n = bytes - o < 4096 ? bytes - o : 4096;
        uart_write_bytes(CONSOLE_UART, d + o, n);
    }
    const uint8_t c4[4] = {(uint8_t)crc, (uint8_t)(crc >> 8), (uint8_t)(crc >> 16), (uint8_t)(crc >> 24)};
    uart_write_bytes(CONSOLE_UART, c4, 4);
    uart_wait_tx_done(CONSOLE_UART, pdMS_TO_TICKS(60000));
    vTaskDelay(pdMS_TO_TICKS(300));
    uart_set_baudrate(CONSOLE_UART, CONFIG_ESP_CONSOLE_UART_BAUDRATE);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_log_level_set("*", ESP_LOG_INFO);
    msglog_mute(false);
    printf("\nBINDUMP done, crc %08x\n", (unsigned)crc);
}

static void atv_dump(uint32_t ms, int baud)
{
    if (!atv_rx_capture(ms, false)) {
        printf("capture not possible (start the TV receiver; max ~1 s; enough PSRAM?)\n");
        return;
    }
    size_t bytes = 0;
    uint32_t rate = 0, center = 0;
    const uint8_t *d = NULL;
    for (int i = 0; i < 400 && !(d = atv_rx_capture_data(&bytes, &rate, &center)); i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!d) {
        printf("capture timed out\n");
        atv_rx_capture_free();
        return;
    }
    atv_settings_t s;
    atv_rx_get_settings(&s);
    char info[64];
    snprintf(info, sizeof(info), "atv %u %u %d", (unsigned)rate, (unsigned)center, (int)s.lo_offset_hz);
    bin_dump(d, bytes, baud, info);
    atv_rx_capture_free();
}

/* Screenshot of the LVGL screen (or the top layer: fullscreen TV), RGB565 */
static void screenshot(bool top, int baud)
{
    int w, h, stride;
    void *b = ui_snapshot(top, 3000, &w, &h, &stride);
    if (!b) {
        printf("snapshot failed (memory?)\n");
        return;
    }
    char info[48];
    snprintf(info, sizeof(info), "shot %d %d %d", w, h, stride);
    bin_dump(((lv_draw_buf_t *)b)->data, (size_t)stride * h, baud, info);
    ui_snapshot_free(b);
}

static void atv_print_stats(void)
{
    atv_rx_status_t st;
    atv_rx_get_status(&st);
    const atv_stats_t *s = &st.st;
    const atv_settings_t *c = &st.set;
    printf("ATV %s %s  picture %.4f MHz (%s%s%s) %s, plan %s, %s\n", st.active ? "running" : "stopped",
           c->av == ATV_AV_AUDIO ? "AUDIO" : "VIDEO", st.picture_hz / 1e6, st.ch_name[0] ? "ch " : "manual",
           st.ch_name, st.preset_name[0] ? " " : "", atv_standard(c->std)->name, atv_plan_name(c->plan),
           st.preset_name);
    printf("  rate %u, carrier offset %d kHz, AFC %s %+d kHz, demod %s, NR %d, sharp %d, sync %d%% %s, PLL %d, width %d, %s\n",
           (unsigned)c->rate, (int)(c->lo_offset_hz / 1000), c->afc ? "on" : "off", (int)(st.afc_hz / 1000),
           atv_demod_name(c->demod), c->nr, atv_rx_get_sharpness(), c->sync_level, c->sync_auto ? "auto" : "fixed", c->pll, c->width,
           atv_deint_name(c->deint));
    printf("  gain %s %.1f dB%s\n", c->gain_auto ? "auto" : "manual", st.gain_tenth_db / 10.0f,
           st.selftest ? "   ** SELF-TEST SIGNAL **" : "");
    printf("  notch %s", st.notch_auto ? "auto" : "off");
    if (st.notch_on) {
        printf(": removing a tone at %.4f MHz (%.1f dB vs sync tip)", st.notch_abs_hz / 1e6, st.notch_db);
    }
    if (st.notch2_on) {
        printf("%s %.4f MHz (%.1f dB)", st.notch_on ? " and" : ": removing a tone at", st.notch2_abs_hz / 1e6, st.notch2_db);
    }
    printf("\n");
    if (st.active) {
        printf("  cpu: decoder %.1f%% of a core (lines %.1f%%, fields %.1f%%), %.0f sync pulses/s handled%s\n",
               st.cpu_total_pct, st.cpu_lines_pct, st.cpu_fields_pct, st.pulses_per_s,
               st.render_skip ? ", drawing every other frame (CPU limit)" : "");
    }
    if (st.st_valid) {
        printf("  H %s %.0f%%  V %s  field %s  line %.3f us (%+.0f ppm)  field %.1f lines  sync %.2f us\n",
               s->h_lock ? "LOCK" : "----", s->h_match * 100.0f, s->v_lock ? "LOCK" : "----",
               s->field_lock ? "OK" : "--", s->line_us, s->line_ppm, s->field_lines, s->sync_width_us);
        printf("  carrier %+.1f kHz from tuner%s (error vs channel %+.1f kHz), tip %.1f dBFS, SNR %.1f dB, conf %d\n",
               s->carrier_hz / 1e3, s->carrier_valid ? "" : " (?)", st.carrier_err_khz, s->tip_dbfs, s->snr_db,
               atv_confidence(s));
        printf("  levels tip %.3f blank %.3f white %.3f thr %.3f | %.1f fps %.1f fields/s, dropped %u\n", s->tip,
               s->blank, s->white, s->sync_threshold, st.fps, st.field_rate, (unsigned)st.frames_dropped);
        printf("  lines %u matched %u fields %u vsync %u flywheel %u resync %u resets %u | native %.0f px, out %dx%d\n",
               (unsigned)s->lines, (unsigned)s->lines_matched, (unsigned)s->fields, (unsigned)s->vsyncs,
               (unsigned)s->vsync_flywheel, (unsigned)s->h_resyncs, (unsigned)s->resets, s->native_px, s->out_w,
               s->out_h);
    }
    if (st.scanning) {
        printf("  scanning %d/%d %.2f MHz, %d found\n", st.scan_pos + 1, st.scan_total, st.scan_hz / 1e6,
               st.scan_found);
    }
}

static void atv_cmd(char *a1)
{
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    char *a4 = strtok(NULL, " \t");
    atv_settings_t s;
    atv_rx_get_settings(&s);
    if (!a1 || !strcasecmp(a1, "stats") || !strcasecmp(a1, "s")) {
        atv_print_stats();
        return;
    }
    bool apply = false;
    if (!strcasecmp(a1, "start")) {
        radio_set_app(RADIO_APP_ATV);
    } else if (!strcasecmp(a1, "stop")) {
        radio_set_app(RADIO_APP_LISTEN);
    } else if (!strcasecmp(a1, "scan")) {
        if (a2 && !strcasecmp(a2, "stop")) {
            atv_rx_scan_cancel();
        } else if (a2 && a3 && atof(a2) > 0) {
            atv_rx_scan(ATV_SCAN_RANGE, (uint32_t)llround(atof(a2) * 1e6), (uint32_t)llround(atof(a3) * 1e6),
                        a4 ? (uint32_t)llround(atof(a4) * 1e6) : 1000000);
        } else {
            atv_scan_band_t b = ATV_SCAN_ALL;
            if (a2) {
                b = !strcasecmp(a2, "vhf") ? ATV_SCAN_VHF : !strcasecmp(a2, "vhf1") ? ATV_SCAN_VHF1
                  : !strcasecmp(a2, "vhf3") ? ATV_SCAN_VHF3 : !strcasecmp(a2, "uhf") ? ATV_SCAN_UHF : ATV_SCAN_ALL;
            }
            radio_set_app(RADIO_APP_ATV);
            atv_rx_scan(b, 0, 0, 0);
        }
    } else if (!strcasecmp(a1, "ch") && a2) {
        const int i = atv_plan_find(s.plan, a2);
        if (i < 0) {
            printf("unknown channel '%s' in plan %s\n", a2, atv_plan_name(s.plan));
            return;
        }
        atv_rx_set_channel(i);
    } else if (!strcasecmp(a1, "freq") && a2) {
        atv_rx_set_freq((uint32_t)llround(atof(a2) * 1e6));
    } else if (!strcasecmp(a1, "fine") && a2) {
        atv_rx_fine((int32_t)lround(atof(a2) * 1e3));
    } else if ((!strcasecmp(a1, "next") || !strcasecmp(a1, "ch+"))) {
        atv_rx_step(1);
    } else if ((!strcasecmp(a1, "prev") || !strcasecmp(a1, "ch-"))) {
        atv_rx_step(-1);
    } else if (!strcasecmp(a1, "rate") && a2) {
        s.rate = (uint32_t)atoi(a2);
        apply = true;
    } else if (!strcasecmp(a1, "offset")) {
        if (!a2) {
            printf("picture carrier %d kHz from the tuner centre (atv offset <kHz>)\n", (int)(s.lo_offset_hz / 1000));
            return;
        }
        s.lo_offset_hz = (int32_t)lround(atof(a2) * 1e3);
        apply = true;
    } else if ((!strcasecmp(a1, "standard") || !strcasecmp(a1, "std")) && a2) {
        const atv_standard_t *sd = atv_standard_by_key(a2);
        if (!sd) {
            printf("standards: pal-bg pal-i pal-dk secam-dk secam-l ntsc-m nbtv custom\n");
            return;
        }
        s.std = sd->id;
        apply = true;
    } else if (!strcasecmp(a1, "plan") && a2) {
        s.plan = !strcasecmp(a2, "oirt") ? ATV_PLAN_OIRT : !strcasecmp(a2, "us") ? ATV_PLAN_US : ATV_PLAN_EU;
        s.channel = -1;
        s.manual_hz = atv_rx_picture_hz(&s);
        apply = true;
    } else if (!strcasecmp(a1, "gain") && a2) {
        s.gain_auto = !strcasecmp(a2, "auto");
        if (!s.gain_auto) {
            s.gain_tenth_db = (int)lroundf((float)atof(a2) * 10.0f);
        }
        apply = true;
    } else if (!strcasecmp(a1, "sync") && a2) {
        if (!strcasecmp(a2, "auto")) {
            s.sync_auto = true;
        } else if (!strcasecmp(a2, "fixed") || !strcasecmp(a2, "manual")) {
            s.sync_auto = false;
        } else {
            s.sync_level = atoi(a2);
        }
        apply = true;
    } else if (!strcasecmp(a1, "audio") && a2) {
        s.av = !strcasecmp(a2, "on") ? ATV_AV_AUDIO : ATV_AV_VIDEO;
        apply = true;
    } else if (!strcasecmp(a1, "demod") && a2) {
        s.demod = !strncasecmp(a2, "coh", 3) ? ATV_DEMOD_COHERENT : ATV_DEMOD_ENVELOPE;
        apply = true;
    } else if (!strcasecmp(a1, "nr") && a2) {
        s.nr = atoi(a2);
        apply = true;
    } else if (!strcasecmp(a1, "pll") && a2) {
        s.pll = !strcasecmp(a2, "fast") ? ATV_PLL_FAST : !strcasecmp(a2, "slow") ? ATV_PLL_SLOW : ATV_PLL_NORMAL;
        apply = true;
    } else if (!strcasecmp(a1, "halign") && a2) {
        s.h_align_us = (float)atof(a2);
        apply = true;
    } else if (!strcasecmp(a1, "valign") && a2) {
        s.v_align = atoi(a2);
        apply = true;
    } else if (!strcasecmp(a1, "width") && a2) {
        s.width = atoi(a2);
        apply = true;
    } else if (!strcasecmp(a1, "deint") && a2) {
        s.deint = !strcasecmp(a2, "bob") ? ATV_DEINT_BOB : !strcasecmp(a2, "field") ? ATV_DEINT_FIELD : ATV_DEINT_WEAVE;
        apply = true;
    } else if (!strcasecmp(a1, "afc") && a2) {
        s.afc = !strcasecmp(a2, "on");
        apply = true;
    } else if (!strcasecmp(a1, "polarity") && a2) {
        s.polarity = !strncasecmp(a2, "neg", 3) ? ATV_POL_NEGATIVE : !strncasecmp(a2, "pos", 3) ? ATV_POL_POSITIVE
                                                                                               : ATV_POL_AUTO;
        apply = true;
    } else if (!strcasecmp(a1, "deemph") && a2) {
        s.deemph_us = atoi(a2);
        apply = true;
    } else if (!strcasecmp(a1, "snapshot")) {
        atv_rx_snapshot();
    } else if (!strcasecmp(a1, "record") && a2) {
        if (!atv_rx_capture((uint32_t)atoi(a2), true)) {
            printf("capture not possible (receiver running? memory?)\n");
            return;
        }
    } else if (!strcasecmp(a1, "dump")) {
        atv_dump(a2 ? (uint32_t)atoi(a2) : 250, a3 ? atoi(a3) : 3000000);
        return;
    } else if (!strcasecmp(a1, "export")) {
        atv_rx_export();
    } else if (!strcasecmp(a1, "list")) {
        static atv_preset_t p[ATV_MAX_PRESETS];
        const size_t n = atv_rx_get_presets(p, ATV_MAX_PRESETS);
        for (size_t i = 0; i < n; i++) {
            printf("  %2u  %9.4f MHz  %-4s %-17s %-9s score %3d  %4d dBFS %s%s\n", (unsigned)i, p[i].picture_hz / 1e6,
                   p[i].ch, p[i].name, atv_standard((atv_std_id_t)p[i].std)->name, p[i].score, p[i].level_db,
                   (p[i].flags & ATV_PRESET_FOUND) ? "found " : "", (p[i].flags & ATV_PRESET_USER) ? "user" : "");
        }
        printf("%u stored channel(s)\n", (unsigned)n);
        return;
    } else if (!strcasecmp(a1, "preset") && a2) {
        atv_rx_tune_preset(atoi(a2));
    } else if (!strcasecmp(a1, "name") && a2) {
        /* the rest of the line is the name */
        char name[40];
        snprintf(name, sizeof(name), "%s%s%s%s%s", a2, a3 ? " " : "", a3 ? a3 : "", a4 ? " " : "", a4 ? a4 : "");
        atv_rx_name_current(name);
    } else if (!strcasecmp(a1, "clear")) {
        atv_rx_clear_presets();
    } else if (!strcasecmp(a1, "bench")) {
        atv_rx_bench();
        return;
    } else if (!strcasecmp(a1, "sharp") && a2) {
        atv_rx_set_sharpness(atoi(a2));
    } else if (!strcasecmp(a1, "notch") && a2) {
        atv_rx_set_notch_auto(!strcasecmp(a2, "auto") || !strcasecmp(a2, "on"));
    } else if (!strcasecmp(a1, "selftest") && a2) {
        atv_rx_set_selftest(!strcasecmp(a2, "on"));
    } else if (!strcasecmp(a1, "debug") && a2) {
        atv_rx_set_debug(!strcasecmp(a2, "on"));
    } else {
        printf("atv start|stop | scan [all|vhf|vhf1|vhf3|uhf|<MHz> <MHz> [step]|stop] | ch <E5|32> | freq <MHz>\n"
               "    fine <kHz> | next | prev | rate <S/s> | offset [kHz] | standard pal-bg|pal-i|pal-dk|secam-dk|secam-l|ntsc-m\n"
               "    plan eu|oirt|us | gain auto|<dB> | sync auto|fixed|<20-80> | audio on|off | demod env|coh\n"
               "    nr <0-3> | pll fast|normal|slow | halign <us> | valign <rows> | width <px> | deint weave|bob|field\n"
               "    afc on|off | notch auto|off | sharp 0-3 | polarity auto|neg|pos | deemph 50|75 | snapshot | record <ms> | dump <ms> [baud]\n"
               "    export | list | preset <n> | name <text> | clear | stats | debug on|off | selftest on|off\n");
        return;
    }
    if (apply) {
        atv_rx_apply_settings(&s);
    }
    printf("ok\n");
}

void console_bt_cmd(char *arg);  /* bt_console.c */
int ui_theme_get(void);           /* ui_theme.c */
void ui_theme_set(int theme);
const char *ui_theme_name(int theme);
int ui_theme_find(const char *name);
void console_out_cmd(char *arg); /* bt_console.c */
void console_eq_cmd(char *arg);  /* bt_console.c */
void console_wifi_cmd(char *arg); /* wifi_console.c */
void console_airplay_cmd(char *arg);
void console_stream_cmd(char *arg);
void console_dlna_cmd(char *arg);
void console_media_cmd(char *arg); /* media.c */
void console_cd_cmd(char *arg);
void console_audio_cmd(char *arg);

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
    } else if (!strcasecmp(cmd, "rtlagc") && arg) {
        radio_set_rtl_agc(!strcasecmp(arg, "on") ? 1 : !strcasecmp(arg, "off") ? 0 : -1);
    } else if (!strcasecmp(cmd, "bias") && arg) {
        radio_set_bias_tee(!strcasecmp(arg, "on"));
    } else if (!strcasecmp(cmd, "app") && arg) {
        static const char *names[RADIO_APP_COUNT] = {"listen", "adsb", "ais", "ism", "dab", "atv", "bench"};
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
    } else if (!strcasecmp(cmd, "bt")) {
        console_bt_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "out")) {
        console_out_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "eq")) {
        console_eq_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "wifi")) {
        console_wifi_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "airplay")) {
        console_airplay_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "stream")) {
        console_stream_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "dlna")) {
        console_dlna_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "media")) {
        console_media_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "cd")) {
        console_cd_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "audio")) {
        console_audio_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "theme")) {
        const int t = arg ? ui_theme_find(arg) : -1;
        if (t >= 0) {
            bsp_display_lock(-1);
            ui_theme_set(t);
            bsp_display_unlock();
        }
        printf("theme: %s  (graphite | nord | mocha | tokyo | night | red)\n", ui_theme_name(t >= 0 ? t : ui_theme_get()));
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
        char act[48];
        audio_outputs_text(audio_out_get_active_outputs(), act, sizeof(act));
        printf("PCM5102A %s%s, choice: %s, playing: %s\n", audio_out_ext_detected() ? "detected" : "not detected",
               audio_out_get_ext_force() ? " (forced on)" : "", audio_route_name(audio_out_get_route()), act);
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
    } else if (!strcasecmp(cmd, "sdr")) {
        char *a2 = strtok(NULL, " \t");
        if (arg && !strcasecmp(arg, "rate") && a2) {
            sdrp_set_manual_rate((uint32_t)strtoul(a2, NULL, 10));
        } else if (arg && !strcasecmp(arg, "benchmark")) {
            if (a2 && !strcasecmp(a2, "stop")) {
                sdrp_benchmark_stop();
            } else {
                printf("%s\n", sdrp_benchmark_start(a2 && !strcasecmp(a2, "extended")) ? "started" : "not started");
            }
        } else if (arg && !strcasecmp(arg, "performance") && a2) {
            sdrp_set_mode(!strcasecmp(a2, "auto") || !strcasecmp(a2, "performance") ? SDRP_PERFORMANCE
                          : !strcasecmp(a2, "manual") ? SDRP_MANUAL : SDRP_STANDARD);
        } else if (arg && !strcasecmp(arg, "fallback") && a2) {
            sdrp_set_fallback(!strcasecmp(a2, "on"));
        } else if (arg && !strcasecmp(arg, "profile") && a2 && !strcasecmp(a2, "reset")) {
            sdrp_reset_profile();
        } else if (arg && strcasecmp(arg, "stats") && strcasecmp(arg, "rate")) {
            printf("sdr rate [S/s] | benchmark [extended|stop] | performance auto|standard|manual | fallback on|off |\n"
                   "    stats | profile reset\n");
            return;
        }
        static sdrp_status_t st;
        sdrp_get_status(&st);
        radio_snapshot_t rs;
        radio_get_snapshot(&rs);
        radio_usb_stats_t u;
        radio_get_usb_stats(&u);
        float c0, c1;
        sdrp_core_load(&c0, &c1);
        printf("SDR %s: programmed %u, effective %u S/s (%.2f MB/s), mode %s, manual %u, fallback %s%s\n",
               radio_app_name(rs.app), (unsigned)rs.sample_rate, (unsigned)rs.effective_sps, rs.effective_sps * 2e-6,
               sdrp_mode_name(st.mode), (unsigned)st.manual_rate, st.fallback ? "on" : "off",
               st.fallback_rate ? " (capped)" : "");
        printf("  USB errors %u short %u overruns %u ring drops %u app drops %u | DSP %.0f%% CPU0 %.0f%% CPU1 %.0f%%\n",
               (unsigned)u.transfer_errors, (unsigned)u.short_transfers, (unsigned)u.overruns, (unsigned)u.ring_drops,
               (unsigned)rs.app_drops, rs.dsp_load * 100.0f, c0 * 100.0f, c1 * 100.0f);
        if (st.live_rate && st.live_rate == rs.sample_rate && st.live_delivered_pct > 0.0f) {
            printf("  TV stream: %.2f%% of the programmed samples arrive (last 5 s)%s\n", st.live_delivered_pct,
                   st.live_delivered_pct < 97.0f ? " - SAMPLES LOST, choose another rate" : "");
        }
        printf("  device '%s', verified %u S/s, benchmark: %s\n", st.device, (unsigned)st.verified_rate, st.state);
        for (int i = 0; i < SDRP_NRATES; i++) {
            const sdrp_result_t *x = &st.res[i];
            if (!x->raw && !x->dsp) {
                continue;
            }
            printf("  %9u  raw %-11s dsp %-11s%s delivered %6.2f%% gaps %u drops %u ovr %u xfer err %u short %u ring %u DSP %.0f%% (%u s)\n",
                   (unsigned)x->requested, sdrp_class_name((sdrp_class_t)x->raw), sdrp_class_name((sdrp_class_t)x->dsp),
                   x->extended_ok ? " +90s" : "     ", x->delivered_pct, (unsigned)x->gaps, (unsigned)x->app_drops,
                   (unsigned)x->overruns, (unsigned)x->xfer_errors, (unsigned)x->short_xfers, (unsigned)x->ring_drops,
                   x->dsp_load * 100.0f, x->seconds);
        }
        return;
    } else if (!strcasecmp(cmd, "tab") && arg) {
        printf("%s\n", ui_show_tab(arg) ? "ok" : "unknown tab");
        return;
    } else if (!strcasecmp(cmd, "shot")) {
        screenshot(arg && !strcasecmp(arg, "top"), 3000000);
        return;
    } else if (!strcasecmp(cmd, "atv")) {
        atv_cmd(arg);
        return;
    } else if (!strcasecmp(cmd, "zoom") && arg) {
        radio_set_zoom(atoi(arg));
    } else if (!strcasecmp(cmd, "mono") && arg) {
        radio_set_mono(!strcasecmp(arg, "on"));
    } else if (!strcasecmp(cmd, "fbcheck")) {
        ui_fb_check(arg ? atoi(arg) : 10);
        return;
    } else if (!strcasecmp(cmd, "fall") && arg) {
        radio_set_waterfall(!strcasecmp(arg, "off") ? RADIO_WF_OFF : !strcasecmp(arg, "small") ? RADIO_WF_SMALL : RADIO_WF_NORMAL);
    } else if (!strcasecmp(cmd, "tap") && arg) { /* a finger on the display: tap x y [x2 y2 [ms]] */
        int v[5] = {atoi(arg), 0, -1, 0, 0};
        for (int i = 1; i < 5 && (arg = strtok(NULL, " \t")) != NULL; i++) {
            v[i] = atoi(arg);
        }
        if (v[2] < 0) {
            ui_remote_touch(v[0], v[1], 100);
        } else {
            ui_remote_drag(v[0], v[1], v[2], v[3], v[4] ? v[4] : 600);
        }
    } else if (!strcasecmp(cmd, "bri") && arg) {
        radio_set_brightness(atoi(arg));
    } else if (!strcasecmp(cmd, "s")) {
        print_status();
        return;
    } else if (!strcasecmp(cmd, "mem")) {
        heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
        mem_blocks();
        printf("DSP task: %u bytes of stack never used\n", (unsigned)radio_dsp_stack_free());
        return;
    } else if (!strcasecmp(cmd, "rmap")) {
        if (arg && !strcasecmp(arg, "ui")) {
            const char *rest = strtok(NULL, ""); /* test the World radio page: see ui_radiomap.c request() */
            ui_radiomap_request(rest ? rest : "");
            printf("ok\n");
            return;
        }
        if (arg && (!strcasecmp(arg, "get") || !strcasecmp(arg, "parse"))) {
            const char *url = strtok(NULL, " \t");
            const char *prio = strtok(NULL, " \t"), *core = strtok(NULL, " \t");
            if (url && prio && core) {
                radiomap_speedtest_task(url, !strcasecmp(arg, "parse"), atoi(prio), atoi(core));
            } else if (url) {
                radiomap_speedtest(url, !strcasecmp(arg, "parse"));
            }
            return;
        }
        if (arg && !strcasecmp(arg, "update")) {
            radiomap_start(true);
        } else if (arg && !strcasecmp(arg, "load")) {
            radiomap_start(false);
        }
        rm_status_t st;
        radiomap_get_status(&st);
        static const char *const names[] = {"idle", "loading", "ready", "error"};
        printf("radiomap: %s, %d stations kept of %d, %d countries, %u kB downloaded%s%s%s (t=%u ms)\n",
               names[st.state & 3], st.count, st.seen, st.countries, (unsigned)st.kbytes,
               st.from_card ? ", from the card" : "", st.error[0] ? ", " : "", st.error,
               (unsigned)esp_log_timestamp());
        return;
    } else if (!strcasecmp(cmd, "idle") && arg) {
        radio_set_idle(!strcasecmp(arg, "on"));
    } else if (!strcasecmp(cmd, "usbreset")) {
        radio_reset_usb_guard();
        printf("USB fault guard cleared - press RESET to retry USB host\n");
        return;
    } else {
        printf("commands: f <MHz> | m wfm|nfm|am|usb|lsb | g <dB>|auto | v <0-100> |\n"
               "          sql <dBFS>|off | step <Hz> | ppm <n> | bias on|off | s | usbreset |\n"
               "          zoom 1|2|4|8|16|32 | fall normal|small|off | mono on|off |\n"
               "          tap <x> <y> [<x2> <y2> [ms]] | fbcheck [n] (panel against drawn picture) |\n"
               "          app listen|adsb|ais|ism|dab|atv | atv help | bri <5-100> | dab <12C> | dabscan | dabls | dabplay <sid> | usb |\n"
               "          sstv [off|mic|radio] | dac [onboard|ext|both|force on|off] | sdr help |\n"
               "          bt help (Bluetooth audio) | out [speaker,dac,bt] | out fallback wait|mute|speaker|dac |\n"
               "          eq help (equaliser for every source) | theme graphite|nord|mocha|tokyo|night|red |\n"
               "          media help (music files, sources) | cd help (Audio CD) | audio help\n");
        return;
    }
    printf("ok\n");
}

/* Keeps ASCII and complete UTF-8 sequences, drops other bytes in place (the USB-UART bridge can deliver a stray
 * 0xFF / 0xF8 while the board resets, which would otherwise spoil the first command). */
static void keep_valid_utf8(char *s)
{
    const uint8_t *r = (const uint8_t *)s;
    char *w = s;
    while (*r) {
        const uint8_t b = *r;
        const int n = b < 0x80 ? 1 : (b & 0xE0) == 0xC0 && b >= 0xC2 ? 2 : (b & 0xF0) == 0xE0 ? 3
                                     : (b & 0xF8) == 0xF0 && b <= 0xF4 ? 4 : 0;
        bool ok = n > 0;
        for (int i = 1; ok && i < n; i++) {
            ok = (r[i] & 0xC0) == 0x80;
        }
        if (!ok) {
            r++;
            continue;
        }
        for (int i = 0; i < n; i++) {
            *w++ = (char)*r++;
        }
    }
    *w = 0;
}

static void console_task(void *arg)
{
    (void)arg;
    char line[256]; /* file paths */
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
                keep_valid_utf8(line);
                if (line[0]) {
                    handle(line);
                }
                len = 0;
            }
        } else if ((c == 8 || c == 127) && len > 0) {
            len--;
        } else if (c >= 32 && c != 127 && len < sizeof(line) - 1) { /* UTF-8 bytes too (file names) */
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
    xTaskCreatePinnedToCore(console_task, "console", 6144, NULL, 3, NULL, 0);
    printf("\nsdr7b console ready - type 'help'\n");
}
