/*
 * Console commands for Bluetooth audio and the output set ('bt help', 'out help'). Called from console.c with the
 * rest of the line still in strtok's state. Requests are queued to the Bluetooth manager; the answer appears in
 * 'bt' (status) a moment later - scans and connections take seconds.
 */
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_timer.h"
#include "audio_out.h"
#include "audio_route.h"
#include "bt_firmware.h"
#include "bt_manager.h"

static void caps_text(uint8_t c, char *b, size_t cap)
{
    snprintf(b, cap, "%s%s%s%s%s", (c & BT_CAP_LE_AUDIO) ? "LE-Audio " : "",
             (c & BT_CAP_CLASSIC_AUDIO) ? "A2DP " : "", (c & BT_CAP_HID) ? "HID " : "",
             (c & BT_CAP_AUDIO_HINT) ? "audio(no-LE-Audio) " : "",
             !(c & (BT_CAP_LE_AUDIO | BT_CAP_CLASSIC_AUDIO | BT_CAP_HID | BT_CAP_AUDIO_HINT)) ? "unknown " : "");
}

static void print_status(void)
{
    static bt_status_t st;
    bt_manager_get_status(&st);
    printf("Bluetooth %s, mode %s, state %s, auto-reconnect %s, volume %d %%\n", st.enabled ? "on" : "off",
           bt_mode_name(st.mode), bt_state_name(st.state), st.auto_reconnect ? "on" : "off", st.volume);
    printf("  C6 link %s, C6 firmware %s, LE Audio %s, Classic %s%s\n",
           st.transport_up ? "up" : st.transport_init ? "down" : "not started",
           st.c6_version[0] ? st.c6_version : "?", st.le_supported ? "yes" : "no",
           st.classic_supported ? "yes (experimental)" : "no", st.restart_needed ? "  [restart needed]" : "");
    if (st.dev_name[0]) {
        printf("  device: %s [%s] via %s\n", st.dev_name, st.dev_addr, st.transport_name ? st.transport_name : "?");
        char bat[16];
        snprintf(bat, sizeof(bat), st.battery_pct >= 0 ? "%d %%" : "n/a", st.battery_pct);
        printf("  codec %s, %lu Hz, %s, ~%lu kbit/s, %s, battery %s\n", st.codec ? st.codec : "?",
               (unsigned long)st.sample_rate, st.channels == 2 ? "stereo" : "mono", (unsigned long)st.bitrate_kbps,
               st.codec_cfg, bat);
    }
    char outs[48];
    audio_outputs_text(audio_out_get_active_outputs(), outs, sizeof(outs));
    printf("  audio now: %s%s\n", outs, audio_out_fallback_active() ? " (Bluetooth fallback)" : "");
    if (st.msg[0]) {
        printf("  last: %s\n", st.msg);
    }
}

static void print_stats(void)
{
    static bt_status_t st;
    bt_manager_get_status(&st);
    const bt_sink_stats_t *k = &st.sink;
    printf("sink: transport %s, %s, queue %lu/%lu ms (peak %lu), drift %+.1f ppm\n",
           k->transport == BT_SINK_LE_AUDIO ? "LE Audio" : k->transport == BT_SINK_CLASSIC ? "Classic" : "none",
           k->playing ? "playing" : "filling", (unsigned long)k->queue_ms, (unsigned long)k->queue_cap_ms,
           (unsigned long)k->queue_peak_ms, k->drift_ppm);
    printf("  underruns %lu, overruns %lu (producer blocks dropped), stale cuts %lu, frames sent %lu, host refused "
           "%lu, est. latency %lu ms\n",
           (unsigned long)k->underruns, (unsigned long)k->overruns, (unsigned long)k->stale_drops,
           (unsigned long)k->frames_sent, (unsigned long)k->write_fail, (unsigned long)k->est_latency_ms);
    printf("  packets sent %lu, lost %lu (%.3f %%)\n", (unsigned long)st.pkts_sent, (unsigned long)st.pkts_lost,
           st.pkt_loss_pct);
    unsigned u, o;
    audio_out_get_stats(&u, &o);
    printf("  speaker/DAC path: underruns %u, overflows %u\n", u, o);
}

static void print_devices(void)
{
    static bt_device_t d[BT_MAX_DEVICES];
    const int n = bt_manager_get_devices(d, BT_MAX_DEVICES);
    if (n == 0) {
        printf("no devices - 'bt scan' (in LE AUDIO or CLASSIC AUDIO mode)\n");
    }
    for (int i = 0; i < n; i++) {
        char c[64];
        caps_text(d[i].caps, c, sizeof(c));
        printf("%2d %-24s %-18s %-7s %4d dBm  %s%s%s%s\n", i, d[i].name, d[i].addr,
               d[i].transport == BT_MODE_CLASSIC ? "Classic" : "BLE", d[i].rssi, c, d[i].bonded ? " [saved]" : "",
               d[i].connected ? " [connected]" : "", d[i].usable ? "" : " (no audio)");
    }
}

static void print_fw(void)
{
    static bt_status_t st;
    bt_manager_get_status(&st);
    const c6_image_info_t *ii = bt_fw_image_info();
    printf("C6 running: %s (link %s)\n", st.c6_version[0] ? st.c6_version : "unknown",
           st.transport_up ? "up" : "not up - 'bt on' first");
    if (st.probe.done) {
        printf("  HCI: %s, version %u, manufacturer 0x%04X, LMP subversion 0x%04X, LE features %02X%02X%02X%02X%02X%02X%02X%02X\n",
               st.probe.hci_ok ? "ok" : "no answer", st.probe.hci_version, st.probe.manufacturer,
               st.probe.lmp_subversion, st.probe.le_features[7], st.probe.le_features[6], st.probe.le_features[5],
               st.probe.le_features[4], st.probe.le_features[3], st.probe.le_features[2], st.probe.le_features[1],
               st.probe.le_features[0]);
    }
    printf("  LE Audio (CIS central): %s, Classic (Soft-BR): %s\n", st.le_supported ? "yes" : "no",
           st.classic_supported ? "yes" : "no");
    printf("carried experimental image: %s %s, ESP-IDF %s, %lu B, %s\n", ii->present ? ii->project : "none",
           ii->version, ii->idf, (unsigned long)ii->size, ii->hash_ok ? "SHA-256 verified" : (ii->error ? ii->error : "?"));
    if (ii->present) {
        printf("  SHA-256 of the file: ");
        for (int i = 0; i < 32; i++) {
            printf("%02x", ii->sha256[i]);
        }
        printf("\n");
    }
    printf("recovery (verified UART backup of the original C6 flash) confirmed: %s\n",
           bt_fw_recovery_confirmed() ? "yes" : "no - see docs/BLUETOOTH.md");
    if (st.fw_checked) {
        printf("last check: install %s%s\n", st.fw_verdict.install_allowed ? "ALLOWED" : "BLOCKED",
               st.fw_verdict.already_running ? " (the C6 already runs this version)" : "");
        for (int i = 0; i < st.fw_verdict.nblockers; i++) {
            printf("  - %s\n", st.fw_verdict.blockers[i]);
        }
    }
    if (st.fw_progress >= 0) {
        printf("install progress %d %%\n", st.fw_progress);
    }
}

static void fw_cmd(char *sub)
{
    char *a2 = strtok(NULL, " \t");
    if (!sub || !strcasecmp(sub, "info")) {
        print_fw();
    } else if (!strcasecmp(sub, "check")) {
        bt_manager_fw_check();
        printf("checking - 'bt firmware info' in a moment\n");
    } else if (!strcasecmp(sub, "install")) {
        if (!a2 || strcmp(a2, "INSTALL") != 0) {
            printf("This installs EXPERIMENTAL firmware on the ESP32-C6 (Wi-Fi/Bluetooth co-processor) over SDIO.\n"
                   "It runs on trial and rolls back by itself if it fails; if it breaks SDIO, only the UART on the\n"
                   "H4 socket can repair it. Allowed only after 'bt firmware check' passes, which needs a confirmed\n"
                   "UART backup of the original C6 flash. To go ahead type:  bt firmware install INSTALL\n");
            return;
        }
        bt_manager_fw_install(a2);
        printf("install requested - watch 'bt firmware info'\n");
    } else if (!strcasecmp(sub, "recovery-confirm")) {
        if (!a2 || strcmp(a2, "I-HAVE-A-VERIFIED-BACKUP") != 0) {
            printf("Confirm only after you read the full 4 MB C6 flash over the H4 UART with esptool and verified it\n"
                   "(docs/BLUETOOTH.md, 'C6 backup'). Then type:  bt firmware recovery-confirm I-HAVE-A-VERIFIED-BACKUP\n");
            return;
        }
        bt_fw_set_recovery_confirmed(true);
        printf("recovery confirmation stored\n");
    } else if (!strcasecmp(sub, "recovery-clear")) {
        bt_fw_set_recovery_confirmed(false);
        printf("recovery confirmation cleared\n");
    } else if (!strcasecmp(sub, "restore")) {
        printf("The original C6 firmware cannot be restored over SDIO: the P4 does not have it, and the\n"
               "experimental image's automatic rollback (fw_guard) covers only its trial (first 600 s).\n"
               "Restore it from your backup over the H4 UART (docs/BLUETOOTH.md, 'Restore'):\n"
               "  1. H4: GND, U0RXD, U0TXD to a 3.3 V USB-UART adapter; IO9 to GND\n"
               "  2. 'bt c6 reset' here (Bluetooth must have been off since boot)\n"
               "  3. esptool --chip esp32c6 -p <PORT> -b 460800 --before no_reset write_flash 0 c6_backup.bin\n"
               "  4. release IO9, 'bt c6 reset'\n");
    } else {
        printf("bt firmware info | check | install INSTALL | recovery-confirm <phrase> | recovery-clear | restore\n");
    }
}

static void help(void)
{
    printf("bt on|off | bt (status) | bt scan [stop] | bt devices | bt connect <n> [force] | bt disconnect |\n"
           "bt connect-addr AA:BB:CC:DD:EE:FF [force]   (Classic device by address, when the scan misses it)\n"
           "bt forget <n>|all | bt reconnect on|off|now | bt mode standard|le-audio|classic [force] |\n"
           "bt volume <0-100> | bt stats | bt diag | bt firmware info|check|install|restore|recovery-confirm |\n"
           "bt c6 reset   (UART recovery helper: C6 EN pulse; only while the C6 link was never started)\n"
           "out [speaker,dac,bt] | out fallback wait|mute|speaker|dac\n");
}

void console_bt_cmd(char *arg)
{
    char *a2 = arg ? strtok(NULL, " \t") : NULL;
    char *a3 = a2 ? strtok(NULL, " \t") : NULL;
    if (!arg || !strcasecmp(arg, "status")) {
        print_status();
    } else if (!strcasecmp(arg, "help")) {
        help();
    } else if (!strcasecmp(arg, "on") || !strcasecmp(arg, "off")) {
        bt_manager_set_enabled(!strcasecmp(arg, "on"));
        printf("Bluetooth %s requested\n", arg);
    } else if (!strcasecmp(arg, "scan")) {
        if (a2 && !strcasecmp(a2, "stop")) {
            printf("a running scan ends by itself (LE 6 s, Classic 6.5 s); nothing else is queued\n");
        } else {
            printf(bt_manager_scan() ? "scanning - 'bt devices' when done\n" : "busy, try again\n");
        }
    } else if (!strcasecmp(arg, "devices")) {
        print_devices();
    } else if (!strcasecmp(arg, "connect") && a2) {
        bt_manager_connect(atoi(a2), a3 && !strcasecmp(a3, "force"));
        printf("connecting - 'bt' for the result\n");
    } else if (!strcasecmp(arg, "connect-addr") && a2) {
        printf(bt_manager_connect_addr(a2, a3 && !strcasecmp(a3, "force"))
                   ? "paging %s - put the device in pairing mode; 'bt' for the result\n"
                   : "not started - 'bt' says why\n",
               a2);
    } else if (!strcasecmp(arg, "disconnect")) {
        bt_manager_disconnect();
    } else if (!strcasecmp(arg, "forget") && a2) {
        bt_manager_forget(!strcasecmp(a2, "all") ? -1 : atoi(a2));
    } else if (!strcasecmp(arg, "reconnect") && a2) {
        if (!strcasecmp(a2, "now")) {
            bt_manager_reconnect_now();
        } else {
            bt_manager_set_auto_reconnect(!strcasecmp(a2, "on"));
        }
    } else if (!strcasecmp(arg, "mode") && a2) {
        const bt_mode_t m = !strcasecmp(a2, "standard") ? BT_MODE_STANDARD
                            : (!strcasecmp(a2, "le-audio") || !strcasecmp(a2, "le")) ? BT_MODE_LE_AUDIO
                            : !strcasecmp(a2, "classic") ? BT_MODE_CLASSIC
                                                         : BT_MODE_COUNT;
        if (m == BT_MODE_COUNT) {
            printf("bt mode standard|le-audio|classic [force]\n");
            return;
        }
        bt_manager_set_mode(m, a3 && !strcasecmp(a3, "force"));
    } else if (!strcasecmp(arg, "volume") && a2) {
        bt_manager_set_volume(atoi(a2));
    } else if (!strcasecmp(arg, "stats")) {
        print_stats();
    } else if (!strcasecmp(arg, "diag")) {
        print_status();
        print_stats();
        bt_manager_print_diag();
    } else if (!strcasecmp(arg, "firmware") || !strcasecmp(arg, "fw")) {
        fw_cmd(a2);
    } else if (!strcasecmp(arg, "c6") && a2 && !strcasecmp(a2, "reset")) {
        const esp_err_t err = bt_fw_c6_reset();
        printf(err == ESP_OK ? "C6 EN pulsed\n"
                             : "refused: the C6 link was started this boot (it owns EN) - restart with Bluetooth off\n");
    } else {
        help();
    }
}

void console_out_cmd(char *arg)
{
    if (arg && !strcasecmp(arg, "fallback")) {
        char *a2 = strtok(NULL, " \t");
        static const char *n[] = {"wait", "mute", "speaker", "dac"};
        for (int i = 0; a2 && i < AUDIO_FB_COUNT; i++) {
            if (!strcasecmp(a2, n[i])) {
                audio_out_set_fallback((audio_fallback_t)i);
            }
        }
    } else if (arg && strcasecmp(arg, "help") != 0) {
        uint8_t m = 0;
        for (char *p = strtok(arg, ",+"); p; p = strtok(NULL, ",+")) {
            m |= !strcasecmp(p, "speaker") ? AUDIO_OUT_SPEAKER
                 : !strcasecmp(p, "dac")   ? AUDIO_OUT_DAC
                 : !strcasecmp(p, "bt")    ? AUDIO_OUT_BT
                 : !strcasecmp(p, "all")   ? AUDIO_OUT_ALL
                                           : 0;
        }
        if (m) {
            audio_out_set_outputs(m);
        }
    }
    char sel[48], act[48];
    audio_outputs_text(audio_out_get_outputs(), sel, sizeof(sel));
    audio_outputs_text(audio_out_get_active_outputs(), act, sizeof(act));
    printf("outputs chosen: %s | playing: %s%s | fallback: %s | PCM5102A %s\n", sel, act,
           audio_out_fallback_active() ? " (fallback)" : "", audio_fallback_name(audio_out_get_fallback()),
           audio_out_ext_detected() ? "detected" : audio_out_get_ext_force() ? "forced" : "not detected");
}

/* ------------------------------------------------------------------ audio DSP: 'eq' */

static void eq_print(void)
{
    aeq_settings_t s;
    audio_out_eq_get(&s);
    printf("EQ %s, preset %s, preamp %s %+.1f dB, limiter %s (limited blocks %lu)\n", s.enabled ? "on" : "off",
           s.preset >= 0 && s.preset < aeq_preset_count ? aeq_presets[s.preset].name : "custom",
           s.auto_preamp ? "auto" : "manual", aeq_preamp_db(&s, 48000), s.limiter ? "on" : "off",
           (unsigned long)audio_out_eq_limiter_events());
    printf("  band:");
    for (int b = 0; b < AEQ_BANDS; b++) {
        const float f = aeq_band_hz[b];
        if (f < 1000) {
            printf(" %5.0f", f);
        } else {
            printf(" %4.0fk", f / 1000);
        }
    }
    printf(" Hz\n  dB:  ");
    for (int b = 0; b < AEQ_BANDS; b++) {
        printf(" %+5.1f", s.gain_db[b]);
    }
    printf("\n");
}

void console_eq_cmd(char *arg)
{
    aeq_settings_t s;
    audio_out_eq_get(&s);
    char *a2 = arg ? strtok(NULL, " \t") : NULL;
    char *a3 = a2 ? strtok(NULL, " \t") : NULL;
    bool changed = false;
    if (!arg) {
        eq_print();
        return;
    }
    if (!strcasecmp(arg, "on") || !strcasecmp(arg, "off")) {
        s.enabled = !strcasecmp(arg, "on");
        changed = true;
    } else if (!strcasecmp(arg, "presets")) {
        for (int i = 0; i < aeq_preset_count; i++) {
            printf("%2d %s\n", i, aeq_presets[i].name);
        }
        return;
    } else if (!strcasecmp(arg, "preset") && a2) {
        aeq_apply_preset(&s, atoi(a2));
        s.enabled = true;
        changed = true;
    } else if (!strcasecmp(arg, "band") && a2 && a3) {
        const int b = atoi(a2);
        if (b >= 0 && b < AEQ_BANDS) {
            const float g = (float)atof(a3);
            s.gain_db[b] = g > AEQ_GAIN_MAX ? AEQ_GAIN_MAX : g < -AEQ_GAIN_MAX ? -AEQ_GAIN_MAX : g;
            s.preset = -1;
            s.enabled = true;
            changed = true;
        }
    } else if (!strcasecmp(arg, "preamp") && a2) {
        s.auto_preamp = !strcasecmp(a2, "auto");
        if (!s.auto_preamp) {
            s.preamp_db = (float)atof(a2);
        }
        changed = true;
    } else if (!strcasecmp(arg, "limiter") && a2) {
        s.limiter = !strcasecmp(a2, "on");
        changed = true;
    } else if (!strcasecmp(arg, "bench")) {
        /* cost of the current settings: 1 s of 48 kHz stereo through a private instance, on this task */
        static aeq_t b;
        static float x[2 * 128];
        aeq_init(&b, 48000);
        aeq_settings_t t = s;
        t.enabled = true;
        aeq_set(&b, &t);
        for (int i = 0; i < 256; i++) {
            x[i] = 0.3f * sinf(i * 0.21f);
        }
        /* above the other tasks of this core for the measurement, so that the time is the EQ's own */
        const UBaseType_t prio = uxTaskPriorityGet(NULL);
        vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);
        const int64_t t0 = esp_timer_get_time();
        for (int blk = 0; blk < 375; blk++) { /* 375 x 128 = 48000 frames */
            aeq_process(&b, x, 128);
        }
        const int64_t us = esp_timer_get_time() - t0;
        vTaskPrioritySet(NULL, prio);
        printf("EQ bench: 1 s of stereo audio in %lld us = %.2f %% of a core (stereo), mono sources about half\n",
               (long long)us, us / 10000.0);
        return;
    } else if (!strcasecmp(arg, "reset")) {
        const bool on = s.enabled;
        aeq_default(&s);
        s.enabled = on;
        changed = true;
    } else {
        printf("eq | eq on|off | eq presets | eq preset <n> | eq band <0-9> <dB> | eq preamp auto|<dB> |\n"
               "eq limiter on|off | eq reset | eq bench      (bands: 31 62 125 250 500 1k 2k 4k 8k 16k Hz, +-12 dB)\n");
        return;
    }
    if (changed) {
        audio_out_eq_set(&s, true);
    }
    eq_print();
}
