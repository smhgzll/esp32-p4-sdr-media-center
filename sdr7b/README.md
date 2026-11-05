# sdr7b firmware: developer notes

User documentation (features, flashing, wiring) is in the [main README](../README.md).
This file is for people who want to change the code.

## Source layout (`main/`)

| File | Role |
| --- | --- |
| `app_main.c` | start-up: NVS, display (BSP), audio, radio, SSTV, UI, console |
| `radio.c` | owns the esp_rtl_sdr driver: start/retune/gain, IQ block pool, DSP task, apps (listen / ADS-B / AIS / ISM / DAB), DAB scan, settings in NVS |
| `dsp.c`, `dsp_util.c` | NCO, decimating FIRs, WFM (+ stereo PLL), NFM, AM, SSB, spectrum FFT |
| `audio_out.c` | stereo ring buffer, ES8311 speaker, optional PCM5102A on a second I2S, output routing |
| `ui.c` | LVGL 9 user interface (all tabs) |
| `console.c` | serial commands |
| `rds.c`, `aprs.c`, `pocsag.c`, `acars.c` | decoders on the radio audio / FM multiplex |
| `adsb.c`, `ais.c`, `ism.c` | decoders that take over the tuner |
| `dab_ofdm.c`, `dab_fic.c`, `dab_msc.c`, `dab_viterbi.c`, `dab_rx.c` | DAB physical layer, FIC (ensemble, services, PTy, time) |
| `dabplus.c`, `dab_player.c` | DAB+ superframes, RS, PAD/DLS; FAAD2 decoding to 48 kHz stereo |
| `dab_mot.c`, `dab_sls.c` | MOT slideshow reassembly; JPEG (hardware decoder) / PNG decoding |
| `sstv.c`, `sstv_rx.c` | SSTV decoder; microphone / radio input and microSD saving |
| `usb_info.c` | read-only USB descriptor inventory (second USB host client) |
| `msglog.c` | message log shown on the MESSAGES tab |

## Tasks and memory

- **Core 0:** the USB driver, LVGL, audio and the AAC, slideshow and SSTV tasks.
- **Core 1:** the DSP task, which runs the active receiver.
- **Internal RAM is tight.** Large buffers live in PSRAM: `dsp_alloc()` puts anything over
  2 KB there.
- **USB:** bulk buffers are in PSRAM (`CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM`).
- **JPEG engine:** the hardware JPEG engine is created at boot, while internal DMA memory is
  still free.

## Build variants

- `sdkconfig.defaults` builds for ESP32-P4 silicon rev v3.x.
- For rev v1.x, add `sdkconfig.defaults.rev1` and build into `build-rev1/`. `flash.sh`
  picks the right one by itself.
- After changing `sdkconfig.defaults`, delete `sdkconfig` and `build-rev1/sdkconfig` so the
  new defaults take effect.

## Host tests

The decoders are plain C and are tested on a PC with stubs in `tests/host/stubs`.
Each test file has its build command at the top. For example:

```bash
cd tests/host
cc -O2 -I stubs -I ../../main test_dsp.c ../../main/dsp.c ../../main/dsp_util.c -lm -o test_dsp && ./test_dsp
cc -O2 -I stubs -I ../../main test_sstv.c ../../main/sstv.c ../../main/dsp_util.c -lm -o test_sstv && ./test_sstv
```

Tests: `test_dsp` (all demodulators, FM stereo), `test_rds`, `test_aprs`, `test_pocsag`,
`test_acars`, `test_adsb`, `test_ais`, `test_ism`, `test_dabplus`, `test_dab_mot`,
`test_sstv`. `test_dab_rx` needs a DAB IQ recording (CU8, 2.048 MS/s).
