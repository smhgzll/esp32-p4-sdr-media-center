# Analog TV receiver (TV tab)

The TV tab receives analog terrestrial television with the RTL-SDR and shows
the picture on the 7" screen. It works without a PC. It is monochrome: the
RTL-SDR's bandwidth is too narrow for colour (see [Colour](#colour)).

This file covers how it works, how it was tested, and what its limits are.
User instructions are in the main [README](../../README.md#tv).

## What it can and cannot do

| | |
| --- | --- |
| Standards | PAL B/G (main target), PAL I, PAL D/K, SECAM D/K and NTSC M as monochrome, and SECAM L (positive modulation). NBTV and a custom timing are experimental and untested. |
| Picture | Up to 288 lines per field, 576 per frame (woven), at 25 frames / 50 fields per second. Horizontal detail is about **125 samples per line at 2.4 MS/s**. Anything above that is interpolation. |
| Sound | AUDIO mode retunes to the sound carrier (FM; AM for SECAM L). **Picture and sound are not received at the same time**: they are 5.5–6.5 MHz apart, and one RTL-SDR captures at most 3.2 MHz. |
| Channels | European (CCIR) E2–E12 and 21–69, OIRT R1–R12, North American 2–69, manual frequency, fine tuning. Scanning is signal-based. Results and names are stored. |
| Not done | Colour, simultaneous sound, teletext/VBI data, composite-video and MJPEG recording. |

## Signal chain

```
RTL-SDR (CU8 IQ, 2.4 MS/s, picture carrier 300 kHz below the tuner centre)
  |  USB task -> PSRAM block pool -> DSP task (core 1)
  v
atv_process()  per sample
  DC removal (mean of 8192 samples)
  AM demodulation:  envelope |z|          (default)
                    or coherent Re(z e^-jphi), NCO locked to the sync tips
  polarity: negative AM -> as is, positive AM -> (peak - envelope)
  ring buffer (4 lines)
  3-tap boxcar -> sync slicer (hysteresis, fractional edge times)
        |
        v
atv_sync  (per pulse / per line)
  pulse width -> line sync / equalising / broad / noise
  line PLL (2nd order) on leading edges, +-1.5 us window, flywheel
  vertical sync: 2 broad pulses half a line apart, or the half-line
                 sync-level integrator once the line PLL is locked
  field parity from the phase of the vertical sync against the line grid
        |
        v
on_line()  per line
  sync tip and back porch levels -> adaptive slicer, black/white reference
  resample the active 52 us into N pixels (linear interpolation,
  clock-drift corrected), optional noise reduction
  row = half-line index - offset  (interlace falls out of the timing)
        |
on_field() per field
  carrier frequency (AFC), publish the frame (triple buffer) -> UI
```

### Demodulation

PAL B/G uses negative AM with a vestigial lower sideband. The sync tip is the
strongest carrier (100%), blanking is about 75% and peak white about 10%.

- **Envelope** `sqrt(I² + Q²)` does not care where the carrier sits inside the
  captured band. It costs one square root per sample. It is the default.
- **Coherent** demodulation mixes the carrier to 0 Hz with an NCO and takes
  the real part.
  - The NCO is phase-locked once per line, using the average phase of the
    samples during the sync tip. The carrier is unmodulated there, which is
    the same idea SDRangel uses.
  - Its frequency is first set from the AFC measurement.
  - In theory it avoids the quadrature distortion of envelope detection on
    the single-sideband part of the signal. With the bandwidth the RTL-SDR
    leaves, the host tests showed no measurable difference (table below), so
    it stays an option.

### Levels and synchronisation

- **Before line lock:** the slicing level is 87.5% of the tracked peak (the
  sync tip), halfway between tip and blanking for negative modulation. The
  peak tracker takes the maximum of a running mean over 0.6 sync widths, so
  noise spikes do not raise it.
- **After lock:** sync tip and back porch are measured on every line and
  filtered over about 30 lines. The slicer sits halfway between them
  (adjustable 20–80%). This follows fading and gain changes.
- **White** is computed from the sync amplitude with the composite
  video/sync ratio (700/300 mV, or 100/40 IRE for NTSC). A linear modulator
  keeps this ratio, so contrast does not depend on picture content.
- **Edge times:** taken from the threshold crossing with linear
  interpolation, giving sub-sample accuracy.
- **Line PLL:** acquires after six syncs one line apart. When locked, only
  pulses within ±1.5 µs of the prediction steer it, which ignores the
  half-line equalising and broad pulses and most noise. Missing lines are
  placed at the prediction (flywheel). Lock is dropped when fewer than 12 of
  the last 32 lines matched.
- **Vertical sync:** two consecutive half-lines that are mostly at sync
  level, or two broad pulses half a line apart. Field 1 starts at a line
  start and field 2 half a line later. This phase gives the field parity
  and the row of every line, so interlace needs no line counting.
- **Missing vertical sync:** the field is ended five lines late (vertical
  flywheel).
- **Carrier frequency:** the angle of `sum z[n]·conj(z[n-1])` over all
  sync-tip samples of a field. AFC retunes when it is more than 8 kHz off.

## Interference canceller

A steady carrier inside the TV channel (a wireless microphone, a spurious
transmitter) beats with the picture carrier: diagonal stripes, and when it is
strong the sync slicer and the carrier measurement go wrong too. The canceller
removes such tones from the IQ before demodulation.

- **Per tone:** an oscillator at the tone's frequency; the tone's complex
  amplitude is the average of `x·e^(-jωt)` over a 256-sample chunk, smoothed
  over chunks, and subtracted sample by sample. The rotation of the chunk
  averages is the frequency error, so it follows drift (pull-in about
  ±4.7 kHz). Integer arithmetic, two table look-ups per sample and tone.
- **The average uses every d-th sample (d = 3…8), picked per tone.** Sampling
  folds everything at multiples of fs/d onto the tone, and the picture carrier
  is far stronger than any tone. d is chosen so that the carrier folds at least
  ~60 kHz away. With a fixed 1/8, a tone 583 kHz above the carrier saw it at
  17 kHz, and the estimate was off by hundreds of Hz.
- **Two slots.** The firmware finds the most prominent tones in the spectrum
  (at least 20 dB above their surroundings, confirmed on two checks a second
  apart). The first slot always goes to the strongest tone. A second slot runs
  only while the decoder has CPU to spare (below 72 %), and is dropped above
  92 %.
- **Tracking.** An AFC step moves every active canceller with the tuner (the
  interferer stays put in RF). A canceller is switched off only when neither
  the spectrum nor its own amplitude estimate (above −32 dB vs. the sync tip)
  still shows the tone.
- Only the DC spike (±1 FFT bin) is excluded from the search. An earlier
  version also skipped ±30 kHz around the tuner centre as "dongle spurs". On
  UHF 48 that hid the real interferer whenever the AFC put it near the centre.

## Sample rate and carrier position

Envelope detection at sample rate `fs` gives a real video signal sampled at
`fs`, so video detail is limited to `fs/2` (1.2 MHz at 2.4 MS/s). Detail
above that aliases. The picture carrier sits **300 kHz below the tuner
centre** by default:
- the upper sideband (the full one) gets most of the band;
- the vestigial sideband (0.75 MHz) still fits below the carrier;
- the tuner's DC spike sits away from the carrier and is removed.

Multiburst response from the host tests: 2.4 MS/s, envelope, RTL2832 filter
modelled at ±1.1 MHz. Coherent mode measured the same.

| Carrier vs. tuner | 0.5 MHz | 1.0 MHz | 1.5 MHz | Note |
| --- | --- | --- | --- | --- |
| −600 kHz | −2.9 dB | −7.4 dB | −7.0 dB* | *aliased: above fs/2 |
| −300 kHz (default) | −0.6 dB | −7.6 dB | filtered | |
| −150 kHz | −0.7 dB | −6.5 dB | filtered | |
| 0 (carrier on the DC spike) | −0.6 dB | −3.9 dB | filtered | needs DC removal off |
| +300 kHz | −0.6 dB | −13.1 dB | filtered | upper sideband cut |

About −6 dB above 0.75 MHz is expected. Only one sideband is left there, as
in any VSB receiver without a Nyquist filter. Higher sample rates
(2.56–3.2 MS/s) raise the limit proportionally if the USB link keeps up (see
the hardware results).

## Colour

PAL chrominance sits 4.43 MHz above the picture carrier (NTSC: 3.58 MHz).
The RTL-SDR captures at most about 3.2 MHz in total, and the RTL2832's
anti-alias filter limits usable bandwidth to roughly ±1.1 MHz at 2.4 MS/s.
The colour subcarrier and burst are never captured with the picture carrier.

Options considered:
1. **Tune to the chroma:** capture the chroma sidebands alone. This loses
   the picture carrier and sync, and with them the burst-to-line phase
   relation.
2. **A second RTL-SDR on the chroma, sharing a clock:** possible in theory.
   The driver can run several dongles. It needs coherent clocks (a modified
   dongle) and sample-accurate alignment.
3. **A wider SDR (≥ 10 MS/s):** the decoder's structure carries over.
   Envelope or coherent demodulation at a higher rate, then a PAL colour
   decoder (burst PLL, U/V demodulation with the PAL switch, delay-line
   averaging). That would run between `on_line()` and the frame buffer.

Nothing in the firmware fakes colour.

## Tests

`tests/host/` builds on a PC; all commands are at the top of each file.

| Input | Source | What it checks |
| --- | --- | --- |
| Synthetic | `atv_sim.c` | Generator written from BT.470: equalising and broad pulses, interlace, VSB filter, FM sound, test patterns. The RTL-SDR model adds the tuning offset, the RTL2832 filter, rational resampling, noise, DC offset, IQ imbalance, fading, echo and 8-bit quantisation. |
| Independent | HackTV (GPL-3.0, built locally, not in this repository) | PAL B/G test card at 16 MS/s with colour, NICAM and FM sound, through the same RTL model. Used to check against timing mistakes the decoder and the generator might share. |
| Real | `atv_dump.py` / `atv record` | Raw IQ from the board, decoded with `atv_tool decode`. |

### Host results (`test_atv`, 181 checks with the HackTV file, all pass)

Synthetic PAL B/G, 2.4 MS/s, carrier −300 kHz:

| Case | Result |
| --- | --- |
| Clean, 40 dB | H lock after 3 ms, V lock after 41 ms; line error < 5 ppm; carrier −299.8 kHz (true −300); grey bars within 1/255 |
| Line order / field parity | 100% of rows match the line-ID pattern; 0% when shifted by one row |
| Carrier −450…+300 kHz | locks everywhere; bars error ≤ 1/255 |
| Noise (CNR in 2.4 MHz) | full lock down to 10 dB CNR (video SNR ≈ 11 dB); no lock at 8 dB |
| Clock error ±150 ppm | locks; measured line error within 10 ppm of the applied error |
| DC + IQ imbalance (1 dB, 3°), 6 dB fading, −12 dB echo at 1.2 µs | lock kept; bars error 3, 2 and 9 /255 |
| Steady tone −7 dB, 326 kHz above the carrier | no lock without the canceller; with it full lock, bars error 1.6/255, tone tracked within 60 Hz, carrier −299.9 kHz |
| Two tones, −8 dB at +326 kHz and −15 dB at +583 kHz | bars error 48 (none) → 15 (one canceller) → 1.9/255 (two); both tracked within 50 Hz, levels −8.0 / −15.1 dB |
| Random block sizes (2–40000 bytes) | output identical, bit for bit |
| Drawing switched on and off at random block boundaries (zero-copy field buffers) | every field marked as drawn is complete: 0 rows of an older picture (the old per-block switching left up to 160 stale rows in 21 of 26 fields) |
| 2 ms gap, 150 ms signal loss | re-lock within 50 ms |
| Noise, CW, FM broadcast, OFDM (DVB-T-like), DAB-like with nulls | never detected (confidence 0) |
| NTSC M | lock, 262.5 lines per field, line order correct |
| NTSC input to the PAL decoder | no vertical lock (rejected) |
| SECAM L (positive modulation) | lock, bars error 7/255 |
| 1.92 / 2.048 / 2.56 / 2.88 / 3.2 MS/s | lock, bars error ≤ 2/255 |
| **HackTV PAL B/G test card** | full lock, no parity errors; bar luma 253 170 134 112 79 58 22 2 vs. BT.601 75% bars: rms error 1/255 |

The decoder runs about 30× faster than real time on a desktop PC. Board
figures are in the hardware section.

## Hardware results

Waveshare ESP32-P4-WIFI6-Touch-LCD-7B (P4 rev v3.2, 400 MHz) with an RTL-SDR
Blog V3 and a rooftop UHF antenna, measured 2026-11-27. PAL B/G, 2.4 MS/s,
carrier −300 kHz, 192 px per line, FIELD display, sharpness 2, NR 0.

**Reception**

| Channel | Result |
| --- | --- |
| UHF 48, 687.25 MHz | Full lock. 60 s: 939 282 of 939 888 lines matched (99.94 %), 3005 of 3017 fields on a real vertical sync, 0 decoder resets, 0 dropped frames, 25 fps decoded. Picture carrier at 687.274–687.287 MHz (+24…+37 kHz; the AFC follows). SNR 25 dB with the canceller. |
| UHF 23, 487.25 MHz | H and V lock, confidence 87, SNR 11 dB. |
| UHF 34 / 35 | Found by a scan earlier (confidence 85 / 100). During these tests no line structure at all: envelope autocorrelation at 64 µs 0.01 (UHF 48: 0.57–0.84). These transmitters do not always carry a picture. |

**Interference on UHF 48.** Two carriers inside the channel. 687.601 MHz is
8–11 dB below the picture carrier and stayed within 1 kHz in five recordings
with four different tuner settings, so it is a real transmitter, not a dongle
spur. A weaker one wanders between 687.76 and 687.86 MHz (16–17 dB below).
Replaying a recording (`atv_tool decode … --notch/--notch2`): SNR 15.6 dB
without canceller, 20.2 dB with one, 21.4 dB with two. On the board the second
canceller stays off because the decoder is above 72 % CPU.

**CPU (core 1).** `atv bench`, generated PAL picture: 139 cycles per sample
with drawing, 102 without, which is 83 % / 61 % of a core at 2.4 MS/s. Live on
UHF 48 with one canceller: decoder 75 %; above 88 % only every other frame is
drawn (12–13 of 25 frames shown). USB: 0 overruns and 0 dropped blocks at
2.4 MS/s once the driver's USB task was pinned to core 0.

**Sample rates** (`sdr benchmark`; raw IQ for 5 s, then the TV decoder on a
generated picture with drawing and the canceller on for 6 s, see the main
README):

| MS/s | Raw IQ | With the decoder | DSP load |
| --- | --- | --- | --- |
| 0.96 – 2.048 | stable | stable (1.536 / 1.92 / 2.048) | 61 / 69 / 74 % |
| 2.4 | stable | marginal | 94 % |
| 2.56 – 2.88 | stable | unstable: DSP overload, blocks dropped | 92–97 % |
| 3.0 | **unstable: only 80.0 % of the samples arrive**, with no gap or overrun reported | – | – |
| 3.2 | stable | unstable: DSP overload | 95 % |

The USB link carries 3.2 MS/s, but the decoder does not keep up above
2.4 MS/s, so more horizontal detail is not available on this board. At
3.0 MS/s the RTL2832U itself drops samples without telling: only counting
samples against the programmed rate shows it.

**Bugs found on the board and fixed:**
- **Older pictures shown again.** Drawing was switched per USB block, so
  fields were half drawn, and fields that were not drawn at all were still
  published with an old picture in the buffer. Frames seemed to jump back and
  forth. Now drawing is decided at field starts and only drawn fields are
  shown (host test "render gating").
- **AFC steps reset the decoder.** Every few seconds the picture
  re-synchronised. Small tuner steps now keep the lock and the cancellers.
- **The AFC stepped back and forth.** One field's carrier estimate can be
  ~10 kHz off. Two measurements in a row must now agree.

## Debugging on the board

- `atv stats` prints locks, line and field timing, carrier, levels, SNR,
  pulse counts, fps and dropped frames. `atv debug on` prints this once a
  second.
- `atv scan uhf`, `atv list` and `atv ch 32` let you check a channel by hand.
  `atv sync 40` and `atv pll slow` help with weak signals.
- `python3 tests/host/atv_dump.py /dev/ttyACM0 cap.cu8 250` transfers 250 ms
  of raw IQ at 3 Mbit/s. Then run
  `./atv_tool decode cap.cu8 --rate <rate> --offset <offset> --out f`, which
  writes PGM frames. The `.txt` file next to the capture holds the rate and
  offset.
- With a microSD card, `atv record 500`, `atv snapshot` and `atv export`
  write to `ATV/`.

## References and licences

Studied for algorithms; **no code was copied**. The decoder is original code
under this project's AGPL-3.0.

| Project | Licence | Used for |
| --- | --- | --- |
| [SDRangel ATV demodulator](https://github.com/f4exb/sdrangel/tree/master/plugins/channelrx/demodatv) (F4EXB) | GPL-3.0-or-later | Ideas: carrier recovery from sync tips, fractional sync timing carried into resampling, half-line sync-level integration for field detection |
| [TVSharper](https://github.com/linuxuser2064/TVSharper) | no licence file (decompiled TVSharp) | Practical RTL-SDR settings (about 2.4 MS/s, peak-relative slicing). No code used. |
| [RTL-TV](https://github.com/SarahRoseLives/rtltv) | no licence file | NTSC with RTL-SDR, as a cross-check. No code used. |
| [atv-tools](https://github.com/rukhov/atv-tools) | decoder is binary-only | Nothing usable |
| [atv-receiver-analog](https://github.com/pe1itr/atv-receiver-analog) (PE1ITR) | no top-level licence | FM-ATV, so only the video ideas apply (back-porch clamp, half-line parity test). No code used. |
| [HackTV](https://codeberg.org/fsphil/hacktv) (fsphil) | GPL-3.0-or-later | Independent test signal generator, built locally for tests only. Not distributed. |
| ITU-R BT.470-6 / BT.1700 | — | Timing and RF parameters |
