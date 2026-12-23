# How it works

The reasoning behind the hardware is in the [design decisions](adr/). This page
describes what the device does.

> This page describes the firmware as it is now, written for the earlier
> FeatherS3D boards, which were never built. The new boards are drawn but not built, and where it
> disagrees with the [design decisions](adr/), they are right.

## Measurement cycle

The device sleeps for five minutes, wakes, measures and sleeps again:

1. On boot it switches on the sensor supply, which powers every sensor and is
   off during deep sleep.
2. With WiFi still off, it reads temperature, humidity and the battery, then
   the solar monitor, then captures and analyses audio, then takes seven weight
   samples and publishes their median.
3. It turns WiFi on, connects to Home Assistant and publishes the readings,
   along with the charge the wake cost and the time it woke.
4. If the OTA mode helper is on, it stays awake and repeats the cycle every
   `ota_mode_interval`. Otherwise it switches the sensor supply off and sleeps
   until five minutes after it woke, so readings stay on a fixed interval.

## Audio analysis

The `bee_audio` component reads the ICS-43434 microphone over I2S at 8 kHz and
analyses it with ESP-DSP's FFT. What the research says each feature can and
can't tell you is in [What in-hive sound can tell us](research/sound.md).

### Band levels

Each reading averages four 2048-sample FFT frames (about one second of audio,
Welch averaging), giving about 3.9 Hz per bin. Frequency band levels are the
mean power spectral density in the band, in dB relative to full scale (dB re
FS²/Hz). That is independent of `fft_size` and `frames`, so thresholds survive
changes to either. Sound Level is plain dBFS, measured above 60 Hz to exclude
the microphone's DC offset. The microphone reaches full scale at roughly
120 dB SPL, so add 120 to either figure for an approximate sound pressure level.

The queenless bands come from
[Decoding the Behavior of a Queenless Colony Using Sound Signals](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10669568/).

### Hive state

The hive is `humming` when the baseline band (100-200 Hz) is at least
`audio_hum_threshold` above the worker band in two readings in a row, and
`no_colony` once no hum has been heard for `audio_no_colony_after`.

### Modulation spectrum

A separate, longer capture (`audio_modulation_duration`, default 10 s) measures
how fast the buzz rises and falls. Abdollahi et al. (2026) found that this rate
predicts colony strength far better than the average spectrum: weak colonies
modulate below 10 Hz, strong colonies spread up to about 35 Hz, and the 10-25 Hz
range is the most discriminating.

The component takes a 100 ms / 12.5 ms hop STFT of the 150-250 Hz band, giving
an envelope sampled at about 80 Hz, then a Welch FFT over 256-hop segments of
that envelope gives modulation power from 0 to 40 Hz. Modulation Index is the
percentage of 1-40 Hz envelope power that lies in 10-25 Hz, so it is independent
of microphone gain and colony loudness. Modulation Frequency is the strongest
modulation rate.

### Queen piping

Piping is found in the same capture, by its pitch and rhythm. Tooting, from an
emerged virgin queen, is a long note then at least three shorter ones at
360-550 Hz. Quacking, from queens still in their cells, is an even run of at
least six short notes at 275-360 Hz, above the workers' own hum. A note counts when it stands `audio_queen_piping_threshold` above the
surrounding frequencies. The capture only runs when a modulation or queen
sensor is configured, so omitting them shortens each wake.

## Hardware

The two boards are drawn in [`kicad/`](../kicad/), and the [ADRs](adr/) explain the design.
