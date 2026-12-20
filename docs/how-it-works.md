# How it works

The reasoning behind the hardware is in the [design decisions](adr/). This page
describes what the device does.

## Measurement cycle

The device sleeps for five minutes, wakes, measures and sleeps again:

1. On boot it switches on the sensor rail, the FeatherS3D's LDO2, which powers
   every sensor and is off during deep sleep.
2. With WiFi still off, it reads temperature, humidity and the battery, then
   the solar monitor, then captures and analyses audio, then takes seven weight
   samples and publishes their median.
3. It turns WiFi on, connects to Home Assistant and publishes the readings,
   along with the charge the wake cost and the time it woke.
4. If the OTA mode helper is on, it stays awake and repeats the cycle every
   `ota_mode_interval`. Otherwise it switches the sensor rail off and sleeps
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

## Power

A BQ24210 charger charges a single-cell LiPo from a 6 V panel, holding the
panel at 5.0 V. One INA226 measures the panel and a second measures the battery
current into the FeatherS3D, whose MAX17048 fuel gauge reports the battery's
state of charge. [ADR 0003](adr/0003-power-architecture.md) has the details, why
each part was chosen and how the battery and panel were sized.

### Solar

On the stripboard build, a 1 W panel in direct sun delivered 113-121 mA
(0.54-0.58 W), so about an hour and a half of direct sun covers a day's use.
Shaded and badly angled, the same panel gave 5-50 mW and the battery lost
ground. Move the panel before buying a bigger one. For more margin, use a
bigger 6 V panel or add panels in parallel; series gains nothing.

### Consumption

| State | Current Draw | Duration |
|-------|--------------|----------|
| Deep sleep | ~10 µA (ESP32 only, sensor rail off) | Rest of the 5 minute cycle |
| Active | ~150 mA | ~15 seconds (~1.5 s audio, ~10 s modulation, ~1 s weight, WiFi connect) |
| **Average** | **~7.5 mA (180 mAh a day)** | - |

The average was measured on the stripboard build from 21 November to
20 December 2026. With no sun at all a full
2000 mAh battery lasts about 8 days ([sizing](adr/0003-power-architecture.md#sizing)).
The Wake Charge sensor measures the cost of each wake directly on the PCB build.

## Wiring summary

| Signal | GPIO |
|--------|------|
| I2C SDA, SCL | GPIO8, GPIO9 |
| I2S WS, SCK, SD | GPIO1, GPIO3, GPIO7 |
| Charger CHG, PG | GPIO5, GPIO6 |
| Sensor rail (LDO2) | GPIO39 |

| I2C address | Device |
|-------------|--------|
| 0x2A | NAU7802 (load cell ADC) |
| 0x36 | MAX17048 fuel gauge (on the FeatherS3D) |
| 0x40 | INA226 (solar) |
| 0x41 | INA226 (battery) |
| 0x44 | SHT40 (temperature and humidity) |

The I2C bus runs at 100 kHz because fast mode's rise time fails on the 1-2 m
hive cable.
