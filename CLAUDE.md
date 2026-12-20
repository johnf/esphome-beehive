# ESP32 Beehive Monitor

ESPHome-based beehive monitoring system. See [README.md](README.md) for hardware,
wiring, installation, and usage documentation.

## How we work

- No pull requests: commit and push straight to `main`.

## Custom Component: bee_audio

Located in `components/bee_audio/`, this component performs FFT-based audio analysis
to detect bee colony health indicators.

### Technical Details

- Sample rate: 8000 Hz
- FFT size: 2048 samples
- Frequency resolution: ~3.9 Hz per bin
- Frames averaged per reading: 4 (~1s of audio, Welch averaging)
- Modulation capture: separate 10s capture, feeds the task watchdog while blocking
- Band levels: mean one-sided PSD in dB re FS²/Hz, independent of fft_size
- Uses ESP-DSP library for optimised FFT

### Configurable Parameters

| Parameter | Range | Default |
|-----------|-------|---------|
| sample_rate | 6250-18750 or 23000-48000 Hz (ICS-43434 modes) | 8000 Hz |
| fft_size | 256, 512, 1024, 2048, 4096 | 2048 |
| frames | 1-32 | 4 |
| bands.<name>.low/high | frequency | research defaults in bee_audio.h |
| hum_threshold | dB | 6dB |
| no_colony_after | time | 2d |
| queen_piping_threshold | dB | 15dB |
| modulation_duration | 4-60s | 10s |
| modulation_band.low/high | frequency | 150-250Hz |
| modulation_rate.low/high | frequency | 10-25Hz |

Band names: low_freq, baseline, worker, quacking, tooting, queenless_mid,
queenless_high. Sensors are `band_<name>` on the sensor platform.

Modulation spectrum (Abdollahi et al. 2026, arXiv 2607.20386): a 100 ms /
12.5 ms hop STFT of `modulation_band` gives an ~80 Hz envelope; a Welch FFT
over 256-hop segments gives modulation power 0-40 Hz. `modulation_index` is the
percentage of 1-40 Hz envelope power inside `modulation_rate`;
`modulation_frequency` is the peak rate. The capture only runs when one of
those sensors or a queen piping sensor is configured.

## Building

```bash
# example.yaml wraps the package and builds bee_audio from ./components.
# It needs a secrets.yaml with wifi_ssid and wifi_password (dummy values are fine).
esphome config example.yaml
esphome compile example.yaml
esphome upload example.yaml
esphome logs example.yaml
```

CI (`.github/workflows/ci.yml`) runs `esphome config` and `esphome compile` on
`example.yaml`. There are no releases: device configurations track the default
branch and use `refresh: always` so nothing is cached.

## Development

### File Structure

```
components/
  bee_audio/
    __init__.py       # Hub component configuration
    sensor.py         # Frequency band sensors
    binary_sensor.py  # Queen piping detection
    text_sensor.py    # Hive and queen states
    bee_audio.h       # C++ header
    piping.h          # Tooting and quacking detection, no ESP dependencies
    bee_audio.cpp     # ESP-IDF I2S + ESP-DSP FFT implementation
beehive-monitor.yaml  # Main ESPHome package configuration
example.yaml          # Device config used for local builds and CI
dashboard.yaml        # Home Assistant dashboard (paste into raw config editor)
case/                 # OpenSCAD enclosures and exported STLs
docs/adr/             # Architecture decision records
fritzing/             # Fritzing schematic (stripboard build, being retired)
kicad/
  main/               # Main board project (beehive-main)
  hive/               # Hive board project (beehive-hive)
  lib/                # Shared symbols, footprints and 3D models
```

### KiCad

Edit KiCad files only through the Copperpour MCP tools, never as text. Both
projects reference `kicad/lib/` via `${KIPRJMOD}/../lib/`. Every part carries
an `LCSC` field with its JLCPCB part number. CI runs ERC and DRC and exports the
schematic PDF and BOM for each board. DRC fails on any finding and honours
the exclusions saved in each `.kicad_pro` (exclude benign findings in the GUI
DRC dialog):

```bash
kicad-cli sch erc --exit-code-violations --severity-all kicad/main/beehive-main.kicad_sch
kicad-cli pcb drc --exit-code-violations --severity-error --severity-warning --schematic-parity --refill-zones kicad/main/beehive-main.kicad_pcb
```

Design rationale belongs in an ADR, not the README; the README covers building
and using the monitor.

### Enclosure

`case/beehive-case.scad` is printed on a Bambu Lab A1 mini (180 mm cube). After
changing it, re-export every STL and image with the commands in the README's
Enclosure section. Images come only from `part` values in the model (the hive
lid uses the `hive_lid_fitted` view), never from wrapper files.

Validate printability by slicing every STL with PrusaSlicer and
`case/a1mini.ini` (README has the loop). Treat any new warning as a defect;
the only expected one is "Floating bridge anchors" on `hive_lid`, from the
drill-out layer over its counterbores. Keep `a1mini.ini` in step with the print
settings in the README.

To check fits, intersect parts in a scratch file that includes the model, and
pass `-D 'part="none"'`. A `part` set inside the scratch file is overridden by
the one in the model, so the assembly renders instead:

```bash
openscad -D 'part="none"' -o /tmp/check.stl /tmp/check.scad  # "top level object is empty" = no overlap
```

### Dependencies

- ESPHome with ESP-IDF framework
- ESP-DSP library (automatically added via platformio)
- NAU7802 component (built into ESPHome)
- SHT4x component (built into ESPHome)
- INA226 component (built into ESPHome)
- MAX17043 component (built into ESPHome, drives the onboard MAX17048)
