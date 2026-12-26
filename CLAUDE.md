# ESP32 Beehive Monitor

ESPHome-based beehive monitoring system. [README.md](README.md) is the landing
page; ordering, building, setup, use, how it works and development are in `docs/`.

## How we work

- Sign-off: Spot check. Other people build from it, but nobody can run `main`'s firmware or order
  its boards yet, and John approves every board order.
- Breaking changes: fine for now. `main`'s firmware targets boards that aren't built yet, so nobody
  depends on it. Revisit once others build the boards, as their devices recompile from `main`.
- Issues: GitHub.
- A `maybe-later` issue has a comment saying what it's waiting for.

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

## Checks

Run all of these before finishing any change, and fix what they find. Lefthook
runs the first three on commit and fails rather than fixing; CI runs only the
compile and the script's tests. `setup-dev.sh` installs the tools; `docs/development.md` explains them.

```bash
pnpm lint:ruff          # Ruff, with ESPHome's rules
pnpm lint:clang-format  # clang-format, with ESPHome's .clang-format
pnpm lint:clang-tidy    # clang-tidy with the real build's flags; needs one esphome compile first
.venv/bin/esphome compile example.yaml
python3 -m unittest discover script  # the order files script, when it or kicad/ changes; needs kicad-cli
pnpm format             # fixes formatting when the first two fail
```

CI runs only for what a change touches, and not at all for docs alone.
`.github/workflows/firmware.yml` runs `esphome config` and `esphome compile` on
`example.yaml`, with ccache, when `components/`, the YAML or `requirements.txt`
change. `.github/workflows/kicad.yml` checks both boards, and that the case
models fit them, when `kicad/`, a case model, a case check or the order files script changes.
A tag such as `main-rev1` makes it publish that board's order files as a release;
`docs/ordering.md` has the steps. Firmware has no releases: device configurations track the default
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
script/clang-tidy.py  # clang-tidy with the ESP32-S3 build's flags
script/order_files.py # Makes a board's order files, for CI and releases
dashboard.yaml        # Home Assistant dashboard (paste into raw config editor)
script/check-main-box.py  # Main box model against the KiCad layout, and overlaps
script/check-hive-parts.py  # The same for the hive parts and the hive board
script/board_model.py # What those two checks share
case/                 # OpenSCAD boxes and hive parts, and exported STLs
  beehive-case.scad   # Main box, with the main board, plugs and battery in it
  hive-parts.scad     # Hive board's cap, mesh frame and cable clip, and the notch's keeper and blank
  scale.scad          # Load cell cups and pads, junction box, the scale under the paver
  explore/            # Models for research, created when a research doc needs one
docs/                 # ordering, building, setup, using, how-it-works, development
  adr/                # Architecture decision records
  research/           # Literature reviews and options compared
  datasheets/         # Datasheets for the parts the ADRs name, with an index
kicad/                # The two boards
  main/               # Main board project (beehive-main)
  hive/               # Hive board project (beehive-hive)
  lib/                # Shared library `beehive`: beehive.kicad_sym, .pretty and .3dshapes
```

### KiCad

The boards' inputs are the ADRs and the parts' datasheets only. The previous Feather-based
boards are at the `feather-pcb` tag; don't copy from them, only compare with a complete
schematic.

Edit KiCad files only through the Copperpour MCP tools, never as text. Both
projects reference `kicad/lib/` via `${KIPRJMOD}/../lib/`. Every part carries
an `LCSC` field with its JLCPCB part number. CI runs ERC and DRC and makes both
boards' order files. DRC fails on any finding and honours the exclusions saved in
each `.kicad_pro` (exclude benign findings in the GUI DRC dialog):

```bash
(
  for b in main hive; do
    kicad-cli sch erc --exit-code-violations --severity-all kicad/$b/beehive-$b.kicad_sch || exit
    kicad-cli pcb drc --exit-code-violations --severity-error --severity-warning --schematic-parity --refill-zones kicad/$b/beehive-$b.kicad_pcb || exit
  done
)
```

Where things go:

- `README.md`: a short landing page for someone who will order the boards and
  use the monitor in Home Assistant. It links to everything else.
- `docs/ordering.md`, `building.md`, `setup.md`, `using.md`: that person's journey. The settings to
  order each board with are in `script/order_files.py`, not in `ordering.md`.
- `docs/how-it-works.md`: what the device and `bee_audio` do.
- `docs/development.md`: building firmware, KiCad checks, case exports.
- `docs/adr/`: why. Design rationale goes here, not in the other docs.
- `docs/datasheets/`: the datasheet for each part an ADR names, listed in its README with source and
  revision. Add one when an ADR names a new part.
- `docs/research/`: literature reviews with sources, such as what in-hive sound can tell us,
  and options compared for a decision, with any models in `case/explore/`. ADRs cite them; they
  don't decide anything themselves.
- `docs/potential-future-design.md`: an independent clean-sheet design, not adopted. Issues
  that cite it decide what changes; the design of record stays in the other docs.

The stripboard build is documented only on the `stripboard` branch; main
mentions it once, in the README.

### Boxes and hive parts

`case/beehive-case.scad` is printed on a Bambu Lab A1 mini (180 mm cube). After
changing it or `kicad/main/`, run `python3 script/check-main-box.py`, which compares the model with
the KiCad layout and fails on any overlap. `case/hive-parts.scad` and
`kicad/hive/` have `python3 script/check-hive-parts.py`; run it after changing
`case/beehive-case.scad` too, as they share helpers. After changing a model, re-export every STL and image
with the commands in `docs/development.md`. Images come only from `part` values in the model, never
from wrapper files.

Validate printability by slicing every STL with PrusaSlicer and
`case/a1mini.ini` (`docs/development.md` has the loop). Treat any warning as a
defect. Keep `a1mini.ini` in step with the print settings in `docs/building.md`.

To check other fits, intersect parts in a scratch file that includes the model, and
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
- MAX17043 component (built into ESPHome, drives the Feather's MAX17048 until the new main board's MAX17260 has a component)
