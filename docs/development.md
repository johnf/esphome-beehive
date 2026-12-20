# Development

## Firmware

`example.yaml` wraps the package and builds `bee_audio` from the local
`components/` directory. It needs a `secrets.yaml` next to it:

```bash
cat > secrets.yaml <<'EOF'
wifi_ssid: my-ssid
wifi_password: my-password
EOF
esphome config example.yaml
esphome compile example.yaml
esphome upload example.yaml
esphome logs example.yaml
```

`setup-dev.sh` clones ESPHome, ESP-IDF and ESP-DSP into `cdeps/` so that
`clangd` can resolve headers when editing the C++ component. It also installs
ESPHome and the checks below into `.venv`, and Lefthook with pnpm.

Install ccache 4.7 or later (`sudo apt install ccache`) and ESPHome uses it on
its own, so the first build in a new checkout or worktree reuses objects from
earlier ones instead of compiling all of ESP-IDF.

## Checks

The C++ and Python follow ESPHome's own rules, with the clang-format, clang-tidy
and Ruff versions ESPHome pins:

```bash
pnpm lint:ruff          # Ruff lint and format check on the Python
pnpm lint:clang-format  # clang-format check on components/
pnpm lint:clang-tidy    # clang-tidy on components/, with the real build's flags
pnpm format             # fix the formatting and Ruff's safe fixes
```

clang-tidy reads the flags of the ESP32-S3 build from `esphome idedata`, so it
needs a `secrets.yaml` and one `esphome compile example.yaml` first.

Lefthook runs the checks on staged files before each commit and fails rather
than fixing, and commitlint checks each message against Conventional Commits.
CI doesn't run them.

There are no releases. Device configurations track the default branch and
re-fetch it on every run, so a push to `main` reaches devices on their next
build.

## Hardware

Each board is its own KiCad 10 project, `kicad/main/` and `kicad/hive/`, sharing
the symbols, footprints and 3D models in `kicad/lib/`. Every part carries an
`LCSC` field with its JLCPCB part number.

When `kicad/` changes, CI runs ERC and DRC and exports each board's schematic PDF
and parts list. DRC
fails on any finding and honours the exclusions saved in each `.kicad_pro`:

```bash
kicad-cli sch erc --exit-code-violations --severity-all kicad/main/beehive-main.kicad_sch
kicad-cli pcb drc --exit-code-violations --severity-error --severity-warning --schematic-parity --refill-zones kicad/main/beehive-main.kicad_pcb
```

## Case

Every dimension in `case/beehive-case.scad` is a named variable at the top of
the file. Open it in OpenSCAD with `part = "layout"` to see where the boards
and battery sit; colours only show in preview (F5), not in a full
render (F6).

After changing it, re-export the STLs and images:

```bash
cd case
for p in box lid clamp foot battery_spacer hive_base hive_lid; do
  openscad -D "part=\"$p\"" -o stl/$p.stl beehive-case.scad
done
openscad -D 'part="layout"' --camera=0,0,0,50,0,25,600 --viewall --autocenter \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/layout.png beehive-case.scad
openscad -D 'part="layout"' --camera=0,0,0,0,0,0,600 --projection=ortho --viewall \
  --autocenter --imgsize=1600,1100 --colorscheme=Tomorrow -o images/layout-top.png \
  beehive-case.scad
openscad -D 'part="assembly"' --camera=0,0,0,50,0,25,600 --viewall --autocenter \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/assembly.png beehive-case.scad
openscad -D 'part="seal_section"' --camera=0.99,37.98,0,0,0,0,40 --projection=ortho \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/seal-section.png \
  beehive-case.scad
for p in hive_base hive_lid; do
  openscad -D "part=\"$([ $p = hive_lid ] && echo hive_lid_fitted || echo $p)\"" \
    --camera=0,0,0,50,0,25,150 --viewall --autocenter --imgsize=1600,1100 \
    --colorscheme=Tomorrow -o images/${p/_/-}.png beehive-case.scad
done
```

Then slice every STL with PrusaSlicer to catch parts that don't fit the bed or
need supports. `a1mini.ini` approximates the A1 mini with the print settings in
[Building](building.md#printing) and gives print times and filament use:

```bash
for p in box lid clamp foot battery_spacer hive_base hive_lid; do
  prusa-slicer --export-gcode --load a1mini.ini --center 90,90 \
    -o /tmp/$p.gcode stl/$p.stl 2>&1 | grep -A3 -i warning
done
```

`hive_lid` reports "Floating bridge anchors": that is the one-layer bridge over
each counterbore that you drill out, and it prints fine.

To change the O-ring cross-section, change `oring_d`, `groove_depth` (0.75 x the
cross-section, rounded to a multiple of the layer height) and `groove_w`
(1.3 x).
