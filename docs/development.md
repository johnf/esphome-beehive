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

Both boards were drawn from the decisions in [`adr/`](adr/) and the parts'
datasheets, and haven't been ordered yet. The previous boards, built around a
FeatherS3D, are at the `feather-pcb` tag.

Each board is its own KiCad 10 project, `kicad/main/` and `kicad/hive/`,
sharing the symbols, footprints and 3D models in `kicad/lib/`. Every part
carries an `LCSC` field with its JLCPCB part number.

When `kicad/` changes, CI runs ERC and DRC and exports the schematic PDF and
parts list for both boards. DRC fails on any finding and honours the exclusions
saved in each `.kicad_pro`:

```bash
(
  for b in main hive; do
    kicad-cli sch erc --exit-code-violations --severity-all kicad/$b/beehive-$b.kicad_sch || exit
    kicad-cli pcb drc --exit-code-violations --severity-error --severity-warning --schematic-parity --refill-zones kicad/$b/beehive-$b.kicad_pcb || exit
  done
)
```

### Ordering

JLCPCB makes and assembles each board as its own order. Get a fresh quote first.

Before the first main board order, check the fuel gauge's footprint (U5) against
Maxim's land pattern 90-0063. Its datasheet cites that drawing without including
it, so the pads have only been checked against the package's leads.

| | Main board | Hive board |
|---|---|---|
| Layers | 4 | 2 |
| Thickness | 1.6 mm | 1.0 mm |
| Finish | ENIG | ENIG |
| Colour | green | any |
| Smallest via hole | 0.3 mm | 0.3 mm |
| Assembly | Economic, top side | Standard, both sides, in a panel of at least 70 × 70 mm |

Export each board's parts list and positions without the unfitted parts. The hive
board's spare buffer (U3) mustn't be fitted while R2 is, because R2 joins its
input to its output.

```bash
for b in main hive; do
  kicad-cli sch export bom --exclude-dnp --fields 'Value,Reference,Footprint,LCSC' \
    --labels 'Comment,Designator,Footprint,LCSC' --group-by LCSC --ref-range-delimiter '' \
    -o beehive-$b-bom.csv kicad/$b/beehive-$b.kicad_sch
  kicad-cli pcb export pos --exclude-dnp --format csv --units mm \
    -o beehive-$b-pos.csv kicad/$b/beehive-$b.kicad_pcb
done
```

## Case

Every dimension in `case/beehive-case.scad` is a named variable at the top of
the file. Open it in OpenSCAD with `part = "layout"` to see where the boards,
battery and charger sit; colours only show in preview (F5), not in a full
render (F6).

After changing it, re-export the STLs and images:

```bash
cd case
for p in box lid clamp foot; do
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
```

`case/scale.scad` models the [scale](building.md#scale): the cell cups and
pads, the junction box, and the scale under the paver with the main box, which
it takes from `beehive-case.scad`. It echoes the height it adds and the cup and
pad spacing that [Building](building.md#scale) quotes, and the junction box's
size and O-ring cord length, so update those if they change. The junction box
takes its rim, O-ring groove, lugs and lid from the same modules as the main
box. The model asserts that both boxes clear the paver, every cell lead reaches
its gland and the junction board within the parts list's minimum length, and the
temperature probe's slot stays clear of the pad's skirt, the cup's base and the
flange screws.
After changing either file, re-export its parts and images too:

```bash
cd "$(git rev-parse --show-toplevel)/case"
for p in cell_cup cell_pad junction_box junction_lid; do
  openscad -D "part=\"$p\"" -o stl/$p.stl scale.scad
done
o() { openscad "$@" --imgsize=1600,1100 --colorscheme=Tomorrow scale.scad; }
o -D 'part="assembly"' --camera=0,0,300,90,0,0,1500 --projection=ortho -o images/scale-back.png
o -D 'part="assembly"' --camera=0,0,250,80,0,35,2200 -o images/scale-assembly.png
o -D 'part="plan"' --camera=0,0,0,0,0,0,1800 --projection=ortho -o images/scale-plan.png
o -D 'part="cell_section"' --camera=0,22,0,0,0,0,140 --projection=ortho \
  -o images/scale-cell-section.png
```

Then check that only the cells join the weighed side (pads, rails, paver) to
the rest, and that the main box clears the weighed side by `clearance`. It
should print only "Current top level object is empty"; any warning means the
check didn't run:

```bash
cat > /tmp/gap.scad <<EOF
include <$PWD/scale.scad>
intersection() { weighed(); unweighed(main_box = false); }
intersection() { weighed(); main_box_clearance(); }
EOF
openscad -D 'part="none"' -o /tmp/gap.stl /tmp/gap.scad 2>&1 | grep -E 'WARNING|ERROR|empty'
```

Then slice every STL with PrusaSlicer to catch parts that don't fit the bed or
need supports. `a1mini.ini` approximates the A1 mini with the print settings in
[Building](building.md#printing) and gives print times and filament use:

```bash
for p in box lid clamp foot cell_cup cell_pad junction_box junction_lid; do
  prusa-slicer --export-gcode --load a1mini.ini --center 90,90 \
    -o /tmp/$p.gcode stl/$p.stl 2>&1 | grep -A3 -i warning
done
```

To change the O-ring cross-section, change `oring_d`, `groove_depth` (0.75 x the
cross-section, rounded to a multiple of the layer height) and `groove_w`
(1.3 x).
