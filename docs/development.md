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

Firmware has no releases. Device configurations track the default branch and
re-fetch it on every run, so a push to `main` reaches devices on their next
build.

## Hardware

Both boards were drawn from the decisions in [`adr/`](adr/) and the parts'
datasheets, and haven't been ordered yet. The previous boards, built around a
FeatherS3D, are at the `feather-pcb` tag.

Each board is its own KiCad 10 project, `kicad/main/` and `kicad/hive/`,
sharing the symbols, footprints and 3D models in `kicad/lib/`. Every part
carries an `LCSC` field with its JLCPCB part number.

When `kicad/`, a [case model](#case) or its check changes, CI runs ERC and DRC, checks that the case
models fit the boards, and makes both boards' [order files](#order-files), which a PR's run keeps as downloads. DRC fails on
any finding and honours the exclusions saved in each `.kicad_pro`:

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

### Order files

`script/order_files.py` makes one board's order files: a zip of the Gerbers and
drill files, the parts list, the positions and the schematic PDF. It needs only
Python and KiCad 10's `kicad-cli`, and `--notes` also writes the settings to
order the board with:

```bash
python3 script/order_files.py main order-files --notes notes.md
python3 -m unittest discover script  # tests the script
```

JLCPCB's library turns or centres some parts differently from our footprints. The script allows for
the ones listed in its `LIBRARY_DIFFERENCES`, which came from JLCPCB's placement preview of the main
board. When a new part looks wrong in the preview, add it there.

The parts list and positions leave out the unfitted parts. The hive board's
spare buffer (U3) mustn't be fitted while R2 is, because R2 joins its input to
its output.

### Publishing a revision

Each board has its own revisions, published as
[releases](https://github.com/johnf/esphome-beehive/releases) named after the
"REV" text printed on it. Once a board on `main` is ready to order, tag it:

```bash
git fetch
git tag main-rev1 origin/main  # or hive-rev1
git push origin main-rev1
```

CI checks the board and publishes its order files as a pre-release. It refuses
if ERC or DRC fails, the commit isn't on `main`, the revision is already
published, or the tag doesn't match the revision in the schematic, in the PCB
file and in the printed text. Clear the pre-release mark by hand once a board
made from the files works.

A published revision never changes, even if it was never ordered. Before
changing the board again, raise the revision in all three places.

## Case

### Main box

Every dimension in `case/beehive-case.scad` is a named variable at the top of
the file. Open it in OpenSCAD with `part = "layout"` to see the main board, its
plugs, the battery and the glands in the box, or `part = "assembly"` to see them
apart; colours only show in preview (F5), not in a full render (F6).

After changing it or the main board, check it. This takes about
40 seconds and needs OpenSCAD and KiCad:

```bash
cd "$(git rev-parse --show-toplevel)"
python3 script/check-main-box.py
```

It fails if:

- the board's outline, thickness, mounting holes, module, ground loops or
  terminals differ from the KiCad layout
- the battery, a screw or an insert is within 15 mm of the antenna, a terminal
  edge is within 30 mm of the wall it faces, or a gland isn't beside its terminal
- anything overlaps: the box, lid, board, every part in KiCad's 3D export of it,
  the plugs, battery, thermistor beads, cable tie, glands with their locknuts, vent, silica gel and
  screws
- a plug can't be pulled straight out of its header and lifted from the box

To see an overlap, render `part = "fit"` (F6), which shows only what overlaps.
It uses the model's simplified board, without KiCad's parts.

Do this before ordering the boards, while they can still be changed.
[Building](building.md#measure-the-boards-first) says what to measure before printing.

Then re-export the STLs and images:

```bash
cd case
for p in box lid foot; do
  openscad -D "part=\"$p\"" -o stl/$p.stl beehive-case.scad
done
openscad -D 'part="layout"' --camera=0,0,0,50,0,25,600 --viewall --autocenter \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/layout.png beehive-case.scad
openscad -D 'part="layout"' --camera=0,0,0,0,0,0,600 --projection=ortho --viewall \
  --autocenter --imgsize=1600,1100 --colorscheme=Tomorrow -o images/layout-top.png \
  beehive-case.scad
openscad -D 'part="assembly"' --camera=0,0,0,50,0,25,600 --viewall --autocenter \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/assembly.png beehive-case.scad
openscad -D 'part="seal_section"' --camera=0.99,-6.12,0,0,0,0,40 --projection=ortho \
  --imgsize=1600,1100 --colorscheme=Tomorrow -o images/seal-section.png \
  beehive-case.scad
```

### Hive parts

`case/hive-parts.scad` models the parts that hold the hive board in the hive: `cap`, `mesh_frame`,
`cable_clip`, `notch_keeper` and `notch_blank`. Open it with `part = "assembly"` to see the board
between its cap and mesh frame, `"underside"` to see them together from below, `"section"` for a cut
along the gap, or `"hive"` to see everything in place on the top bars.

It shares helpers with `case/beehive-case.scad`. After changing either file or the hive board, check
it. This takes about 20 seconds:

```bash
cd "$(git rev-parse --show-toplevel)"
python3 script/check-hive-parts.py
```

It fails if:

- the board's outline, thickness, cable pads, slots, sound hole or tall parts differ from the
  KiCad layout
- the cap is high enough to lift the excluder, or rests on a part at its tallest plus its solder
- anything overlaps, with the top bars at their closest, 8 mm apart: the parts, board, every part in
  KiCad's 3D export of it, vent, cable, cable tie, top bars, notched wall and excluder
- the mesh frame covers the air path to the microphone or the SHT40's slots, can press on the vent when
  tipped in its slot, or hits something as it slides out with the board in the cap
- a gap round or through the mesh would let a bee in
- the keeper or blank stands above the rim, or leaves a hole in it

It shares `script/board_model.py` with the main box's check. As there, `part = "fit"` shows only what
overlaps.

Then re-export the STLs and images:

```bash
cd "$(git rev-parse --show-toplevel)/case"
for p in cap mesh_frame cable_clip notch_keeper notch_blank; do
  openscad -D "part=\"$p\"" -o stl/$p.stl hive-parts.scad
done
o() { openscad "$@" --imgsize=1600,1100 --colorscheme=Tomorrow hive-parts.scad; }
o -D 'part="assembly"' --camera=20,14,-2,65,0,60,270 -o images/hive-parts.png
o -D 'part="underside"' --camera=20,12,-2,140,0,155,190 -o images/hive-underside.png
o -D 'part="section"' --camera=16,-2,0,0,0,0,110 --projection=ortho -o images/hive-section.png
o -D 'part="hive"' --camera=20,-105,0,50,0,150,560 -o images/hive-in-place.png
```

### Scale

`case/scale.scad` models the [scale](building.md#scale): the cell cups and
pads, the junction box, and the scale under the paver with the main box, which
it takes from `beehive-case.scad`. It echoes the height it adds and the cup and
pad spacing that [Building](building.md#scale) quotes, and the junction box's
size and O-ring cord length, so update those if they change. The junction box
takes its rim, O-ring groove, lugs and lid from the same modules as the main
box. The model asserts that both boxes clear the paver, the main box stands
between the sleepers with its glands facing the back of the hive, every cell lead reaches
its gland and the junction board within the parts list's minimum length, and the
temperature probe's slot stays clear of the pad's skirt, the cup's base and the
flange screws.
After changing `case/scale.scad` or `case/beehive-case.scad`, re-export its parts and images too:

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

### Slicing

Slice every STL with PrusaSlicer to catch parts that don't fit the bed or
need supports. `a1mini.ini` approximates the A1 mini with the print settings in
[Building](building.md#printing) and gives print times and filament use:

```bash
for p in box lid foot cell_cup cell_pad junction_box junction_lid \
  cap mesh_frame cable_clip notch_keeper notch_blank; do
  prusa-slicer --export-gcode --load a1mini.ini --center 90,90 \
    -o /tmp/$p.gcode stl/$p.stl 2>&1 | grep -A3 -i warning
done
```

To change the O-ring cross-section, change `oring_d`, `groove_depth` (0.75 x the
cross-section, rounded to a multiple of the layer height) and `groove_w`
(1.3 x).
