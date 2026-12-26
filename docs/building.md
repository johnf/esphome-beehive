# Building

The monitor is two PCBs that JLCPCB makes and assembles, a scale under the hive, temperature probes
and a printed case. The boards are drawn in [`kicad/`](../kicad/) but not yet ordered or tested, and
the [ADRs](adr/) explain the design. [Ordering the boards](ordering.md) covers getting them made.
Once a board's revision is published, its order files are on the [releases
page](https://github.com/johnf/esphome-beehive/releases). A pre-release is a revision that nobody
has confirmed works yet. This guide covers the scale, the probes, the main box and the printed parts
for the hive board. The stripboard build on the
[`stripboard`](https://github.com/johnf/esphome-beehive/tree/stripboard) branch is the one that has
been deployed.

## Parts

| Part | Qty | Notes |
|------|-----|-------|
| 50 kg half-bridge load cell, three leads | 4 | 34 × 34 mm, such as the SC902, with leads of at least 360 mm. See [Scale](#scale) |
| [SparkFun Load Sensor Combinator](https://www.sparkfun.com/products/13878) v1.1 (BOB-13878) | 1 | Joins the four cells. e.g. [Core Electronics](https://core-electronics.com.au/sparkfun-load-sensor-combinator-ver-1-1.html) |
| Cat5e or Cat6 cable, about 1 m | 1 | Load cell cable, from the junction box to the main box. An offcut will do, or cable sold by the metre at Jaycar or Altronics |
| Waterproof DS18B20 temperature probe, 6 mm stainless tube up to 50 mm long, 1 m lead | 2 | See [Temperature probes](#temperature-probes) |
| 2x4 (90 × 35 mm) timber | 2 at 600 mm, 2 at 580 mm | Rails under the paver, and sleepers on the blocks |
| Countersunk wood screws, 4 × 30 mm, stainless or galvanised | 8 | Pads to rails |
| Pan-head wood screws, 4 × 20 mm, stainless or galvanised | 8 | Cups to sleepers |
| Case parts and hardware | | See [Case](#case) |

## Scale

The hive stands on a 600 × 600 mm paver, and the paver on two 2x4 rails. Each
rail rests on two 50 kg load cells, one near each end. The cells sit in printed
cups on two 2x4 sleepers laid flat on three besser blocks: one block across the
back of the hive and two side by side in front of it. The main box and a
junction box that joins the cells sit on the blocks between the sleepers. The
scale adds 92 mm between the blocks and the paver. [ADR 0009](adr/0009-four-load-cells-joined-at-the-platform.md)
explains the choices.

![Scale under the hive](../case/images/scale-assembly.png)

![Scale seen from the back of the hive](../case/images/scale-back.png)

![Scale from above, without the paver](../case/images/scale-plan.png)

Each cell sits frame down in a `cell_cup`, over a recess that lets its centre
bend, with its leads out through a slot. A `cell_pad`, screwed under the rail,
presses only on the dome in the middle of the cell, and stops 1 mm above the
cup's rim. A skirt round the pad hangs over the cup with a small gap all round,
which keeps the pad on the dome. Every cup also has a slot beside the cell for
the load cell temperature probe.

![Section through a cell, its cup and pad](../case/images/scale-cell-section.png)

1. **Blocks.** Set the blocks level, with their tops flush.
2. **Sleepers.** Lay the two 580 mm lengths flat along the blocks, front to
   back and flush with the front and back faces, 300 mm apart between centres.
   Besser blocks are usually hollow, and the sleepers bridge the cores. If
   yours are solid, you can leave them out: set `sleepers = false` in
   `case/scale.scad` and re-export `cell_cup`, which grows taller to keep the
   main box and junction box clear of the paver.
3. **Cups.** Screw a cup to each sleeper 40 mm in from each end, so the cups
   are 500 mm apart front to back. Turn each slot towards the side wall of the
   junction box nearest it.
4. **Cells.** Seat a cell in each cup, dome up, with its leads out through the
   slot. In one cup, push the load cell probe's tube along the slot beside the
   cell until its tip reaches the end, so it lies against the cell's side, and
   lead its cable out with the cell's leads. A cup that sits lower than the others takes less of the load and the
   reading wanders, so pack under a sleeper if one rocks.
5. **Rails.** Screw two pads under each rail, 50 mm in from each end, and lay
   the rails on the cells so each pad's socket sits on a dome. Check a sheet of
   paper slides between every pad and its cup, under the pad and inside its
   skirt.
6. **Junction box.** Stand the `junction_box` on the blocks in the middle, with
   the wall that has three glands facing the back of the hive, packing it level
   if it straddles the joint between the front blocks. Push the junction board
   onto its pegs. Thread every cable through its gland before soldering
   anything: the two cells on each side through that side's gland, the load
   cell cable through the PG9 in the back wall, and a temperature probe through
   each PG7 beside it. Where each side's six cell leads pass through the gland,
   gather them into one round bundle with a 30-40 mm length of adhesive-lined
   heatshrink, so the gland seals round it. Solder the cells and the load cell
   cable to the board, and join the temperature probes to the cable, as below.
   Leave the lid off for now.
7. **Main box.** Stand it on the back block between the sleepers, with its
   glands facing the back of the hive.
8. **Paver.** Lay it on the rails, then the hive on the paver. Leave the hive
   cable and the solar lead a slack loop where they climb to the hive, so they
   don't carry any of its weight.

Once [calibration](setup.md#calibrate-the-scale) shows the weight responding,
lift the hive and paver off, tighten the glands, fit the junction box's O-ring,
screw its lid down, and lay the paver and hive back. To fix a cell or a joint
later, lift them off the same way, open the lid and loosen that cable's gland.
A cell shares its gland and heatshrink with the other cell on its side: to
replace one, cut the heatshrink off both, and fit a new length over all six
leads before tightening the gland again.

### Wiring

The junction board has four sets of cell pads, marked UL, UR, LL and LR. Seen
from the back of the hive, LL and LR are the back cells and UL and UR the front
ones. Each set has a C pad for the cell's centre lead and + and − pads for the
other two.

Lead colours vary between makers, and the centre lead isn't always red. Measure
each cell: the two outer leads read about twice the resistance between them
(about 2 kΩ) that either reads to the centre lead (about 1 kΩ). Solder the
centre lead to C. Then put the same colour on the same pad (+ or −) for all four
cells: the board joins like to like, and a cell wired the other way round
cancels much of the reading.

The load cell cable is soldered to the output pads along one edge of the
junction board:

| Junction board pad | Signal | Cat5e/Cat6 wire | Main board terminal |
|---|---|---|---|
| RED (E+) | Excitation + | Blue | 1 |
| WHT (A−) | Signal − | White-orange | 4 |
| BLK (E−) | Excitation − | White-blue | 2 |
| GRN (A+) | Signal + | Orange | 3 |

Leave the fifth pad, YLW (marked SLD underneath), empty.

### Temperature probes

Two DS18B20 probes share the load cell cable's spare pairs. The load cell probe
goes in one cup ([step 4](#scale)). Hang the ambient probe on the shaded side of
the stand (south, in the southern hemisphere), in air, at least 100 mm clear of
the paver and the blocks.
[ADR 0010](adr/0010-load-cell-and-ambient-temperature-probes.md) explains why
each sits where it does.

Inside the junction box, join each probe's leads to the cable with soldered,
heatshrunk splices. Probe lead colours vary: check the seller's listing, which
usually gives red for VDD, black for GND and yellow for data.

| Probe lead | Signal | Cat5e/Cat6 wire | Main board terminal |
|---|---|---|---|
| Load cell probe data | 1-Wire data, load cell | Green | 8 |
| Load cell probe GND, ambient probe GND | Ground | White-green | 7 |
| Ambient probe data | 1-Wire data, ambient | Brown | 6 |
| Load cell probe VDD, ambient probe VDD | 3.3 V | White-brown | 5 |

Each probe has its own data line, so there are no probe addresses to set up.

At the main box, thread the load cell cable through its gland, then screw all
eight wires into the plug of the main board's load cell cable terminal. Keep each
pair twisted right up to the screws. The hive cable's plug is identical, so check
the label before plugging either in; swapping them does no damage, but nothing
reads.

> [!WARNING]
> Don't let the blue (E+) and white-blue (E−) wires touch. They are side by side
> in the plug, and a short between them burns out a resistor on the main board
> (R24, 10 Ω), so the scale stops reading until it's replaced. Before plugging
> in, measure between the two with a multimeter: it should read over 500 Ω.

## Case

`case/beehive-case.scad` is a parametric OpenSCAD model of the main box, with
exported STLs in `case/stl/`. The [scale](#scale)'s junction box, in
`case/scale.scad`, seals the same way. The [hive parts](#hive-parts) are in
`case/hive-parts.scad`.

> The main box and the hive parts are designed around the boards' layouts. Before
> ordering the boards, [check them on screen](development.md#case). Once they
> arrive, measure them against the models as [below](#measure-the-boards-first),
> and only then print.

![Assembly](../case/images/assembly.png)

**Main box** sits under the hive and holds the main board, with the battery in a
cradle underneath it. It is about 158 x 138 mm and 67 mm tall with its lid and
feet. The board screws onto four posts. Cables enter through one long wall, in
the same order as the board's terminals: solar (PG7), hive cable (PG9) and load
cell cable (PG9), left to right seen from outside. An M12 ePTFE vent on the left
wall lets it breathe without leaving a gap for ants. A 2.4 mm O-ring sits in a
groove in the rim. The lid closes flush on the rim, which squeezes the ring 25%,
and screws into heat-set inserts in eight lugs. A skirt under the lid locates it
inside the walls, and a lip around its edge stiffens it and keeps rain off the
rim.

![Seal cross-section](../case/images/seal-section.png)

The seal is 2.4 mm nitrile O-ring cord, cut to 470 mm, the length of the groove's
centre line (`groove_len`). Cut the ends square and butt-join them with
cyanoacrylate.

**Junction box** stands on the blocks under the paver and holds the junction
board. It is about 92 x 65 mm and 58 mm tall with its lid, and has the main
box's rim, O-ring groove, lugs and lid. The lid screws down at six lugs, set
high enough to clear the glands. Each side wall has a PG7 gland for that side's
two cells; the back wall has a PG9 for the load cell cable between a PG7 for
each temperature probe; the front wall has an M12 ePTFE vent. Its O-ring is
98 mm OD x 2.4 mm (about 93 mm ID), on a groove whose centre line is 305 mm, or
2.4 mm cord cut to 305 mm.

### Hive parts

Five small parts hold the hive board on the centre top bars, and its cable in the gap between them
and out of the back wall ([ADR 0007](adr/0007-hive-sensors-on-the-centre-top-bars.md)).
[Setting up](setup.md#fit-the-hive-board) covers fitting them to the hive.

![Hive board between its cap and mesh frame](../case/images/hive-parts.png)

- `cap` covers the board's top side. Its walls stand on the top bars with the board, and small hooks
  in the gap keep the board from falling out when it's lifted.
- `mesh_frame` keeps bees off the microphone's vent and the humidity sensor's two air slots, which
  open into the gap.
  The mesh is printed as part of it. It slides into the end of the cap and clicks, and comes out
  again with the board still in the cap, so print a few spares.
- `cable_clip` holds the cable up in the gap, halfway to the wall.
- `notch_keeper` fills the notch in the back wall above the cable, and `notch_blank` fills it when
  there is no cable.

![Section along the gap, with the cable on the left](../case/images/hive-section.png)

The cap stands 4.2 mm above the top bars: 1.6 mm of board, 1.6 mm for its parts and 1.0 mm of
plastic. The tallest parts can be 1.45 mm, and about 0.1 mm of solder leaves 0.05 mm to spare. A board
at the thick end of its tolerance uses that up and lifts the cap about 0.1 mm off the bars, which
does no harm: the limit is 5 mm.

### Measure the boards first

The models follow the boards' KiCad layouts and the parts' datasheets, not real
boards. Before printing `box` and `lid`, measure these and compare them with the
variables at the top of `case/beehive-case.scad`:

- the board's thickness (`board_t`)
- how far each terminal's plug sticks out, rises above the
  board and hangs below its top face (`connector`)
- how far pins and ground loops stick out under the board (`tail`)
- the battery with its tabs, which must be no more than 27 mm across and 72 mm
  long (`battery`)

Before printing the hive parts, measure these and compare them with the variables at the top of
`case/hive-parts.scad`:

- the hive board's thickness (`board_t`), which the cap's height follows
- its length from the cable edge to the far edge, nominally 30 mm (`real_len`), which sets how far
  the cap's small hooks reach under it
- the height of its two ESD arrays, the tallest parts, above the board, which must
  be no more than 1.6 mm (`esd_arrays`, `solder_t`)
- how far the acoustic vent stands out underneath (`vent`). The 0.5 mm is a guess, as Gore's
  datasheet wasn't available
- the cable's jacket, which must be no more than 5.5 mm across (`jacket_d`)
- the narrowest gap between the two centre top bars, which must be at least 8 mm (`gap_min`)

If anything differs, change the variable, then run the checks and exports in
[Development](development.md#case). Also check each board's outline, holes and terminals against its
KiCad layout. The models take those from the layout, so a difference there is a fault in the board,
not something to change in the model.

### Printing

Print in PLA. `cell_cup` and `cell_pad` carry the hive all year, and PLA creeps
under a constant load in summer heat: at each inspection, check the 1 mm gap
between each pad and its cup's rim is still open, and reprint them if it isn't.
A closed gap lets the rails rest on the cups, so the scale reads low with no
other sign.
Print the parts that go inside the hive (`cap`, `mesh_frame`, `cable_clip`,
`notch_keeper` and `notch_blank`) in food-safe PLA, as exported. PLA boxes are cheap to reprint: in summer heat their lid lugs
slowly relax and the O-ring loses its squeeze, so check the lid still seats
firmly when you inspect the hive, and reprint the box if it doesn't.
Start from the Bambu Lab A1 mini 0.20 mm Standard profile with
4 wall loops, 35% infill and no brim. Iron the top surface of `lid` and
`junction_lid`, which is their sealing face. Print `lid`, `junction_lid` and `cell_pad` as exported (outside face down). Press the heat-set inserts
into the lid lugs and board posts with a soldering iron before
assembly, flush or just below the surface; the lid must sit flat on the lugs.

| Part | Qty |
| ---- | --- |
| `box`, `lid`, `junction_box`, `junction_lid` | 1 each |
| `foot` (glue into the floor) | 4 |
| `cell_cup`, `cell_pad` | 4 each |
| `cap`, `cable_clip`, `notch_keeper`, `notch_blank` | 1 each |
| `mesh_frame` | 1, and spares |
| PG9 cable gland, 4-8 mm (load cell cable at both ends, hive cable) | 3 |
| PG7 cable gland, 3-6.5 mm (solar, cell leads, temperature probes) | 5 |
| M12 ePTFE breather vent | 2 |
| M3 x 10 socket head cap screw, stainless | 18 |
| M3 x 5.7 mm heat-set insert, 4.0 mm hole (e.g. ruthex) | 18 |
| O-ring cord, 2.4 mm, nitrile, cut to 470 mm (main box) | 1 |
| O-ring, 98 mm OD x 2.4 mm, nitrile (junction box) | 1 |
| Adhesive-lined heatshrink, about 6 mm before shrinking (solar pair, two cell bundles) | 3 |
| Silica gel sachet | 1 |
| Cable tie, up to 4.8 mm wide, at least 150 mm long (battery to cradle) | 1 |
| Cable tie, 2.5 mm wide and at most 1.1 mm thick (hive cable to hive board) | 1 |
| 26650 LiFePO4 battery with solder tabs, 2300 mAh or more ([sizing](adr/0013-battery-and-panel-sizing.md)) | 1 |
| 10 kΩ B3950 NTC thermistor bead with leads, MF52A103F3950 (C13879) | 2 |
| Plug, DB2EK-7.62-2P (C395887), solar | 1 |
| Plug, DB2EK-5.08-2P (C395732), battery | 1 |
| Plug, DB2EK-3.5-8P (C395844), hive cable and load cell cable | 2 |
| Plug, DB2EK-3.5-4P (C395832), thermistor beads | 1 |

### Putting the main box together

![Main box from above, with the lid off](../case/images/layout-top.png)

The board is shown with the antenna at the top. The battery is under it, so
fit the battery first.

1. **Box.** With the inserts pressed in, glue the four feet into the floor. Fit
   the vent, and the glands with their locknuts inside.
2. **Battery leads.** Solder a lead to each tab, long enough to reach the
   battery's terminal on the board's left edge. Tape both thermistor beads to
   the battery, each on its own pair of wires, halfway up its side and about 15 mm
   either side of the middle, where the cable tie goes. On top they can press on
   the pins under the board, and underneath they lift the battery. Insulate the tabs and joints.
3. **Plugs.** Screw the battery's leads into its plug, matching the + and − on
   the board. Screw the beads into the BATT TEMP plug: one bead to ways 1 and 2,
   the other to ways 3 and 4, counting from the USB socket. Don't share a wire
   between the beads.
4. **Unplug the solar panel** before fitting the battery, now and every time.
   With the panel connected, a battery plugged in backwards can destroy the
   board.
5. **Firmware.** [Install it](setup.md#install-the-firmware) at the desk with
   the battery plugged in, as USB doesn't power the board. A USB plug wider than
   14 mm may not fit beside the BATT TEMP plug: use a slimmer cable, or unplug
   BATT TEMP while you install, then plug it back in. If a new battery gives
   nothing, power the solar terminal once, from the panel or a 5 V supply, with
   the battery already in the right way round. The USB socket can't be reached
   once the board is in the box; later updates go over WiFi. Unplug the solar
   terminal, then the battery.
6. **Cradle.** Push the cable tie through the channel under the cradle. Lay the
   battery in and bring all its leads out at the end nearest the wall with the
   vent. Pull the tie tight with its head beside the battery, not on top.
7. **Board.** Trim anything sticking out under it to 2 mm, as the battery sits
   only 5 mm below. Lower it onto the four posts, clear of the battery's leads,
   and screw it down with four M3 x 10 screws. Put the silica gel in its tray by
   the left wall.
8. **Cables.** If the solar lead is two separate wires, gather them in 30-40 mm of
   adhesive-lined heatshrink where they pass through the gland, so it seals round
   them. Thread the solar, hive and load cell cables through their glands
   and screw them into their plugs. Leave each enough slack inside to pull its
   plug straight out. The board lists the wire colours; the load cell cable's
   are also under [Wiring](#wiring).
9. **Power.** Plug in the battery, the beads, then the hive and load cell
   cables, and the solar panel last.
10. **Lid.** Tighten the glands, lay the O-ring in its groove and screw the lid
    down.

To change the battery, unplug the solar panel, then every other plug, and undo
the board's four screws.

### Putting the hive board in its cap

Do this once the cable is soldered on, and the board is coated and has its acoustic vent.

1. Trim the wires to 1.4 mm or less above the board, or they hold the cap up.
2. Put the cable tie through its two slots with the head underneath, below the cable. There is no
   room for it on top or beside the cable. Trim its tail.
3. Hold the cap upside down. Slide the board's far edge, opposite the cable, under the wide hook,
   push it hard against that wall, then press the cable's edge down past the two small hooks. The
   cable passes between them.
4. Slide the mesh frame into the slot in the end of the cap, mesh outwards, until it clicks. To take
   it out, squeeze the two arms that stick out of the slot and pull.

![Hive board in its cap from below, with the mesh frame fitted](../case/images/hive-underside.png)
