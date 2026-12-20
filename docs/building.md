# Building

The monitor is two PCBs that JLCPCB makes and assembles, and parts you buy and
fit yourself.

- **Main board** sits in a sealed box under the hive with the battery. It holds
  the ESP32-S3, the load cell, solar and battery connections, the charger and
  power monitors.
- **Hive board** lies flat on the centre top bars of the brood box under a
  printed cap ([ADR 0007](adr/0007-hive-sensors-on-the-centre-top-bars.md)). It
  holds the microphone and the temperature and humidity sensor.
- A network cable joins them. It carries power and sensor signals, not
  Ethernet.

> **Not ready to order yet.** Both boards are being designed again from
> scratch, from the decisions in [`adr/`](adr/), and the enclosures will follow
> them. Where this guide describes the boards, their connectors or the battery,
> it describes the previous design and will change. The stripboard build on the
> [`stripboard`](https://github.com/johnf/esphome-beehive/tree/stripboard)
> branch is the one that has been deployed.

## Parts

| Part | Qty | Notes |
|------|-----|-------|
| Main board, assembled | 1 | Being redesigned |
| Hive board, assembled | 1 | Being redesigned |
| Single-cell (1S) 3.7 V LiPo pouch, 2000 mAh or more, JST-PH 2-way lead | 1 | Sized to fit the main box. e.g. [Core Electronics 2000mAh](https://core-electronics.com.au/polymer-lithium-ion-battery-2000mah-38459.html). See [Battery and panel](#battery-and-panel) |
| Solar panel, 6 V nominal, 3 W, bare leads | 1 | Or several 6 V panels in parallel adding up to about 3 W, never in series. See [Battery and panel](#battery-and-panel) |
| 50 kg half-bridge load cell, three leads | 4 | 34 × 34 mm, such as the SC902, with leads of at least 360 mm. See [Scale](#scale) |
| [SparkFun Load Sensor Combinator](https://www.sparkfun.com/products/13878) v1.1 (BOB-13878) | 1 | Joins the four cells. e.g. [Core Electronics](https://core-electronics.com.au/sparkfun-load-sensor-combinator-ver-1-1.html) |
| Cat5e or Cat6 cable, 1-2 m, and two RJ45 plugs | 1 | Hive cable. Any straight-through wiring |
| Cat5e or Cat6 cable, about 1 m | 1 | Load cell cable, from the junction box to the main box. An offcut will do, or cable sold by the metre at Jaycar or Altronics |
| Waterproof DS18B20 temperature probe, 6 mm stainless tube up to 50 mm long, 1 m lead | 2 | See [Temperature probes](#temperature-probes) |
| 2x4 (90 × 35 mm) timber | 2 at 600 mm, 2 at 580 mm | Rails under the paver, and sleepers on the blocks |
| Countersunk wood screws, 4 × 30 mm, stainless or galvanised | 8 | Pads to rails |
| Pan-head wood screws, 4 × 20 mm, stainless or galvanised | 8 | Cups to sleepers |
| Case parts and hardware | | See [Case](#case) |

## Battery and panel

The power design is the same for every build: only the battery's capacity and
the panel's size change. The device uses about 180 mAh a day.

**In Sydney**, or anywhere with a similar Australian climate, use a 6 V 3 W
panel and a 2000 mAh battery. The battery runs the device for about 8 days with
no sun. After a longer sunless spell, perhaps once or twice a year, charge it by
hand. [ADR 0003](adr/0003-power-architecture.md#sizing) has the reasons and the
numbers.

**Elsewhere**, size both from your winter:

- **Battery:** capacity in mAh ≥ days without sun × 180 ÷ 0.7, because only
  about 70% of a cell's rating is usable. For 7 days that is 1800 mAh; for 14
  days, 3600 mAh.
- **Panel:** on an average winter day at your site, the panel should deliver at
  least twice the day's use, 360 mAh. A 1 W panel in direct sun gives about
  115 mA, and each extra watt adds about as much again, up to the charger's
  475 mA limit.

**Limits:**

- **Panels must be 6 V nominal**, which is what the charger is set up for. For
  more power, use a bigger 6 V panel or several in parallel, never in series.
- **The charger supplies at most about 475 mA**, which a panel of about 4 W
  reaches in full sun. A bigger panel adds nothing in full sun, only on dull
  days and at shaded sites.
- **Use a cell of 2000 mAh or more.** The 7-day target needs 1800 mAh, and
  2000 mAh is the nearest common size. Below about 1000 mAh the charger fills a
  cell faster than 0.5C.
- **The battery must fit the main box.** Today's box takes the 2000 mAh cell;
  the redesigned enclosure will make room for a bigger one.
- **The charger heats the box.** In full sun it turns about 0.45 W into heat
  beside the battery with a 3 W panel, and up to 0.6 W at its limit. See
  [#16](https://github.com/johnf/esphome-beehive/issues/16) on battery
  temperature.

## Ordering the boards

CI exports each board's schematic PDF and parts list whenever the boards change. Every part
carries its LCSC number so JLCPCB can assemble it, through-hole parts included.
The Gerbers and placement files, and the steps for placing the order, will be
added here once the first boards are ordered.

## Assembly

1. **Hive cable.** An RJ45 plug won't pass through a cable gland, so thread the
   cable through the main box gland first and crimp that end afterwards. Plug
   it into the jacks marked NOT ETHERNET on each board. Never plug a network
   device into either jack: they carry 3.3 V.
2. **Load cells.** Build the [scale](#scale) first. Thread the load cell cable
   through the load cell gland and screw its four wires into the red position
   (pin 1) of CELL 1 to CELL 4, as the [wiring table](#wiring) shows. Leave the
   white and black positions empty.
3. **Solar panel.** Screw its leads into the solar terminal, matching the
   silkscreen polarity. The input is protected against reversal, so a mistake
   does no harm, but nothing charges.
4. **Battery.** Plug the battery in last.

Then [set up the firmware](setup.md).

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

| Junction board pad | Signal | Cat5e/Cat6 wire (T568B colours) | Main board |
|---|---|---|---|
| RED (E+) | Excitation + | Blue | CELL 1, red position |
| WHT (A−) | Signal − | White-orange | CELL 2, red position |
| BLK (E−) | Excitation − | White-blue | CELL 3, red position |
| GRN (A+) | Signal + | Orange | CELL 4, red position |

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

| Probe lead | Signal | Cat5e/Cat6 wire (T568B colours) |
|---|---|---|
| Load cell probe data | 1-Wire data, load cell | Green |
| Load cell probe GND, ambient probe GND | Ground | White-green |
| Ambient probe data | 1-Wire data, ambient | Brown |
| Load cell probe VDD, ambient probe VDD | 3.3 V | White-brown |

Each probe has its own data line, so there are no probe addresses to set up.
At the main box, these four wires go to a probe terminal that comes with the
main board's redesign; until then, leave them insulated and coiled in the box.

## Case

`case/beehive-case.scad` is a parametric OpenSCAD model of the main box, with
exported STLs in `case/stl/`. The [scale](#scale)'s junction box, in
`case/scale.scad`, seals the same way.

> The main box was designed around the stripboards. It will be redesigned
> around the new main board, and printed before the boards are ordered. The
> hive board's cap, cable clip and notch parts
> ([ADR 0007](adr/0007-hive-sensors-on-the-centre-top-bars.md)) are not modelled
> yet.

![Assembly](../case/images/assembly.png)

**Main box** sits under the hive and holds the main board and battery. Cables
enter through two PG9 glands and a PG7 on one long wall; an M12 ePTFE vent on
the end wall lets it breathe without leaving a gap for ants. A 2.4 mm O-ring
sits in a groove in the rim. The lid closes flush on the rim, which squeezes the
ring 25%, and screws into heat-set inserts in eight lugs. A skirt under the lid
locates it inside the walls, and a lip around its edge stiffens it and keeps
rain off the rim.

![Seal cross-section](../case/images/seal-section.png)

The seal is a 155 mm OD x 2.4 mm nitrile O-ring (about 150 mm ID). It stretches
about 2% to fit the groove, whose centre line is 488 mm (`groove_len`). A larger
2.4 mm ring or cord also works: cut it to 488 mm and butt-join the ends with
cyanoacrylate.

**Junction box** stands on the blocks under the paver and holds the junction
board. It is about 92 x 65 mm and 58 mm tall with its lid, and has the main
box's rim, O-ring groove, lugs and lid. The lid screws down at six lugs, set
high enough to clear the glands. Each side wall has a PG7 gland for that side's
two cells; the back wall has a PG9 for the load cell cable between a PG7 for
each temperature probe; the front wall has an M12 ePTFE vent. Its O-ring is
98 mm OD x 2.4 mm (about 93 mm ID), on a groove whose centre line is 305 mm, or
2.4 mm cord cut to 305 mm.

### Printing

Print in PLA, except `cell_cup` and `cell_pad`, which carry the hive all year:
print those in PETG, because PLA creeps under a constant load in summer heat.
Print the parts that go inside the hive (the cap, keeper, clip and notch blank)
in food-safe PLA. PLA boxes are cheap to reprint: in summer heat their lid lugs
slowly relax and the O-ring loses its squeeze, so check the lid still seats
firmly when you inspect the hive, and reprint the box if it doesn't.
Start from the Bambu Lab A1 mini 0.20 mm Standard profile with
4 wall loops, 35% infill and no brim (`box` and `lid` are 175 mm long on a
180 mm bed). Iron the top surface of `lid` and `junction_lid`, which is their sealing
face. Print `lid`, `junction_lid` and `cell_pad` as exported (outside face down). Press the heat-set inserts
into the lid lugs, board posts and clamp towers with a soldering iron before
assembly, flush or just below the surface; the lid must sit flat on the lugs.

| Part | Qty |
| ---- | --- |
| `box`, `lid`, `junction_box`, `junction_lid` | 1 each |
| `clamp` | 2 |
| `foot` (glue into the floor) | 4 |
| `cell_cup`, `cell_pad` | 4 each |
| PG9 cable gland, 4-8 mm (load cell cable at both ends, hive cable) | 3 |
| PG7 cable gland, 3-6.5 mm (solar, cell leads, temperature probes) | 5 |
| M12 ePTFE breather vent | 2 |
| M3 x 10 socket head cap screw, stainless | 18 |
| M3 x 5.7 mm heat-set insert, 4.0 mm hole (e.g. ruthex) | 18 |
| O-ring, 155 mm OD x 2.4 mm, nitrile (main box) | 1 |
| O-ring, 98 mm OD x 2.4 mm, nitrile (junction box) | 1 |
| Adhesive-lined heatshrink, about 6 mm before shrinking (solar pair, two cell bundles) | 3 |
| Silica gel sachet | 1 |
| Removable double-sided mounting strip (battery to floor, e.g. 3M Command) | 1 |
