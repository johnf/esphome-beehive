# Single load cell scale

Status: Proposed

## Context

The scale is four 50 kg half-bridge load cells, joined into one bridge by the
main board ([ADR 0004](0004-connectors.md)). They were meant to sit one under
each foot of the hive stand, but their leads are short, thin and hard to
extend, so in practice they sit under lengths of 2x4 beneath the 600 × 600 mm
concrete paver the hive stands on, which is wonky. The
[potential future design](../potential-future-design.md#33-weight) also argues
that cheap cells drift too much with temperature to show the daily nectar
flow, and proposes one certified single-point cell instead.

The hive is a 10-frame Langstroth with a Flow super, its window at the back.
Its paver rests on three besser blocks: seen from the back, one with its long
side facing the back, and behind it two side by side with their short sides
facing the back. Everything is to fit under the paver, with the main box beside
the cell.

`case/scale.scad` models the result. Nothing in it is printed.

![Assembly, from the back](../../case/images/scale-assembly.png)

## Decision

Weigh the whole hive, paver included, on one Zemic L6G-C3-200kg single-point
load cell between two frames of 2x4, under the paver.

![Exploded](../../case/images/scale-exploded.png)

- **Base frame, not weighed:** two 2x4 rails laid flat on the blocks, front to
  back at 280 mm centres, with two flat cross-members between them: one under
  the cell's fixed end, one at the back for the main box. Everything rests
  directly on the blocks.
- **Load cell:** front to back under the centre of the paver, its cable end
  (the fixed end, tapped from below) at the back, its load end (the arrow,
  tapped from above) at the front. Each end bolts to a 10 mm steel spacer
  plate with four countersunk M8 bolts. No bolt goes into timber.
- **Plates:** the hive's weight sits in front of the fixed end and behind the
  load end, so the cell levers each plate up at its end away from the cell.
  The base plate runs right across both base rails and is held by four M10
  coach screws into the rails' faces, two at that far end; the cross-member
  under it is only a packer. The top plate takes two M10 coach screws up into
  the top cross-member, at its far end.
- **Top frame, weighed:** one flat cross-member on the front plate, and two
  rails laid flat on it, directly above the base rails. The paver sits on the
  rails.
- **Overload stops:** a short upright 2x4 post on each end of each base rail,
  with an M10 hex coach screw in its top set 1 mm under the top rail.
- **Main box:** on the rear cross-member, its glands facing the back where
  they can be reached. The load cell lead and the solar lead stay on the
  unweighed side. Only the hive cable crosses the weighing gap, in a slack
  loop.
- **Blocks:** leave the two front blocks touching, as they are now.

![Plan, top frame see-through](../../case/images/scale-plan.png)

![Section through the cell](../../case/images/scale-section.png)

### Height

The scale adds 190 mm between the blocks and the paver: the base frame
(35 mm), two plates (20 mm), the cell (65 mm), and the top cross-member and
rails (70 mm). The paver top ends up 420 mm off the ground. Laying the 2x4 on
edge would make the frames stiffer but add about 165 mm.

### Parts

| Part | Qty | Rough cost (A$) |
|---|---|---|
| Zemic L6G-C3-200kg, 6-wire, 3 m cable | 1 | 70-110 |
| Steel flat bar 75 × 10 mm, cut into 370 mm and 140 mm plates | 510 mm | 20-35 |
| M8 × 25 countersunk bolts | 8 | 5 |
| M10 × 40 hex coach screws and washers (plates to timber) | 6 | 5 |
| M10 × 50 hex coach screws (stops) | 4 | 5 |
| 75 mm and 100 mm treated pine screws | 20 | 5 |
| H3 treated pine 90 × 35 mm, about 3.5 m | | on hand |
| Exterior paint or oil for the timber | | on hand |
| Penetrating siloxane sealer for the paver | 1 L | 30-40 |
| DS18B20 waterproof probe, thermal pad and UV-stable cable ties | 1 | 10 |

About A$145-210 new, against roughly A$10 for four half-bridge cells.

### Build steps

1. Cut the timber: base rails 2 × 560 mm, base cross-members 2 × 190 mm, top
   cross-member 370 mm, top rails 2 × 600 mm, stop posts 4 × 109 mm. Paint
   every face, ends included, and let it dry.
2. Screw a stop post upright on each end of each base rail, from below, and
   drive a coach screw into its top. Do this first: the blocks cover the
   rails' undersides once they are laid.
3. Lay the base rails flat on the blocks, 280 mm apart between centres, and
   screw the two cross-members between them through the rails: one centred
   82 mm behind the paver's centre line, under where the cell's back end will
   be, and one centred 220 mm behind it, for the main box.
4. Mark each plate from the cell: clamp it centred across one end, with
   32 mm of plate past the cell's end, and mark through the four M8 holes
   with a transfer punch (30 mm apart across, 7 mm and 26 mm in from the end).
   Drill them 8.5 mm and countersink them on the side away from the cell.
   Drill 10.5 mm holes for the coach screws: on the 370 mm base plate, over
   each rail's centre line, one in the middle of the 32 mm overhang and one
   12 mm in from the other edge; on the 140 mm top plate, 55 mm either side
   of centre in the middle of the overhang.
5. Bolt the long plate to the cell's cable end from below, and the short plate
   to the arrow end from above, at the 20 Nm the data sheet gives.
6. Stand the long plate across the base rails, over the cross-member, with the
   arrow pointing down and towards the entrance. Screw it into the rails.
   Check the cell's middle clears the timber.
7. Screw the top cross-member onto the short plate from below, then screw the
   top rails onto it, directly above the base rails.
8. Seal the paver, top, bottom and edges, as the sealer's label says, and let
   it cure. Centre it on the top rails.
9. Tie the DS18B20 probe to the side of the cell's fixed (cable) end with a
   thermal pad under it, out of the sun, and run its lead along the cell's
   own cable. Nothing from the probe may touch the load end or the top frame.
10. Put the main box on the rear cross-member, glands to the back, and strap
    it down. Shorten the cell's lead to reach the box, or coil the spare:
    with the sense leads joined at the terminal (below), either is fine.
11. Run the hive cable with a loose loop between the box and the hive, tied
    to the base frame at one end and the hive at the other, touching nothing
    in between.
12. Put the hive on. With the full load on, turn each stop screw up until a
    1 mm packer just slides between its head and the top rail.
13. [Calibrate](../setup.md#calibrate-the-scale).

Keep the gap round the top frame clear: leaves, mud wasp nests, snails or
grass bridging it take weight off the cell.

## Weighing errors

### Water

The paver is on the weighed side. A 600 × 600 × 40 mm concrete paver weighs
about 33 kg, and concrete pavers take up roughly 4-6% of their weight in water
when saturated, so 1.5-2 kg after a soaking rain, lost again over the
following days. The hive shelters most of its top. A penetrating siloxane
sealer typically cuts water uptake by 80-90%, leaving about 150-400 g. These
are estimates from typical figures; weighing the paver dry and after a
soaking would settle it.

The top frame holds about 1.6 m of 2x4, about 2.5 kg of pine. Sheltered under
the paver and painted, its moisture might swing ±2% over weeks, about ±50 g,
and much less within a day. The base frame's swelling isn't weighed.

The hive's own boxes are the bigger timber error: about 15-20 kg of pine out
in the rain, where 1% moisture is 150-200 g. Even sealed, the paver remains
the scale's largest water error after the hive itself, so the dashboard
should mark rain periods, as the potential future design proposes.

### Temperature

From the L6G data sheet (C3 class): zero drifts up to ±0.020% of 200 kg per
10 °C, ±40 g, and sensitivity up to ±0.0175% per 10 °C, about ±24 g at the
137 kg the cell carries with a full hive and the paver. A cell in shade under
the paver might swing 10-15 °C a day, so up to about ±100 g raw, which a
per-unit linear fit of weight against cell temperature should halve or
better. The cell's compensated range is -10 to +40 °C.

That needs the cell's own temperature:

- **DS18B20 bolted to the cell body:** measures the 1.7 kg aluminium body
  itself, to 0.0625 °C resolution, and ESPHome supports it natively
  (`dallas_temp`). It needs a board change (below).
- **The NAU7802's on-chip sensor:** needs no wiring, but it measures the chip,
  inside the main box on the board, which warms when the board wakes and
  follows the air with a different lag from the cell. ESPHome's `nau7802`
  component doesn't expose it either, so it would need custom code.

Use the DS18B20.

### Load position and overload

A single-point cell is built to read the same wherever the load sits on a
platform up to its rated size, and the L6G is rated for 600 × 600 mm, the
paver's size. Its eccentric loading error is ±0.002% of the load per
centimetre off centre, about 20 g for a 100 kg hive 10 cm off centre, and
constant once the hive is placed.

The cell carries about 37 kg of paver, frame and plate before the hive, so a
100 kg hive leaves it at 137 kg of its 200 kg rating, with safe overload at
240 kg. That margin covers a beekeeper leaning on the hive or a super
dropped onto it. The data sheet doesn't give the cell's deflection at
capacity. Cells this size typically deflect a few tenths of a millimetre, so
a 1 mm stop gap mainly guards against tipping and side loads. Measure the
deflection when the scale is first loaded, and close the gap to about twice
that if it is much smaller. Swelling in the top cross-member opens the gap by
a few tenths of a millimetre.

The top rails are fixed only at the cross-member over the cell's front end,
and the hive's weight sits about 80 mm behind it, so the rails' back ends sag
about 0.6 mm under a full hive, and timber creeps under a steady load. The
stops are set with the hive on, so this only narrows the back gaps over
time: check them each season.

The 40 mm paver bridges the top rails easily: with a full hive, the bending
stress in it is about 1 MPa, against a tensile strength of several MPa, and
it deflects well under 0.1 mm.

### Weighing one end only

The other shape considered: the front of the hive on the cell, the back on
fixed 2x4 supports. The cell then reads the weight times the distance of the
centre of mass from the back support, divided by the hive's length, and
calibration assumes that centre stays put. It doesn't. In a Langstroth box
the frames run front to back and bees tend to store honey towards the back,
away from the entrance. With supports 505 mm apart:

- a 2 kg nectar day centred 50 mm behind the middle reads 1.6 kg, 400 g low;
- 20 kg of honey centred in the back third reads about 7 kg, 13 kg low.

Against a target of ±50 g, that rules it out, so it isn't modelled.

### Front blocks

Pulling the two front blocks apart (`front_block_gap`) gains nothing: the
frame bears on the blocks only through the base rails, whose outer edges stay
370 mm apart, so the base it would tip about doesn't widen. It would also
leave the cross-member under the cell over the gap. Leave them touching.

## Main board

**Nothing has to change for the cell.** Pin 1 (the red lead's position) of the
four CELL terminals carries a bridge corner, and the ring pins only join the
half-bridges. A 6-wire full-bridge cell wires to pin 1 of each terminal, with
the ring pins left empty:

| Terminal | Pin 1 net | L6G leads |
|---|---|---|
| CELL 1 | AVDD, excitation + | Red (input +) and blue (sense +) |
| CELL 2 | VIN1N, signal − | White (output −) |
| CELL 3 | GND, excitation − | Black (input −), yellow (sense −) and the shield |
| CELL 4 | VIN1P, signal + | Green (output +) |

Joining the sense leads to excitation at the terminal leaves the 3 m cable's
resistance in the excitation path: about 0.12% of span, drifting with the
copper's temperature by roughly 0.5 g per °C at 100 kg. Small, but shortening
the cable would reduce it further.

So the board keeps serving both scales, and builders can choose either.
Replacing the four terminals with one 6-way terminal would be tidier for the
single cell, but would drop the four-cell build, so don't.

**One change for temperature, before ordering:** a 3-way terminal (3V3,
data, GND) for the DS18B20, with a 4.7 kΩ pull-up to 3V3, on a free Feather
GPIO, powered from the switched sensor rail. The main box's load cell gland
then carries two cables (5.9 mm and about 4 mm), so it needs a two-hole seal
insert.

The firmware, the building docs and the README follow in their own issues if
this is adopted.

## Consequences

- One certified cell instead of four cheap ones: a single drift source that
  can be fitted and compensated, at roughly A$135-200 more per hive.
- The hive sits 190 mm higher than on the blocks and paver alone.
- No more wonky stand: the paver bears on two rails over one cell, with stops
  at the corners.
- The paver's water is weighed, so sealing it is part of the build.
- The main board order doesn't wait on this decision, apart from the
  temperature probe's terminal.

## Recommendation

Adopt the single-cell scale. It removes the wonky stand, replaces four drift
sources that can't be told apart with one certified cell that can be
compensated, and fits under the paver with the main box beside it. It costs
roughly A$135-200 more per hive and 190 mm of height, and needs no change to
the main board except a terminal for the temperature probe, which is worth
adding before the board is ordered.
