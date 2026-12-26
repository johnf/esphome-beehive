# Hive sensors on the centre top bars

## Context

The hive board sat in a vented housing on the mesh floor, about 200 mm below the
brood. In the only study that compared positions, only sensors over the centre
of the top bars tracked colony strength, and the modulation method `bee_audio`
follows was built on recordings made on top of the central frame. But a flat
excluder leaves about 6.4 mm above the top bars, and ten frames pushed together
leave an 8-10 mm gap between them, which the previous 39 × 36 mm board with
its 13 mm RJ45 jack fit neither. The evidence is in
[Hive sensor placement](../research/hive-sensor-placement.md).

## Decision

- **Position:** the SHT40 and microphone sit over the gap between the two
  centre top bars, at the centre of the brood box, under the queen excluder.
- **Board:** 40 × 30 mm of 1.6 mm FR4, lying flat across the two centre top bars. Keep the full
  size: 40 mm rests about 15 mm on each bar, so the cable doesn't tip it, and leaves the gaps on
  either side open for bees; 30 mm fits the cable tie, pads, microphone and SHT40 in a line along
  the gap. The cable leaves from the middle of one 40 mm edge, along the gap. The board has two
  layers. The top side carries parts at most 1.6 mm tall and no connectors. The tallest are the ESD
  arrays, up to 1.45 mm before solder (ADR 0012). The underside carries no parts. The microphone
  listens through a sound hole in the board, and air reaches the SHT40 through two slots beside it,
  all inside the narrowest gap of 8 mm.
- **Assembly:** JLCPCB's Economic service, which fits parts on one side only and offers ENIG only on
  1.6 mm boards. That is why every part is on top and the board isn't thinner. Rejected:
  - Standard, with a 1.0 mm board and the SHT40 underneath: the cap would be 0.6 mm lower and the
    SHT40 would sit in the gap's air, but boards under 70 × 70 mm need a panel. JLCPCB quoted A$225
    for a panel order with eight boards assembled, against A$66 on Economic for two, without the
    SHT40, which was still underneath (27 December 2026).
- **Finish:** ENIG, gold over nickel. Its flat pads suit the microphone, which has to
  seal around its sound hole where the board can't be coated. Rejected:
  - Lead-free HASL: about US$16 less an order (JLCPCB, 22 December 2026), but its
    pads are uneven.
  - Leaded HASL: the board sits in the brood box.
- **Cover:** a printed cap with a 1 mm top over the board, and mesh across the strip underneath.
  Board, parts and cap are 4.2 mm above the top bars. The queen excluder may rest on the cap,
  because the board is small enough for bees to go round. The limit is that the cap never lifts the
  excluder off the rim: at most 5 mm, the smallest top bee space expected.
- **Cable:** Cat5e soldered to pads near one edge of the board and held by a
  cable tie through the board (ADR 0012), with no connector at the hive end.
  Everything under the board, the tie included, fits an 8 mm gap.
  The cable lies in the gap between the two centre top bars, held up halfway by a printed ring clip, and leaves through a U notch
  cut down from the rim of the back wall, 7 mm wide and 14 mm deep, under a
  printed keeper. A printed blank fills the notch when there is no cable.

A long board standing in the gap was rejected as costly, brittle and awkward
to park, and pulling it out through a hole in the wall would crush bees
unseen. A pod under the excluder needs a framed excluder on every hive. A tab
with a ribbon over the rim puts the ribbon in the joint the hive tool prises
open. A notch beat a drilled hole because the cable lifts in and out.

## Consequences

- At each inspection the beekeeper takes the excluder off, lifts out the
  keeper, and lifts the board and cable out together to hang over the back
  wall.
- Every hive box with a sensor needs the notch cut in its back wall.
- The design relies on standard dimensions, untested in a hive: ten frames
  pushed together, 25-27 mm top bars and about 6.4 mm of top bee space. A box
  with less than the cap's height can take shallow rebates in the two centre top
  bars.
- Bees will glue the cap to an excluder that rests on it or sits just above it,
  so the beekeeper frees the cap before lifting the excluder away, or the board
  and cable come up with it.
- The board comes out for every varroa treatment: acid and thymol vapours
  attack the SHT40, the microphone and the joints, and treatments sit on the
  top bars or between the frames where the board and cable lie.
- Bees will propolise the cap, the mesh and the cable in the gap, and may build
  comb along the cable.
- A damaged hive cable means resoldering the board's cable at the bench, not
  swapping a patch lead.
- The floor housing, `hive_base` and `hive_lid`, is replaced by the cap, keeper,
  blank and clip.
