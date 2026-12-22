# Four load cells joined at the platform

## Context

The scale is four 50 kg half-bridge load cells, which have to be joined into one bridge for the main
board's ADC. Each load cell has three thin, unsheathed leads about 380 mm long. They are too short
to reach a main box that can be got at, too thin to splice neatly, and twelve of them won't fit the
main box's one load cell gland. In practice the load cells ended up under lengths of 2x4 beneath the
paver, which was wonky.

The other ways of weighing the hive are compared in
[Ways to weigh the hive](../research/scale-options.md). Only changes in weight
matter, and a swarm must show within a reading or two.

## Decision

- **Load cells:** keep four 50 kg half-bridge load cells. They sit frame down in printed cups on two
  2x4 sleepers laid flat on the besser blocks, which are usually hollow: a cup on a corner would
  hang over a core. Printed pads, screwed under two 2x4 rails, press on their domes, and the paver
  lies on the rails. The cups and pads are PLA, the only filament the builder has. They carry the
  hive all year and PLA creeps, so the 1 mm gap between pad and cup (below) is checked at each
  inspection: once it closes, part of the load bypasses the load cells and the weight reads low with
  no other sign.
- **Joining them:** a SparkFun Load Sensor Combinator beside the load cells, in a printed box on the
  blocks. It joins the outer wires like to like into one full Wheatstone bridge. Like must join
  like: within a load cell the two outer halves change in opposite directions under load, so joining
  unlike wires cancels in every arm.
- **Sealing the junction box:** it seals the way the main box does, with an O-ring under a
  screwed-down lid, cable glands and an ePTFE vent, so it can be opened again. Each side's two load
  cells share a PG7 gland, their six leads gathered into a round bundle by adhesive-lined
  heatshrink. Potting it was cheaper and smaller, but permanent. A gland per load cell needs a
  bigger box, and all four load cells through one gland needs leads longer than many load cells
  have.
- **To the main box:** one Cat5e or Cat6 cable through the existing load cell
  gland, with excitation on one twisted pair, signal on another, and the temperature
  probes (ADR 0010) on the other two. It lands on one 8-way terminal (ADR 0004), each pair on
  neighbouring screws:

  | Position | Colour | Conductor |
  |---|---|---|
  | 1 | blue | E+ |
  | 2 | white-blue | E− |
  | 3 | orange | S+ |
  | 4 | white-orange | S− |
  | 5 | white-brown | 3V3, switched sensor supply |
  | 6 | brown | ambient probe data |
  | 7 | white-green | GND |
  | 8 | green | load cell probe data |

  The order is chosen against the hive cable's (ADR 0012), so that swapping the two plugs does no
  damage. Keep them in step.
- **Height:** the main box stands on the blocks under the paver, at least 5 mm
  clear of it; on solid blocks without sleepers the cups are raised to keep that
  gap. With sleepers the scale adds 92 mm.
- **Weighed and unweighed sides:** only the load cells join them. The junction box, main box and
  load cell leads all sit on the unweighed side. The pads stop 1 mm above the cups, which also stops
  the rails sliding off.

## Alternatives considered

- **A single-point load cell rated for the paver**, such as a Bosche H30A or Zemic L6G: steadier and
  better documented, and what other beehive projects use. It costs A$100-130 for an unbranded or
  hard-to-buy load cell, or A$707 for a genuine L6G here, and it adds about 180 mm under the paver.
- **Two single-point load cells, one per side:** the widest base side to side, for A$95-125 and 102
  mm, with two load cells to line up and a junction box anyway.
- **A platform scale with its display removed:** A$68-160, but made for indoors, with no IP rating
  and a load cell nobody could identify.
- **Extending each load cell's leads to the main box:** twelve joints in four places, and four
  cables that won't fit one gland.
- **A junction board of our own from JLCPCB:** a few dollars cheaper, but a third
  KiCad project to maintain, and it would wait for the main board's order.

## Consequences

- New parts cost about A$10, as the load cells are already owned.
- The load cells drift with temperature: 0.3-1% of full scale per 10 °C on zero, by their
  datasheets, or up to about 2 kg across four load cells over a 10 °C swing if they all drift the
  same way. A swarm leaves in minutes and still shows as a step. Day-to-day changes are best
  compared at the same time of day.
- Cheap load cells creep, so a reading can wander for a while after an inspection.
- The pad's 1 mm stop is a backstop against crushing a load cell, not a calibrated overload limit:
  the load cells' deflection at full load isn't published.
- A failed load cell or bad joint is fixed by opening the junction box, and the probes and cables
  can be replaced the same way.
- The sealed junction box is bigger than a potted one would be, and the load cells' leads must be a
  little longer to reach its side glands, as [Building](../building.md#scale) gives.
- The main board can't join the load cells itself, so every build needs a junction board.
