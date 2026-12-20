# One KiCad project per board

## Context

The monitor has two boards joined by the hive cable: the main board under the
hive and the hive board inside it. A KiCad project holds one schematic and one
board, so both boards fit in one project only if they are drawn side by side on
a single PCB and broken apart after manufacture.

## Decision

Each board has its own project, `kicad/main/` and `kicad/hive/`, sharing the
symbols, footprints and 3D models in `kicad/lib/`. Update PCB from Schematic,
the schematic-parity check in DRC, and the BOM and position exports all work
on one board per project, and each board can be sized and ordered in its own
quantity.

One project with both boards on a panel would put the two boards in a single
JLCPCB order, which could save a second assembly setup fee. That needs
breakaway tabs or V-cuts, gives the same number of each board, and mixes both
boards' parts in one BOM.

**Revisit this closer to production.** Once the boards are quoted, compare two
orders against one panelled order, or ask JLCPCB to panelise the two designs.

## Consequences

- Each board is a separate JLCPCB order, with its own Gerbers, BOM and
  position file.
- A change to the hive cable means editing both schematics, and nothing checks
  that their RJ45 pinouts still match.
