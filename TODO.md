# To do

## PCB

- [ ] Check that the main board's RJ45 socket (J1, Amphenol RJHSE5380) opens towards the top
      edge, against a JLCPCB photo or the real part. The layout assumes it does.
- [ ] Add an `LCSC` column to the BOM export, so JLCPCB can match every part.
- [ ] Get a JLCPCB quote and order both boards: 2 layers, tented vias, and a cheaper shipping
      option than DHL. Compare two orders with one panelled order first (see
      `docs/adr/0006-one-kicad-project-per-board.md`).

## Clean-up and enclosure

- [ ] Remove `fritzing/`, replace the `circuit` skill, and drop the README's stripboard sections.
- [ ] Redesign the case around the PCB outlines: export Edge.Cuts as DXF into OpenSCAD. The hive
      board mounts face down with the microphone port facing up, under an acoustic vent.
