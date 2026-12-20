# To do

## Before ordering

- [ ] Replace the RJ45 jack (J1 on both boards, Amphenol RJHSE5380): no stock at LCSC or JLCPCB
      in December 2026. Pick a right-angle jack JLCPCB stocks, then check which way it opens,
      against its drawing.
- [ ] Pre-order the SHT40-AD1F: JLCPCB's stock is already claimed by back orders.
- [ ] Main board: replace Q1 (AO3401A) with a series rectifier diode, and add a BSS138 pair
      gated by LDO2 to isolate the sensor side of the I2C bus, moving R8/R9 to that side
      (ADR 0003).
- [ ] Confirm the FS8205A (Q2, C908265) SOT-23-6 pinout against the Fuxinsemi datasheet.
- [ ] Buy 10 ICS-43434 with the first order, and check LCSC stock before each order
      (ADR 0005).
- [ ] Check the Dorabo 3.5 mm terminal blocks (J4, J6-J9) against the Phoenix MC footprint: hole
      positions and pin 1. Add their mating plugs to the order.
- [ ] Add an `LCSC` column to the BOM export, so JLCPCB can match every part.
- [ ] Design the enclosures in OpenSCAD and print them before ordering, so the board outlines,
      mounting holes and connector positions are proven against a real case. Export Edge.Cuts as
      DXF.
  - Main case: the cable glands, the RJ45 just behind its gland, the terminal blocks reachable,
    the battery and the FeatherS3D's USB port.
  - Hive case: bee-proof. Bees propolise any gap they can reach, so it is sealed apart from a
    membrane vent over the microphone port and an air path to the SHT40. The board mounts face
    down with the microphone port facing up. The patch lead enters through a sealed gland or
    boot, and no gap reaches the size of a bee.
- [ ] Get a JLCPCB quote and order both boards: 2 layers, tented vias, and a cheaper shipping
      option than DHL. Compare two orders with one panelled order first (see
      `docs/adr/0006-one-kicad-project-per-board.md`).

## Clean-up

- [ ] Remove `fritzing/`, replace the `circuit` skill, and drop the README's stripboard sections.
- [ ] Point the RJHSE5380 footprint's 3D model at `RJ45_Amphenol_RJHSE538X.step`, as KiCad 10
      doesn't ship the 5380 model. Moot if the jack changes.
