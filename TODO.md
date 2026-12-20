# To do

## Before ordering

- [ ] Check every part's stock at JLCPCB before committing to it. The Amphenol RJHSE5380 RJ45 jack
      had none at LCSC or JLCPCB in December 2026.
- [ ] Pre-order the SHT40-AD1F: JLCPCB's stock is already claimed by back orders.
- [ ] Add an `LCSC` column to the BOM export, so JLCPCB can match every part.
- [ ] Redesign the main box in OpenSCAD around the new main board and print it before ordering, so
      the board outline, mounting holes and connector positions are proven against a real case.
      Export Edge.Cuts as DXF. Check the cable glands, the RJ45 just behind its gland, the terminal
      blocks reachable, the battery, the USB-C socket and the module's antenna.
- [ ] Get a JLCPCB quote and order both boards: 2 layers, tented vias, and a cheaper shipping
      option than DHL. Compare two orders with one panelled order first (see
      `docs/adr/0006-one-kicad-project-per-board.md`).
