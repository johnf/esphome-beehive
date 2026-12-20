# Building

The monitor is two PCBs that JLCPCB makes and assembles, a FeatherS3D that plugs
into the main board, and parts you buy and fit yourself.

- **Main board** sits in a sealed box under the hive with the battery. It holds
  the load cell, solar and battery connections, the charger and power monitors.
- **Hive board** sits in a small vented housing on the floor of the brood box. It
  holds the microphone and the temperature and humidity sensor.
- A network cable joins them. It carries power and sensor signals, not
  Ethernet.

> **Not ready to order yet.** The boards are designed but have not been quoted
> or built, so this guide covers what is known. The stripboard build on the
> [`stripboard`](https://github.com/johnf/esphome-beehive/tree/stripboard)
> branch is the one that has been deployed.

## Parts

| Part | Qty | Notes |
|------|-----|-------|
| Main board, assembled | 1 | `kicad/main/` |
| Hive board, assembled | 1 | `kicad/hive/` |
| [FeatherS3D](https://unexpectedmaker.com/feathers3d) | 1 | Plugs into the main board |
| Single-cell (1S) 3.7 V LiPo pouch, 2000 mAh or more, JST-PH 2-way lead | 1 | At most 10 × 54 × 70 mm, about 3000-4000 mAh. e.g. [Core Electronics 2000mAh](https://core-electronics.com.au/polymer-lithium-ion-battery-2000mah-38459.html). See [Battery and panel](#battery-and-panel) |
| Solar panel, 6 V nominal, 3 W, bare leads | 1 | Or several 6 V panels in parallel adding up to about 3 W, never in series. See [Battery and panel](#battery-and-panel) |
| 50 kg half-bridge load cell (red, white and black leads) | 4 | |
| Cat5e or Cat6 cable, 1-2 m, and two RJ45 plugs | 1 | Any straight-through wiring |
| Adhesive ePTFE acoustic vent | 1 | Over the microphone hole in the hive housing |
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
- **The battery must fit the main box's pocket.** Check its size against the
  parts list before buying.
- **The charger heats the box.** In full sun it turns about 0.45 W into heat
  beside the battery with a 3 W panel, and up to 0.6 W at its limit. See
  [#16](https://github.com/johnf/esphome-beehive/issues/16) on battery
  temperature.

## Ordering the boards

CI exports each board's schematic PDF and parts list whenever the boards change. Every part
carries its LCSC number so JLCPCB can assemble it, through-hole parts included.
The Gerbers and placement files, and the steps for placing the order, will be
added here once the first boards are ordered.

The ICS-43434 microphone is end of life. Check its stock before each order and
buy enough for that run plus spares.

## Assembly

1. **Feather.** Plug the FeatherS3D into the headers on the main board and
   secure it with a standoff or strap so it can't work loose.
2. **Hive cable.** An RJ45 plug won't pass through a cable gland, so thread the
   cable through the main box gland first and crimp that end afterwards. Plug
   it into the jacks marked NOT ETHERNET on each board. Never plug a network
   device into either jack: they carry 3.3 V.
3. **Load cells.** Place one cell at each corner of the platform and number them
   1 to 4 going round it. Wire each cell's red, white and black leads into its
   CELL terminal in the order on the silkscreen. The board joins the cells into
   a bridge, so nothing is spliced at the platform. Each cell must be free to
   flex: support its outer frame and load the centre boss, or the reverse.
4. **Solar panel.** Screw its leads into the solar terminal, matching the
   silkscreen polarity. The input is protected against reversal, so a mistake
   does no harm, but nothing charges.
5. **Battery.** Plug the battery in last.

Then [set up the firmware](setup.md).

## Case

`case/beehive-case.scad` is a parametric OpenSCAD model of two enclosures, with
exported STLs in `case/stl/`.

> The current model was designed around the stripboards. Both enclosures will
> be redesigned around the PCB outlines, and printed before the boards are
> ordered. The hive housing will be sealed apart from a membrane vent over the
> microphone and an air path to the temperature sensor.

![Assembly](../case/images/assembly.png)

**Main box** sits under the hive and holds the main board and battery. The
battery sits in a pocket on the floor under the board, between corner guides. Cables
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

**Hive housing** sits loose on the mesh floor inside the brood box. The base is
solid so the temperature sensor reads hive air, not air through the mesh. The
top and sides are a grid of 2 mm holes, too small for bees. The cable leaves
through a notch at one end, tied to an anchor. Check the holes at each
inspection: if bees seal them with propolis, the sensor reads the air in the
housing rather than the hive.

![Hive housing base](../case/images/hive-base.png)
![Hive housing lid](../case/images/hive-lid.png)

### Printing

Print in PLA, starting from the Bambu Lab A1 mini 0.20 mm Standard profile with
4 wall loops, 35% infill and no brim (`box` and `lid` are 175 mm long on a
180 mm bed). Iron the top surface of `lid`, which is its sealing face. Print
`lid` and `hive_lid` as exported (outside face down). Each screw hole in
`hive_lid` has a one-layer bridge at the bottom of its counterbore; push a 3 mm
drill through it after printing. Press the heat-set inserts into the lid lugs,
board posts, clamp towers and hive housing posts with a soldering iron before
assembly, flush or just below the surface; the lid must sit flat on the lugs.

| Part | Qty |
| ---- | --- |
| `box`, `lid`, `hive_base`, `hive_lid` | 1 each |
| `clamp` | 2 |
| `foot` (glue into the floor) | 4 |
| `battery_spacer`, only with the 54 × 59 mm, 2000 mAh cell (stick it to the floor at the far end of the pocket) | 1 |
| PG9 cable gland, 4-8 mm (load cells, hive cable) | 2 |
| PG7 cable gland, 3-6.5 mm (solar) | 1 |
| M12 ePTFE breather vent | 1 |
| M3 x 10 socket head cap screw, stainless | 14 |
| M3 x 5.7 mm heat-set insert, 4.0 mm hole (e.g. ruthex) | 14 |
| O-ring, 155 mm OD x 2.4 mm, nitrile | 1 |
| Adhesive-lined heatshrink (load cell bundle, solar pair) | 2 |
| Silica gel sachet | 1 |
| Removable double-sided mounting strip (battery to floor, e.g. 3M Command) | 1 |
