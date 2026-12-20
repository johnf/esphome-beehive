# Connectors

## Context

Every cable is made up in the field, often by the beekeeper, and the stripboard
build's JST-XH sockets meant crimping dozens of tiny contacts. Cables enter the
main case through glands, so connectors mate on the board inside the sealed
case.

## Decision

- **Hive cable:** Cat5e or Cat6 carrying 3V3, SDA, SCL, WS, SCK, SD and two
  grounds. At the main board it plugs into an unshielded RJ45 jack without
  magnetics, silkscreened "NOT ETHERNET", just behind the gland, and the latch
  holds it. At the hive board it is soldered to pads at one edge, because the
  board lies under the excluder with no room for a jack or plug: the lowest
  8-way wire-to-board connector, JST-SH, is about 3 mm tall against the
  1.5 mm allowed ([ADR 0007](0007-hive-sensors-on-the-centre-top-bars.md)).
  A small cable tie through two slots behind the pads holds the jacket, so
  lifting the board by its cable pulls on the board, not the joints. The
  joints are conformally coated with the rest of the board (ADR 0005) and lie
  under the cap. Potting them was rejected: the coating and the cap already
  keep moisture and bees off, and potting turns a broken wire into cutting
  back, resoldering and repotting. The pads follow
  the jack's T568B wire colours, so the pairs below hold. The jack pinout puts SCK with
  GND, SCL with GND, SDA with 3V3, and WS with SD on the T568 pairs (pins 1-2,
  3-6, 4-5, 7-8), so any straight patch lead twists each clock with a ground
  and the cable can run a metre or two. WS and SD can share a pair because
  both change on the falling edge of SCK and SD is sampled on the rising edge.
  Each end drives its clocks or data through 33 Ω, and two SRV05-4 arrays per
  board clamp every cable line for ESD. Their VP pin is left open so the
  steering diodes cannot back-power the sensor rail while it is off (ADR 0008).
  The cable's SDA and SCL are the main board's hive I2C bus, not the bus its
  own sensors share (ADR 0008). Its 3V3 leaves the main board through 100 Ω
  in a 1206 package, so a short in the cable or at its joints draws at most
  33 mA (0.11 W) and can't pull down the sensor supply. The hive draws about
  1.5 mA, so it sees about 3.15 V, within both sensors' range, and the resistor
  and the hive board's decoupling filter the microphone's supply.
- **Load cells:** four 3-way pluggable screw terminals, CELL 1 to CELL 4, each
  taking one cell's red, white and black leads. The board joins the outer
  wires like to like round the platform (white 1-2, black 2-3, white 3-4,
  black 4-1) into a full Wheatstone bridge. Like must join like: within a cell
  the white and black halves change in opposite directions under load, so a
  white-to-black ring cancels in every arm. A junction board at the platform
  can do the joining instead (ADR 0009).
- **Solar panel:** a 2-way pluggable screw terminal, so a bare-lead panel needs
  no crimping.
- **Battery:** a 2-way pluggable screw terminal at a different pitch from the
  solar one, marked + and −, so neither plug fits the other's header. It takes
  a cylindrical LiFePO4 cell with tabs and leads, bought that way or soldered by
  the builder. Rejected:
  - A cell holder, in the box or on the board: spring contacts corrode in a
    damp box and bounce when the hive is knocked, resetting the board, and a
    cell goes in backwards easily. A holder on the board also ties its size to
    a 70 mm cell. A cell is replaced once in several years, so reliable
    contact beats easy swapping.
  - JST-PH, as for the old LiPo pouch: cylindrical cells don't come with it,
    and it means crimping.

## Consequences

- An RJ45 plug won't pass through a PG9 gland, so the cable is threaded
  through first and crimped after.
- The hive board comes with its cable attached, so the cable's length is set
  when the board is made up. A damaged cable is resoldered at the bench:
  solder through the coating, or wipe it off with solvent, and recoat.
- Plugging an Ethernet device into the hive jack would put 3V3 on its pins;
  the silkscreen is the only guard.
- Screw terminals are not keyed, so the silkscreen carries the colour order.
  The solar input has a reverse-polarity MOSFET (ADR 0003), and so does the
  battery, so leads swapped in a terminal do no harm.
