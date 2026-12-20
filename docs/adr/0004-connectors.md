# Connectors

## Context

Every cable is made up in the field, often by the beekeeper, and the stripboard
build's JST-XH sockets meant crimping dozens of tiny contacts. Cables enter the
main box through glands, so connectors mate on the board inside the sealed
case.

## Decision

- **Hive cable:** an RJ45 jack at the main board; the cable is
  [ADR 0012](0012-hive-cable.md).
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
  solar one (below), marked + and −. It takes a cylindrical LiFePO4 cell with tabs and leads, bought that way or soldered by
  the builder. Rejected:
  - A cell holder, in the box or on the board: spring contacts corrode in a
    damp box and bounce when the hive is knocked, resetting the board, and a
    cell goes in backwards easily. A holder on the board also ties its size to
    a 70 mm cell. A cell is replaced once in several years, so reliable
    contact beats easy swapping.
  - JST-PH, as for the old LiPo pouch: cylindrical cells don't come with it,
    and it means crimping.
- **Pitches:** a plug also seats in a wider header of the same pitch, so each
  power plug has a pitch no other terminal uses. The signal terminals share
  3.5 mm: any of their plugs in another's header puts at most 3.3 V on sensor
  lines, and at worst stops charging. Never 3.81 mm: it cross-mates with
  3.5 mm.

  | Terminal | Ways | Pitch | Why |
  |---|---|---|---|
  | Solar | 2 | 7.62 mm | up to 7.2 V, which would destroy the charger's TS/MR pin (5.5 V) in a signal header |
  | Battery | 2 | 5.08 mm | would put the cell across a GPIO in a signal header |
  | CELL 1 to CELL 4 | 3 | 3.5 mm | signal |
  | Battery thermistors (ADR 0003) | 4 | 3.5 mm | signal; C395831, the DORABO DB2ERC-3.5-4P |
  | Load cell probes (ADR 0010) | 4 | 3.5 mm | signal |

## Consequences

- Screw terminals are not keyed, so the silkscreen carries the colour order.
  The solar input has a reverse-polarity MOSFET (ADR 0003), and so does the
  battery, so leads swapped in a terminal do no harm.
