# Connectors

## Context

Every cable is made up in the field, often by the beekeeper, and the stripboard
build's JST-XH sockets meant crimping dozens of tiny contacts. Cables enter the
main box through glands, so connectors mate on the board inside the sealed
case.

## Decision

- **Hive cable and load cell cable:** an 8-way pluggable screw terminal each, beside the gland its
  cable comes through. One cable is one plug, made up with a screwdriver, and it comes back out of
  its gland uncut. The wires are in [ADR 0012](0012-hive-cable.md) and
  [ADR 0009](0009-four-load-cells-joined-at-the-platform.md). Rejected:
  - RJ45 jacks: a plug won't pass through a gland, so it is crimped after threading and cut off to
    take the cable out, and the builder needs a crimper. An Ethernet or PoE lead would also fit.
  - Separate 4-way terminals for the bridge and the probes: two plugs for one cable, and with the
    battery thermistors' three identical ones.
  - Four 3-way terminals that join the load cells on the main board: the load cells' own leads don't
    reach a main box that can be got at (ADR 0009), and five plugs would serve one cable.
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
  lines, and at worst stops charging. The two 8-way plugs are identical, so their pin orders put
  3.3 V on position 5 and ground on positions 2 and 7 of both: swapped, neither cable gets a
  supply reversed or shorted, and the readings just fail until they are swapped back. Never
  3.81 mm: it cross-mates with 3.5 mm.

  | Terminal | Ways | Pitch | Why |
  |---|---|---|---|
  | Solar | 2 | 7.62 mm | up to 7.2 V, which would destroy the charger's TS/MR pin (5.5 V) in a signal header |
  | Battery | 2 | 5.08 mm | would put the cell across a GPIO in a signal header |
  | Hive cable (ADR 0012) | 8 | 3.5 mm | signal |
  | Load cell cable (ADR 0009) | 8 | 3.5 mm | signal |
  | Battery thermistors (ADR 0003) | 4 | 3.5 mm | signal; C395831, the DORABO DB2ERC-3.5-4P |

## Consequences

- The two 8-way terminals take about 28 mm of board edge each.
- Screw terminals are not keyed, so the silkscreen names each terminal and carries its colour order.
  The solar input has a reverse-polarity MOSFET (ADR 0003), and so does the
  battery, so leads swapped in a terminal do no harm.
