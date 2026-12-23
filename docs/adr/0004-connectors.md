# Connectors

## Context

Every cable is made up in the field, often by the beekeeper, and the stripboard build's JST-XH
sockets meant crimping dozens of tiny contacts. Cables enter the main box through glands, so
connectors mate on the board inside the sealed main box.

## Decision

- **Hive cable and load cell cable:** an 8-way pluggable screw terminal each, beside the gland its
  cable comes through. One cable is one plug, made up with a screwdriver, and it comes back out of
  its gland uncut. The wires are in [ADR 0012](0012-hive-cable.md) and
  [ADR 0009](0009-four-load-cells-joined-at-the-platform.md). Rejected:
  - RJ45 jacks: a plug won't pass through a gland, so it is crimped after threading and cut off to
    take the cable out, and the builder needs a crimper. An Ethernet or PoE lead would also fit.
  - Separate 4-way terminals for the bridge and the probes: two plugs for one cable, and both would
    fit the battery thermistors' terminal too.
  - Four 3-way terminals that join the load cells on the main board: the load cells' own leads don't
    reach a main box that can be got at (ADR 0009), and five plugs would serve one cable.
- **Solar panel:** a 2-way pluggable screw terminal, so a bare-lead panel needs
  no crimping.
- **Battery:** a 2-way pluggable screw terminal at a different pitch from the solar one (below),
  marked + and −. It takes a cylindrical LiFePO4 battery with tabs and leads, bought that way or
  soldered by the builder. Rejected:
  - A battery holder, in the box or on the board: spring contacts corrode in a damp box and bounce
    when the hive is knocked, resetting the board, and a battery goes in backwards easily. A holder
    on the board also ties its size to a 70 mm battery. A battery is replaced once in several years,
    so reliable contact beats easy swapping.
  - JST-PH, as for the old LiPo pouch: cylindrical batteries don't come with it, and it means
    crimping.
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
  | Battery | 2 | 5.08 mm | would put the battery across a GPIO in a signal header |
  | Hive cable (ADR 0012) | 8 | 3.5 mm | signal |
  | Load cell cable (ADR 0009) | 8 | 3.5 mm | signal |
  | Battery thermistors (ADR 0015) | 4 | 3.5 mm | signal |

- **Parts:** DORABO's DB2ERC headers on the board and DB2EK plugs, one family for
  every pitch, so each plug is made for its header. JLCPCB has no Basic part.

  | Terminal | Header | Plug |
  |---|---|---|
  | Solar | DB2ERC-7.62-2P (C395891) | DB2EK-7.62-2P (C395887) |
  | Battery | DB2ERC-5.08-2P (C395737) | DB2EK-5.08-2P (C395732) |
  | Hive cable, load cell cable | DB2ERC-3.5-8P (C395842) | DB2EK-3.5-8P (C395844) |
  | Battery thermistors | DB2ERC-3.5-4P (C395831) | DB2EK-3.5-4P (C395832) |

- **Position 1** is at the left of the hive cable's and load cell cable's terminals, seen from above
  with the antenna at the top. The headers are symmetrical, so only the silkscreen says so. A
  footprint's own pad 1 may be at the other end, so check it against the position. On the battery
  thermistors' terminal, the first way (board ground) is at the top, nearest the USB socket, and the
  last way (battery-side ground) is at the bottom, nearest the battery's terminal.
- **The battery thermistors' terminal is labelled BATT TEMP,** because a builder
  doesn't know what a bead is.

Rejected:

- Fixed screw terminals for the hive and load cell cables, which are rarely
  removed: they save about US$2 a board and one contact per wire, but taking the
  board out means undoing 16 screws inside the box, and re-screwing Cat5e's solid
  wires can break them.

## Consequences

- The 3.5 mm plugs hang about 3.4 mm below the board's top face, by estimate, so
  their headers sit at the board's edge and the main box leaves room below it.
- The two 8-way terminals take 29 mm of board edge each.
- Screw terminals are not keyed, so the silkscreen names each terminal and carries its colour order.
  The solar input has a reverse-polarity MOSFET (ADR 0003), and so does the battery (ADR 0015), so
  leads swapped in a terminal do no harm, provided the solar plug is out while the battery is fitted.
