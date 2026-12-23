# Battery protection and fuel gauge

## Context

The device runs from one LiFePO4 battery, charged by the BQ25185 ([ADR
0003](0003-power-architecture.md)). Cylindrical ones are often sold bare, and their leads can be
swapped in the terminal. LiFePO4 holds about the same voltage from 20% to 90% full, so voltage alone
says little about its charge.

There are two grounds. **Battery-side ground** is the battery's negative, after the reverse-polarity
MOSFET. **Board ground** is everything else's, beyond the sense resistor and the protection MOSFETs.
Joining them anywhere else bypasses both.

## Decision

- **Protection:** a LiFePO4 protection IC and an FS8205A (C2830320, in SOT-23-6; Fortune's TSSOP-8
  one was out of stock at JLCPCB in December 2026) on the main board between the battery and the
  charger. Cylindrical LiFePO4 batteries are often sold bare, so this may be the battery's only
  protection. The HY2112 family fits the FS8205A as the DW01A did. The -CB (C168764) trips on
  overcharge at 3.75 V and releases at 3.60 V, 150 mV above the charger's 3.6 V, and on
  over-discharge at 2.10 V, releasing at 2.30 V. It allows charging a 0 V battery. Rejected:
  - DW01A, as in the first board design: its 4.3 V overcharge threshold never trips on a 3.6 V
    battery.
- **Battery's negative lead:** the battery terminal, then an AO3400A (C20917, a Basic part) for
  reverse polarity, then the battery-side ground, then the fuel gauge's 10 mΩ sense resistor, then
  the FS8205A, then board ground. The protection IC and the fuel gauge take their ground from the
  battery side, after the AO3400A, so the gauge stays connected to the battery when the protection
  IC cuts it off. It keeps its count through an overcharge or overcurrent cut-off, but can lose it
  in an over-discharge one: it is specified down to 2.3 V, and the cut-off is at 2.10 V. The
  firmware must then set it up again, and its state of charge is a guess until the battery next
  fills (see Consequences). The AO3400A's drain goes to the battery terminal's negative and its
  source to the battery-side ground, so its body diode conducts in the discharge direction; drawn
  the other way round, the body diode would carry a reversed battery and the protection would
  silently be gone. Its gate goes to the terminal's positive side through a resistor: with the
  battery the right way round it conducts both ways, fully on at 2.5 V of gate drive, and reversed
  it stays off, as long as the solar panel is unplugged. Nothing connects across the terminal ahead
  of it, so nothing sees a reversed battery. With the panel live and no battery fitted, the charger
  raises the positive side itself and turns the MOSFET on. A battery then plugged in backwards puts
  about -3 V on the charger's battery pin (limit -0.3 V), the gauge and the protection IC until the
  gate discharges. The board therefore says "UNPLUG SOLAR FIRST" by the battery terminal, and the
  build guide must too. It adds about 25 mΩ, about 10 mV at 0.4 A, which the gauge's counting corrects. Rejected:
  - No reverse protection: the battery terminal isn't keyed against swapped leads (ADR 0004), and a
    reversed battery would destroy the charger and the gauge.
  - The AO3400A after the FS8205A: the gauge and the protection IC would sit across a reversed
    battery ahead of it.
  - A P-channel MOSFET in the positive lead: the same protection, but its gate drive falls with the
    battery and it is a second part type for no gain.
  - A gate drive that the charger can't raise: more parts, for a mistake that can only happen while
    fitting the battery with the panel plugged in.
- **Fuel gauge:** a MAX17260 in its 3 × 3 mm TDFN-14 (MAX17260SETD+, C350946), which supports
  LiFePO4, powered from the battery at all times. It counts the charge in and out of the battery
  through a 10 mΩ sense resistor in the battery's negative lead (C7467248), including the solar
  charge that arrives while the board sleeps, and corrects the count against the battery's voltage
  whenever that is unambiguous: full at the end of charge, or nearly empty. It reports state of
  charge, remaining capacity, battery voltage and current, and learns the battery's real capacity as
  it ages. Its thermistor input takes one of the battery's thermistor beads, in place of a GPIO. It
  draws 5.1 µA, about 0.12 mAh a day, and sits at I2C address 0x36.
  - It needs 100 nF on BATT (C14663) and 470 nF on REG (C1623), both to its own ground, which is the
    battery-side one. CSPH goes to BATT. GND, CSPL and the pad join at the chip, and one trace from
    there and one from CSN run to either side of the sense resistor, carrying nothing else.
  - SDA and SCL each have 150 Ω (C22808) in series at the gauge, as on Analog Devices' evaluation
    kit. While the protection IC has the battery cut off, the gauge's ground and the ESP32-S3's can
    differ by about 0.7 V (an estimate), past the -0.3 V limit of those pins. The resistors hold the
    current to a few milliamps, though not the voltage inside the limit.
  - ALRT goes to the gauge's ground. Rejected:
    - ALRT to a GPIO, to wake the device between wakes: it takes a pin and a pull-up, and the same
      alerts can be read over I2C every five minutes. Nothing has to react sooner, because the
      charger and the protection IC act without the firmware.
- **Battery temperature reading:** the second bead goes to the gauge's thermistor input, set up for
  B3950, which reports the battery temperature to Home Assistant. The firmware only reads it; it
  never controls charging. Rejected:
  - A board-mounted temperature sensor: it reads the board, not the battery.
- **Thermistor beads:** two 10 kΩ B3950 NTC beads (MF52A103F3950, C13879), taped to the battery,
  each on its own pair of wires, plug into a 4-way pluggable screw terminal (C395831). With separate
  grounds a loose wire opens only its own bead. The solar and battery plugs have pitches of their
  own, so neither fits this header (ADR 0004). The terminal's order is board ground, the charger's
  bead, the gauge's bead, then the battery-side ground, which is where the gauge's bead has to
  return. Joining the two grounds would bypass the battery's protection and the gauge's sense
  resistor, so they sit at opposite ends, and the board labels each bead's pair and marks the last
  way "not GND". The builder buys and fits the beads. The first goes to the charger (ADR 0003), the
  second to the gauge. Rejected:
  - One bead shared by the charger and the gauge: the charger only biases TS while the panel is up,
    and the gauge reads it at night too, so each would upset the other's reading.
  - ESD clamps on the bead lines: the beads and their leads stay inside the sealed box.

Rejected:

- **No fuel gauge, reading battery voltage from the load INA226:** LiFePO4 sits at about 3.2-3.3 V
  from roughly 20% to 90% full, so voltage only warns when the battery is nearly empty. The INA226s
  are off in deep sleep, so they can't count the charge instead.
- **A MAX17048, as on the Feather:** it estimates charge from voltage alone, which LiFePO4's flat
  curve defeats, and doesn't support LiFePO4.
- **A MAX17262:** the same algorithm with the sense resistor built in, and more stock (349), but it
  only comes in a wafer-level package, which can't be inspected or reworked.

## Consequences

- The gauge's first reading after a battery is fitted is a guess from its resting voltage, rough in
  the middle of LiFePO4's range. It becomes accurate the first time the battery fills or nears
  empty, which a sunny day does, and its capacity estimate improves over the first few cycles.
- The TDFN can be reworked with hot air. The 1.4 × 1.5 mm wafer-level package (MAX17260SEWL+T) was
  rejected: its centre ball can't escape without via-in-pad, and it can't be inspected or reworked.
  Check the TDFN's LCSC stock before the order; it is in production at Analog Devices, so it can be
  pre-ordered with the first boards, as the SHT40 is. The MAX17262 is the fallback, at the cost of
  redrawing that part of the board: its wafer-level package can't be inspected or reworked either,
  and it measures current through itself, in the battery's positive lead, not the negative one.
- ESPHome has no MAX17260 component, so the firmware needs one of its own, beside `bee_audio`.
- The HY2112 may hold a newly connected battery off until a charger appears, as its datasheet says.
  USB powers nothing (ADR 0008), so the build guide, once rewritten for the boards, says to power
  the solar terminal once after fitting the battery, from the panel or a 5 V supply.
- The two protection circuits in series trip at slightly different voltages; whichever trips first
  wins, which is harmless.
