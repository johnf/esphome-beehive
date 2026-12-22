# Power architecture

## Context

The device sleeps for five minutes between wakes of about 15 s at ~150 mA,
averaging ~7.5 mA, or 180 mAh a day. That was measured on the stripboard unit from 21 November to
20 December 2026, from the fuel gauge's fall of 0.35-0.4% an hour in dull spells.
An earlier, lower figure came from days when the solar monitor read zero but
the panel was still charging. The stripboard unit runs from a 2000 mAh LiPo
charged by a 6 V 1 W panel.

On the stripboard build, a CN3065 linear charger held the panel at 4.77 V in
direct sun, well below its 6 V maximum power point, and delivered 113-121 mA
(0.54-0.58 W, 55-58% of nameplate; Sydney spring, panel not aimed). A linear
charger passes current roughly one-for-one, so charge current, not panel
watts, fills the cell: about an hour and a half of direct sun covers a day's use. Shaded
and badly angled, the same panel gave 5-50 mW. Siting matters far more than
panel size, and panels added for margin go in parallel; series gains nothing
because the charger pulls its input down regardless.

Unloaded, the same panel measured 7.18 V in sun. That is above the 6.5 V
absolute maximum of the CN3065 and its successors, and the panel is unloaded
whenever the cell is full.

### Heat

The main box sits sealed through a Sydney summer: under the load cell paver or in
the shade under the hive. Lithium-ion cells are usually rated to charge between 0 and 45 °C, and
age faster and can swell when stored hot and full. LiFePO4 cells tolerate heat
far better, and are far less prone to thermal runaway, which is milder if it
happens.

The first board design used a BQ24210 with TS tied to VTSB. That selects
limited power charge mode, which turns off its battery-temperature cut-off:
only normal mode "would allow the TS temperature monitoring functions to be
used" (datasheet SLUSA76B, 8.4.5.10). Only die thermal regulation, which
protects the chip, remained.

The charger alone has to control charging. The ESP32-S3 spends almost all its
time in deep sleep, and firmware can hang, sit in OTA mode or be
misconfigured.

Estimates of the box's temperature by siting and colour are in
[Main box temperature](../research/box-temperature.md). In shade the cell sits
at about the 45 °C charging limit on the worst days; in sun it goes past it.

The options, with their cost in board changes:

| Option | Board changes | Extra parts, rough cost | Charging hot | Stored hot |
| --- | --- | --- | --- | --- |
| Lithium-ion, BQ24210 with a thermistor on TS | Two TS resistors and a probe terminal | Resistor, terminal, bead: US$0.25 | Stops above 45 °C, but then only stops below −28 °C if an unplugged probe is to stop charging | Stops topping up at about 4.06 V above 29 °C |
| Lithium-ion, BQ25185 | New charger | Charger US$1.60, terminal and bead US$0.23 | Stops outside about 5-55 °C | Ages and can swell as before |
| LiFePO4, BQ25185 | New charger and a LiFePO4 protection IC | Charger US$1.60, protector US$0.13, terminal and bead US$0.23; the cell is bought, as the LiPo was | Stops outside about 5-55 °C | Tolerates heat, far less prone to thermal runaway |
| Firmware cut-off through EN or CE | Enable and a thermistor divider to GPIOs | Two resistors, terminal, bead: US$0.25 | Only while the firmware runs | Can stop topping up in a heatwave |
| Siting and colour | None | None | Lowers the peak | Lowers the peak |

## Decision

- **Cell:** one LiFePO4 cell, 3.2 V nominal and charged to 3.6 V. It is
  stored warm and often full for months on end, which is what lithium-ion
  handles worst. Rejected:
  - A lithium-ion pouch, as on the stripboard unit: see Heat.
- **Charger:** TI BQ25185 (C19725033), a linear charger with a power path,
  rated to 18 V on its input with over-voltage cut-off at 18.5 V. 2.4 kΩ on
  ILIM/VSET (C22940) sets 3.6 V and a 1.1 A input limit; 510 Ω on ISET
  (C23193) sets about 590 mA, more than a 3 W panel gives, so the panel sets
  the current. Its input regulation holds the panel about 300 mV above the
  cell. The load runs from SYS, so in sun the panel powers the device and the
  cell isn't cycled by every wake. With the panel up, SYS is regulated to
  4.5 V, inside the buck-boost's 5.5 V input rating; without it, SYS is the
  cell. Rejected:
  - BQ24210, as in the first board design: it charges to 4.2 V only, so it
    can't charge LiFePO4. With lithium-ion and a thermistor on TS, one
    resistor network can't give both a cold cut-off near 0 °C and a probe
    that stops charging when unplugged; its 10-hour timer only pauses at
    night, because its load mode holds VBUS up, so EN has to be tied to PG
    to reset it; and holding the panel at 5.0 V burns 0.45 W in the box from
    a 3 W panel.
  - CN3163: 6.5 V absolute maximum, below the panel's open-circuit voltage.
  - A zener clamp in front of it: it burns 0.6-1 W for every sunny hour after
    the cell fills, beside the cell in a sealed box.
  - CN3791 MPPT: perhaps 10-20% more current for three times the board area
    and an inductor, MOSFET, diode and sense resistor.
- **Charger thermistor:** two 10 kΩ B3950 NTC beads (MF52A103F3950, C13879), taped to the cell, each
  on its own pair of wires, plug into a 4-way pluggable screw terminal (C395831). With separate
  grounds a loose wire opens only its own bead. The solar and battery plugs have pitches of their
  own, so neither fits this header (ADR 0004). The terminal's order is board ground, the charger's
  bead, the gauge's bead, then the cell-side ground, which is where the gauge's bead has to return.
  Joining the two grounds would bypass the cell's protection and the gauge's sense resistor, so they
  sit at opposite ends, and the board labels each bead's pair and marks the last way "not GND". The
  builder buys and fits the beads. One bead goes straight to the BQ25185's TS/MR pin, with no other
  parts. The charger biases it with 38 µA and stops charging, and its safety timers, outside 1.0075
  V and 0.115 V: about 5 and 55 °C with a B3950 bead (3-6 °C and 51-58 °C across the datasheet's
  tolerances), against about 2 and 60 °C with the B3435 the datasheet assumes. The steeper bead
  keeps charging off nearer 0 °C, which LiFePO4 must not be charged below. No bead stocked at JLCPCB
  is steep enough to bring the hot end down to 45 °C, and a resistor across the bead would remove
  the cold cut-off, so the cell must be rated to charge up to about 58 °C. The shaded box keeps the
  cell near 45 °C; the cut-off is the backstop. A shorted probe reads as too hot. Rejected:
  - Firmware cut-off through the charger's enable, with or without a
    thermistor on TS: see Heat.
  - One bead shared by the charger and the gauge: the charger only biases TS
    while the panel is up, and the gauge reads it at night too, so each would
    upset the other's reading.
  - ESD clamps on the bead lines: the beads and their leads stay inside the sealed box.
- **Cell temperature reading:** the other bead goes to the MAX17260's
  thermistor input (ADR 0008), set up for B3950, which reports the cell
  temperature to Home Assistant. The firmware only reads it; it never controls
  charging. Rejected:
  - A board-mounted temperature sensor: it reads the board, not the cell.
- **Solar monitor:** INA226 (C49851, at 0x40, with a 0.1 Ω shunt, C601090) high-side between the
  panel and the charger input, behind a P-channel MOSFET (AO3401A, C15127) that guards against
  reverse polarity. Its drain goes to the solar terminal and its source to the monitor, so its body
  diode conducts forwards; the other way round it would carry a reversed panel's current. Its gate
  goes to ground through 100 kΩ with a 10 V zener (BZT52C10, C2103) from gate to source, because the
  gate takes only ±12 V and sees the whole panel voltage. A bidirectional TVS with a 10 V standoff
  (Littelfuse SMAJ10CA, C315986) at the terminal clamps static and induced surges on the 1-3 m panel
  lead to about 17 V, under the charger's 18.5 V overvoltage cut-out and 25 V absolute maximum.
  Bidirectional, because a unidirectional one would carry a reversed panel's full current all day.
  Rejected:
  - A TVS without the gate zener: its clamp is still above what the gate
    takes, so the first spike would quietly remove the reverse protection.
  - A series rectifier diode, as the first design described: it was there to
    stop the BQ24210's load mode driving the dark panel, which the BQ25185
    doesn't have, and its 0.85 V drop burns about 0.3 W in the box from a
    3 W panel.
- **Load monitor:** a second INA226 (0x41, with the same shunt) between the charger's SYS output and
  the 3.3 V buck-boost (ADR 0008). The awake window is over 99.8% of the device's charge, and this
  monitor is powered for all of it, so it measures the cost of each wake. Battery-side monitoring
  was rejected: it is unpowered in deep sleep. Both monitors' supply pins run from the sensor supply
  (ADR 0008), so they draw nothing in deep sleep.
- **Protection:** a LiFePO4 protection IC and an FS8205A (C2830320, in SOT-23-6; Fortune's TSSOP-8
  one was out of stock at JLCPCB in December 2026) on the main board between the cell and the
  charger. Cylindrical LiFePO4 cells are often sold bare, so this may be the cell's only protection.
  The HY2112 family fits the FS8205A as the DW01A did. The HY2112-CB (C168764) trips on overcharge
  at 3.75 V and releases at 3.60 V, 150 mV above the charger's 3.6 V, and on over-discharge at 2.10
  V, releasing at 2.30 V. It allows charging a 0 V cell. Rejected:
  - DW01A, as in the first board design: its 4.3 V overcharge threshold never
    trips on a 3.6 V cell.
- **Cell's negative lead:** the battery terminal, then an AO3400A (C20917, a
  Basic part) for reverse polarity, then the cell-side ground, then the fuel
  gauge's 10 mΩ sense resistor, then the FS8205A, then board ground. The
  protection IC and the fuel gauge take their ground from the cell side, after
  the AO3400A, so the gauge stays connected to the cell when the protection IC
  cuts it off. It keeps its count through an overcharge or overcurrent cut-off,
  but can lose it in an over-discharge one: it is specified down to 2.3 V, and
  the cut-off is at 2.10 V. The firmware must then set it up again, and its
  state of charge is a guess until the cell next fills (ADR 0008). The
  AO3400A's drain goes to the battery terminal's
  negative and its source to the cell-side ground, so its body diode conducts
  in the discharge direction; drawn the other way round, the body diode would
  carry a reversed cell and the protection would silently be gone. Its gate
  goes to the terminal's positive side through a resistor: with the cell the
  right way round it conducts both ways, fully on at 2.5 V of gate drive, and
  reversed it stays off. Nothing connects across the terminal ahead of it, so
  nothing sees a reversed cell. It adds about 25 mΩ, about 10 mV at 0.4 A,
  which the gauge's counting corrects. Rejected:
  - No reverse protection: the battery terminal isn't keyed against swapped
    leads (ADR 0004), and a reversed cell would destroy the charger and the
    gauge.
  - The AO3400A after the FS8205A: the gauge and the protection IC would sit
    across a reversed cell ahead of it.
  - A P-channel MOSFET in the positive lead: the same protection, but its
    gate drive falls with the cell and it is a second part type for no gain.
- **Low battery:** the BQ25185 cuts the cell off below 3.0 V, a fixed
  threshold with 150 mV of hysteresis. The discharge path, from the cell
  through the protection FETs, the AO3400 and the charger's BATFET, is about
  0.3 Ω, so a WiFi burst of 0.4-0.5 A sags 0.12-0.15 V and trips it at a
  resting 3.15 V, about 10-15% charge. The board would lose power, the cell
  would recover and the board would boot and try again. So the firmware reads
  the fuel gauge before starting WiFi, and while the gauge reads under 15% or
  the cell under 3.2 V it skips WiFi and sleeps for an hour, sun or no sun.
  WiFi starts again only once the cell has charged past both. The charger's
  cut-off is the backstop. 15%, 3.2 V and an hour are starting values for the
  first board. After a brown-out reset the firmware sleeps for an hour before
  doing anything else. That covers a cell under the cut-off on a weak dawn
  panel, where booting alone collapses SYS, and an aged or cold cell that
  passes the guard but still browns out on WiFi. Rejected:
  - Skipping WiFi only with no solar input: a weak dawn panel counts as
    input but can't carry a WiFi burst, so the board would brown out and
    retry all morning.
  - A divider on the buck-boost's enable pin: it draws current all the time,
    and the firmware check is needed anyway to report sensibly.
- **Charge enable:** the charger's /CE pin goes to a GPIO with a pull-down, so
  charging stays enabled while the GPIO floats in deep sleep or the firmware
  hangs. Toggling /CE clears an expired safety timer. The firmware does so at
  most once a day, only when STAT1 and STAT2 show the latched fault, the cell
  temperature is in range and the gauge says the cell isn't full. The charger
  still decides when to charge and when to stop. Rejected:
  - /CE tied low: after a dull spell the timer stops charging around midday
    and the afternoon's sun is lost.
- **Siting:** the main box sits in full shade all day: under the load cell
  paver, or in the shade under the hive. Printed in a light colour, it loses
  6 to 15 °C wherever the sun does reach it.
- **3.3 V supply, USB, sensor supply, I2C pull-ups and fuel gauge:** see
  ADR 0008.

- **Sizing:** the battery and panel are
  [ADR 0013](0013-battery-and-panel-sizing.md).

## Consequences

- The charger burns the panel-to-cell voltage difference as heat inside the
  case: about 0.1 W from a 3 W panel in full sun, and nothing once the cell is
  full.
- 590 mA is about 0.2C on a 3000 mAh cell. LiFePO4 cells take 0.5C or more,
  so cells down to about 1200 mAh charge safely.
- A full cell leaves the panel at open circuit, well inside the charger's
  input rating.
- The BQ25185's 6-hour safety timer and 90-minute pre-charge timer start
  when the panel wakes the charger at first light, don't slow down in weak
  sun, and reset only when the panel goes dark. On a normal day the cell
  fills well inside 6 hours. After a dull spell, refilling a 3000 mAh cell
  takes about 9 hours of good sun, so the timer can stop charging around
  midday. The firmware then toggles /CE to start it again, so the refill
  finishes the same day if the sun holds. Termination is
  disabled while input regulation is active, so a weak panel doesn't end a
  charge early.
- Below 3.0 V the charger pre-charges at about 120 mA for at most 90 minutes.
  A cell run flat by a long sunless spell might not climb past 3.0 V in the
  weak light of the first 90 minutes, and would then wait for the next day.
  The first board must show that a flat cell recovers.
- The panel reaches about 7.2 V at open circuit when the cell is full, which
  the BQ25185 takes. Its features, electrical characteristics and supply
  requirements all give 18 V as the highest input, and so does TI's
  [evaluation board guide](https://www.ti.com/lit/pdf/sluucs1). The 5.5 V in
  its recommended operating table looks like a copying mistake: the BQ25180,
  which cuts off at 5.7 V, has the same row.
- A [TI forum thread](https://e2e.ti.com/support/power-management-group/power-management/f/power-management-forum/1578006/bq25185-bq25185-and-bq24210-current-consumption-at-weak-light)
  reports that the BQ25185 draws "quite a lot" from the cell when the panel
  has voltage but can't supply enough current, as at dawn and dusk. The
  datasheet gives no figure. In a dull winter week a 2300 mAh cell has about
  79 mAh a day to spare (ADR 0013), or about 8 mA over 10 hours of daylight.
  The first board must show the draw is less than that: feed the solar
  terminal a few milliamps from a bench supply and measure the cell's current
  while the device sleeps.
- TS/MR is also the charger's pushbutton input. A probe shorted for over
  10 seconds while the panel is up puts the charger into factory mode when
  the panel goes dark, which turns SYS off until the panel comes back next
  morning. Charging stops either way.
- Status comes from STAT1 and STAT2 (IO5 and IO6), open-drain and read with the ESP32's internal
  pull-ups. Between them they show charging, done or idle, a recoverable fault such as a hot or cold
  cell, and a latched fault such as an expired timer.
- The datasheet doesn't give the voltage TS/MR clamps to when it floats, so
  the first board must show that an unplugged probe stops charging.
- The BQ25185 is a 2.2 × 2.0 mm WSON-10 with hidden leads: JLCPCB places it, but it cannot be
  inspected by eye or easily reworked.
- With no panel, the charger draws about 5 µA from the cell, against
  50-80 µA for the BQ24210.
- Solar current is only sampled while awake, so panel output during deep sleep
  is invisible to the INA226. The fuel gauge counts only the net charge into
  the cell; what the panel supplies straight to SYS never passes it.
- The HY2112 may hold a newly connected cell off until a charger appears,
  as its datasheet says. USB powers nothing (ADR 0008), so the build guide, once
  rewritten for the boards, says to power the solar terminal once after
  fitting the cell, from the panel or a 5 V supply.
- The two protection circuits in series trip at slightly different voltages;
  whichever trips first wins, which is harmless.
- PLA softens around 55-60 °C and creeps under load below that, which a main
  box of any colour in the open reaches. The shaded siting keeps it well
  below that. The boxes stay PLA anyway, because it is what the builder has
  and a box is cheap to reprint. The O-ring seals relax first, so the lid is
  checked at each inspection.
