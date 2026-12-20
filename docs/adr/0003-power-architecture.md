# Power architecture

## Context

The device sleeps for five minutes between wakes of about 15 s at ~150 mA,
averaging ~2.3 mA (measured as a 2.7% per day fall on the fuel gauge with the
panel shaded). It runs from a 2000 mAh LiPo charged by a 6 V 1 W panel.

On the stripboard build, a CN3065 linear charger held the panel at 4.77 V in
direct sun, well below its 6 V maximum power point, and delivered 113-121 mA
(0.54-0.58 W, 55-58% of nameplate; Sydney spring, panel not aimed). A linear
charger passes current roughly one-for-one, so charge current, not panel
watts, fills the cell: half an hour of direct sun covers a day's use. Shaded
and badly angled, the same panel gave 5-50 mW. Siting matters far more than
panel size, and panels added for margin go in parallel; series gains nothing
because the charger pulls its input down regardless.

Unloaded, the same panel measured 7.18 V in sun. That is above the 6.5 V
absolute maximum of the CN3065 and its successors, and the panel is unloaded
whenever the cell is full.

## Decision

- **Charger:** TI BQ24210, a linear charger rated to 20 V on its input with
  over-voltage cut-off at 7.3-7.7 V. Its input regulation holds the panel at
  5.0 V (10 kΩ on VDPM), and TS is tied to VTSB to select its solar
  limited-power mode, which suspends the safety timers. Charge current is
  about 475 mA (0.25C, 820 Ω on ISET). Rejected:
  - CN3163: 6.5 V absolute maximum, below the panel's open-circuit voltage.
  - A zener clamp in front of it: it burns 0.6-1 W for every sunny hour after
    the cell fills, beside the cell in a sealed box.
  - CN3791 MPPT: perhaps 10-20% more current for three times the board area
    and an inductor, MOSFET, diode and sense resistor.
- **Solar monitor:** INA226 (0x40, 0.1 Ω shunt) high-side between the panel
  and the charger input, behind a series rectifier diode. The diode guards
  against reverse polarity and stops the charger's load mode, which with EN
  low connects the cell to VBUS once the panel falls below it, from driving
  the dark panel. A MOSFET conducts both ways; a Schottky leaks too much in a
  warm case. The diode's 0.85 V drop puts the panel nearer its maximum power
  point.
- **Load monitor:** a second INA226 (0x41, 0.1 Ω) between the battery and the
  Feather's VBAT pin. The awake window is over 99.8% of the device's charge,
  and this monitor is powered for all of it, so it measures the cost of each
  wake. Battery-side monitoring was rejected: it is unpowered in deep sleep
  and the fuel gauge already reports state of charge.
- **Protection:** DW01A and FS8205A on the main board between the cell and the
  load, in addition to the cell's own protection board, so a replacement cell
  without one is still covered.
- **Feather supply:** the charger output feeds the FeatherS3D's VBAT pin, not
  3V3. LDO2's input is the VBAT/USB node, so feeding 3V3 would leave it
  unpowered. The Feather's own charger only runs on USB; both chargers are
  4.2 V CC/CV and share the cell harmlessly.
- **Fuel gauge:** the Feather's MAX17048 (I2C 0x36) sees the cell through VBAT
  and sits on the always-on LDO1, so its ModelGauge state survives deep sleep.
- **Sensor rail:** every sensor runs from LDO2 (GPIO39), which turns off in
  deep sleep. Anything powered elsewhere draws standby current all night.
- **I2C isolation:** a BSS138 pair, gated by LDO2, splits the bus. The
  Feather side keeps its own 10 kΩ pull-ups to the always-on 3V3; the sensor
  and cable side has 3.3 kΩ pull-ups to LDO2, strong enough for the 1-2 m hive
  cable. Without it, the always-on pull-ups feed the sleeping sensor rail
  through the sensors' I2C clamp diodes, half-powering it all night.

## Consequences

- The charger burns the panel-to-cell voltage difference as heat inside the
  case, about 0.2 W while charging and nothing once the cell is full.
- A full cell leaves the panel at open circuit. On a cold, bright day that can
  exceed the over-voltage threshold; the charger then stays off until the
  panel warms below it, which costs nothing while the cell is full.
- Status comes from ~CHG (IO5, low while charging, first cycle only) and ~PG
  (IO6, low when the panel is up), read with the ESP32's internal pull-ups.
  A full cell shows as PG low with CHG high.
- The BQ24210 is a WSON-10 with hidden leads: JLCPCB places it, but it cannot
  be inspected by eye or easily reworked.
- With EN low and no panel, the charger still draws 50-80 µA from the cell,
  about 3% of the average budget.
- Solar current is only sampled while awake, so panel output during deep sleep
  is invisible.
- The two protection circuits in series trip at slightly different voltages;
  whichever trips first wins, which is harmless.
