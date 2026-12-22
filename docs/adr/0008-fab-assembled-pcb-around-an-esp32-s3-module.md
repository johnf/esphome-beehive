# Fab-assembled PCBs around a soldered-on ESP32-S3 module

## Context

The stripboards work but their joints and jumpers flex and corrode in a hive,
each unit takes hours to build, and the modules make the boards large. Most
modules (INA226, NAU7802, SHT40, the charger, the microphone) are one chip
and a few passives, so the boards carry those chips instead.

The first PCB design plugged in a FeatherS3D, which brought the ESP32-S3,
USB, two LDOs, a switched sensor rail (LDO2 on GPIO39), a MAX17048 fuel gauge
and a 4.2 V USB charger. That ties the cell to lithium-ion. The main box sits
sealed under a hive through a Sydney summer, where LiFePO4 tolerates heat far
better ([#16](https://github.com/johnf/esphome-beehive/issues/16)). On
LiFePO4 the Feather's USB charger would overcharge the cell past its 3.6 V,
and its LDO would run in dropout from a 3.2 V cell. Nobody has built the
boards yet, so replacing the Feather costs a re-layout and nothing for
builders.

## Decision

- **Module:** an ESP32-S3-WROOM-1-N8R2 (LCSC C2913204), soldered to the main
  board by JLCPCB. It is rated to 85 °C, and its 2 MB of quad PSRAM holds a
  10 s audio capture (240-480 KB at ADR 0005's 12 kHz) for clip upload
  ([#23](https://github.com/johnf/esphome-beehive/issues/23)). It sits at a
  board edge with its antenna over the edge, or with copper kept out from
  under and around the antenna on every layer, as Espressif's hardware design
  guidelines require. The ESP32-S3-WROOM-1U-N8R2 (C3013944) has the same
  footprint and a U.FL connector, and is fitted instead if WiFi from under the
  hive proves weak.
- **Around the module:**
  - **3.3 V supply:** a TI TPS63802 buck-boost (C2845237), fed from the
    charger's SYS output (ADR 0003) through the load INA226. A buck-boost holds
    3.3 V from the charger's 4.5 V down to an empty LiFePO4 cell (ADR 0003).
    - Inductor: 0.47 µH, Sunlord WPN252012ER47MT (C317620). It saturates at 7 A
      worst case, above the converter's 5.75 A maximum current limit.
    - Capacitors: one 22 µF in and two out (C45783). A 10 µF 0603 input would
      probably keep less than the 4 µF TI requires at 4.5 V.
    - Feedback: 510 kΩ over 91 kΩ (C23192, C23265) for 3.3 V from its 0.5 V
      reference. TI's limit for the lower resistor is 100 kΩ.
    - EN goes to VIN, MODE to ground for power-save mode, and PG is unconnected.
    - Its 11 µA quiescent current and the divider's 5 µA cost about 0.4 mAh a
      day, about 0.2% of the 210 mAh used.
  - **USB:** a USB-C socket (C2765186) wired to the ESP32-S3's native USB
    (GPIO19 and GPIO20) for flashing and logs, with 5.1 kΩ pull-downs on CC1
    and CC2 (C23186). Another SRV05-4 (C558418), the board's existing ESD
    array, clamps D+, D- and VBUS at the socket. USB carries data only: VBUS
    powers nothing and charges nothing, and the board always runs from the
    charger's SYS output. A cell too flat to run the board is charged indoors
    on a bench charger.
  - **Sensor supply:** an AO3401A P-channel MOSFET (C15127, a Basic part) switches 3.3 V to the
    sensors, with a 10 kΩ pull-up (C25804) from gate to 3.3 V. A GPIO pulls the gate low to turn the
    sensors on. In deep sleep the GPIO floats and the pull-up holds the supply off, so no GPIO hold
    is needed. A 1 kΩ series gate resistor (C21190) and 100 nF from gate to source (C14663) slow the
    turn-on to a few hundred microseconds, so charging the sensors' decoupling and the hive cable
    doesn't pull the 3.3 V rail into a brown-out reset. Layout checks the values against the
    sensor-side capacitance. Everything that senses runs from it: both INA226s, the NAU7802, the box
    SHT40, both I2C buses' pull-ups, the probes and the hive board. Only the module and its own
    parts run from the 3.3 V that stays on, and only the fuel gauge and the protection IC from the
    battery.
  - **I2C buses:** two, one per ESP32-S3 controller, both pulled up to the switched sensor supply.
    The board bus carries the fuel gauge, the NAU7802, both INA226s and the box SHT40, with a 10 kΩ
    pair. The hive bus goes only up the hive cable to the SHT40, with a 3.3 kΩ pair strong enough
    for the hive cable (ADR 0012). A wet, chewed or propolised cable that holds SDA or SCL low then
    stops the hive's readings and nothing else, which no firmware bus recovery could fix on a shared
    bus. The fuel gauge is the only part powered in deep sleep, and its open-drain pins can't feed
    the bus, so neither bus needs isolation.
  - **Buttons:** BOOT on GPIO0 and RESET on EN (TS-1187A, C318884), with a
    10 kΩ pull-up (C25804) and 1 µF (C15849) on EN as Espressif recommends, so a
    board whose firmware won't start can still be flashed over USB.
  - **Box humidity:** an SHT40-AD1F (C7461846, 0x44) on the board bus. The boxes are PLA (ADR 0003),
    whose O-ring seals relax in summer heat, so humidity rising inside the sealed box is the first
    sign water can get in, in time to reprint the box before the board corrodes. It is the same part
    as the hive board's, so the hive SHT40 being on its own bus avoids the address clash. About
    US$1.50 and a US$3 Extended part fee per order. Rejected:
    - An expansion header for later sensors: anything outside the box needs
      a new gland and cable, which is a redesign anyway, and box humidity was
      the only sensor worth adding inside it.
  - **Fuel gauge:** a MAX17260 in its 3 × 3 mm TDFN-14 (MAX17260SETD+,
    C350946), which supports LiFePO4, powered from the cell at all times. It counts the charge
    in and out of the cell through a 10 mΩ sense resistor in the cell's
    negative lead (C7467248), including the solar charge that arrives while
    the board sleeps, and corrects the count against the cell's voltage
    whenever that is unambiguous: full at the end of charge, or nearly empty.
    It reports state of charge, remaining capacity, battery voltage and
    current, and learns the cell's real capacity as it ages. Its thermistor
    input takes one of the cell's thermistor beads (ADR 0003), in place of a
    GPIO. It draws 5.1 µA, about 0.12 mAh a day, and sits at I2C
    address 0x36, as the Feather's MAX17048 did.
    - It needs 100 nF on BATT (C14663) and 470 nF on REG (C1623), both to its
      own ground, which is the cell-side one. CSPH goes to BATT. GND, CSPL and
      the pad join at the chip, and one trace from there and one from CSN run to
      either side of the sense resistor, carrying nothing else.
    - SDA and SCL each have 150 Ω (C22808) in series at the gauge, as on Analog
      Devices' evaluation kit. While the protection IC has the cell cut off,
      the gauge's ground and the ESP32-S3's can differ by about 0.7 V (an
      estimate), past the -0.3 V limit of those pins. The resistors hold the
      current to a few milliamps, though not the voltage inside the limit.
    - ALRT goes to the gauge's ground. Rejected:
      - ALRT to a GPIO, to wake the device between wakes: it takes a pin and a
        pull-up, and the same alerts can be read over I2C every five minutes.
        Nothing has to react sooner, because the charger and the protection IC
        act without the firmware.
- **Boards:**
  - JLCPCB fabricates and assembles everything, through-hole parts included.
    It was the cheapest for runs of 1-10 boards built from LCSC stock in
    October 2026.
  - Two boards: a main board under the hive and a hive board on the centre top
    bars (ADR 0007), joined by a cable (ADR 0012). The hive board holds only
    the SHT40, the microphone, decoupling, and the cable's ESD and
    termination parts.
  - The hive board is 40 × 30 mm (ADR 0007). The main board is about 92 × 65 mm, because the main
    box is built around it and has to hold the battery too. That puts an M3 hole in each corner and
    leaves room to probe and rework the first boards. Rejected:
    - 80 × 60 mm: everything fits, but one hole moves inboard, behind the solar
      and battery terminals, and USB-C sits 1 mm from the thermistor terminal.
  - The main board's zones, seen from above with the antenna at the top:
    - Bottom edge, left to right: solar, hive cable, load cell cable.
    - Left edge, top to bottom: USB-C, battery thermistors, battery. The fuel
      gauge and the battery's protection sit behind them.
    - The solar parts and the charger are above the solar and hive cable
      terminals, with the buck-boost above the charger.
    - The module is on the top edge, right of centre, its antenna fully over the
      edge. The serial holes and buttons are to its right.
    - The NAU7802 is above the load cell cable's terminal, its analogue side
      facing it, at least 30 mm from the buck-boost's inductor.
    - The box SHT40 is near the right edge, at least 30 mm from the module and
      50 mm from the charger, measured between centres.
  - The main board has four layers: parts and tracks on top, an unbroken ground
    plane with no tracks on the first inner layer, 3.3 V and the other supplies
    on the second, and crossing tracks with a ground fill on the bottom. Under
    the NAU7802 the second inner layer is ground too. Parts go on the top only,
    which keeps JLCPCB's cheaper Economic assembly, and vias are 0.3 mm or
    larger, because 0.2 mm adds US$37 or more an order.
  - The main board is 1.6 mm thick, green, with an ENIG finish: gold over nickel.
    ENIG leaves the pads flat under the charger and fuel gauge, whose 0.4 mm pitch
    is the finest Economic assembly takes, and keeps bare test pads from
    corroding in a damp box. Rejected:
    - Lead-free HASL: US$13.20 for five bare boards against US$25.30 (JLCPCB, 23
      December 2026, 92 × 65 mm), but its pads are uneven, and a bad joint under a
      chip is hard to see.
    - 1.2 mm: the same price, but it flexes more as plugs go in. 2.0 mm costs
      US$88 with ENIG.
  - The main board's four M3 holes are 3.2 mm, unplated, and 3.7 mm in from both
    edges. No part or copper comes within 3.5 mm of their centres on any layer,
    which leaves room for a 7 mm washer. The posts are plastic, so there is
    nothing to ground.
  - The hive board's layers and finish are in ADR 0007.
  - The first revision is the JLCPCB minimum order, with test pads on every power rail and signal
    that no terminal screw reaches. That is eight on the main board: the charger's input (after the
    reverse-polarity MOSFET), SYS, 3.3 V, the sensor supply, the board bus's SDA and SCL, the
    NAU7802's DRDY (ADR 0011), and the cell-side ground. They are 1.5 mm, labelled, and on top, so
    they can be reached in the box. The last is marked "not GND", because an earthed scope clip
    there bypasses the battery protection. Two holes take soldered ground loops for a clip, one by
    the buck-boost and one by the NAU7802. Rejected:
    - Pads on the lines that reach a screw too, such as the hive bus and the
      microphone's: about twice the pads, and extra copper on the load cell
      signals.
    - A 0 Ω link after the buck-boost, to isolate it or measure the module's
      sleep current: a meter in the battery lead reads the whole board's, and
      lifting the load monitor's shunt cuts the buck-boost's input.
  - UART0 (GPIO43 and GPIO44) comes out on three unfitted 2.54 mm holes, GND,
    TX and RX. Native USB drops out in deep sleep and whenever the chip loses
    power, so it misses the first lines after each. A serial adapter on UART0
    stays connected, and can also flash a board whose USB is wired wrongly.
  - The module's ground pad takes 0.3 mm holes. KiCad's stock footprint has
    0.2 mm ones.
  - Firmware is not kept compatible with the stripboard units. Pins, addresses
    and rails can change where the layout benefits.

- **Pins on the main board:**

  | Signal | GPIO |
  |---|---|
  | Charger /CE, STAT1, STAT2 | 4, 5, 6 |
  | Hive cable CLK, SCL, SDA, DATA | 9, 10, 11, 12 |
  | Board bus SDA, SCL | 13, 14 |
  | USB D−, D+ (fixed) | 19, 20 |
  | Sensor supply gate | 21 |
  | Ambient probe | 38 |
  | Load cell probe | 40 |
  | BOOT button (fixed) | 0 |
  | UART0 TX, RX (fixed) | 43, 44 |

  The sensor supply's gate stays on GPIO21: GPIO1-18 pulse low at power-up,
  which would switch the sensors on for a moment. The I2C, microphone and
  1-Wire signals can swap pins if that makes the tracks simpler.

Rejected:

- **Keeping the FeatherS3D:** it ties the cell to lithium-ion, or to LiFePO4 with a battery switch
  for USB and a rail below 3.3 V at low charge. It costs about US$12 more a board (below), and adds
  8-11 mm of stack height.
- **ESP32-S3-WROOM-1-N16R8**, as the potential future design suggests: its
  octal PSRAM limits it to 65 °C, too close to a hot box's 45-50 °C plus the
  module's own heat. 2 MB of PSRAM is enough.
- **No fuel gauge, reading battery voltage from the load INA226:** LiFePO4
  sits at about 3.2-3.3 V from roughly 20% to 90% full, so voltage only warns
  when the cell is nearly empty. The INA226s are off in deep sleep, so they
  can't count the charge instead.
- **A MAX17048, as on the Feather:** it estimates charge from voltage alone,
  which LiFePO4's flat curve defeats, and doesn't support LiFePO4.
- **A MAX17262:** the same algorithm with the sense resistor built in, and
  more stock (349), but no thermistor input.
- **USB charging through a diode into the charger:** the BQ25185 (ADR 0003)
  would accept it, but it means a second input to protect for a top-up that a
  bench charger does as well.
- **A switch between running from the cell and from USB:** it only helps
  flashing a board with no cell, which updates over WiFi make rare.
- **Two layers for the main board:** every track that crosses another would cut
  the ground plane between the buck-boost and the NAU7802's 16 µV per kg
  signal, and a noisy scale means a second order. It saves only US$6-10 on five
  72 × 56 mm boards (JLCPCB, 22 December 2026, normal build time), and nothing
  on assembly.
- **A GPIO on the buck-boost's MODE pin,** so the firmware could force constant
  switching while it records: at the awake device's 40 mA or so, power-save
  bursts come at 40 kHz or more, above the 6 kHz the microphone records, and
  their ripple of about 15 mV is some 96 dB below its full scale. Constant
  switching is about 80% efficient there, against 91%. The pin is under the
  chip, so changing this later needs a new board.
- **An LDO in place of the buck-boost:** from a 3.2 V LiFePO4 cell it would be
  in dropout during WiFi bursts.

### Cost

Per board, for a run of five, at JLCPCB's catalogue prices on 20 December
2026. JLCPCB charges about US$3 per order for each unique Extended part.

| | FeatherS3D | Module |
|---|---|---|
| Parts that differ | FeatherS3D US$22.00 (Mouser, one unit), two female headers US$0.35 | Module US$4.64, TPS63802 US$0.95, MAX17260 US$1.84, inductor US$0.06, sense resistor US$0.03, USB-C US$0.07, Basic passives, buttons, MOSFET and ESD array about US$0.29: US$7.88 |
| Extended part fees | 2 headers: US$6 per order, US$1.20 a board | Module, TPS63802, MAX17260, inductor, sense resistor, USB-C: US$18 per order, US$3.60 a board |
| **Per board** | **about US$23.55** | **about US$11.48** |

The module saves about US$12 a board. Not counted: the Feather's shipping,
JLCPCB's hand-soldering of its through-hole headers, and the cell and charger,
which are #16's.

## Consequences

- A dead module means a new main board, not a quick swap.
- The antenna, USB and buck-boost are new layout on the first revision. A
  mistake in any of them means a second order.
- The antenna is fixed when the board is assembled: an external one means
  ordering the -1U.
- The gauge's first reading after a cell is fitted is a guess from its resting
  voltage, rough in the middle of LiFePO4's range. It becomes accurate the
  first time the cell fills or nears empty, which a sunny day does, and its
  capacity estimate improves over the first few cycles.
- The TDFN can be reworked with hot air. The 1.4 × 1.5 mm wafer-level package
  (MAX17260SEWL+T) was rejected: its centre ball can't escape without
  via-in-pad, and it can't be inspected or reworked. Check the TDFN's LCSC
  stock before the order; it is in production at Analog Devices, so it can be
  pre-ordered with the first boards, as the SHT40 is. The MAX17262 is the
  fallback, at the cost of the thermistor input.
- ESPHome has no MAX17260 component, so the firmware needs one of its own,
  beside `bee_audio`.
- Flashing over USB needs a cell fitted.
- The firmware changes with the board: 8 MB of flash, not the Feather's 16 MB;
  a sensor supply pin that is active low; the MAX17260 in place of the
  MAX17048; and the ESP32's internal I2C pull-ups turned off, which ESPHome
  turns on by default. It must leave the I2C and microphone pins undriven while the
  sensor supply is off, or the module powers the sensors through their clamp
  diodes.
- The free GPIOs change: GPIO19 and GPIO20 are USB, and GPIO0, GPIO3, GPIO45 and GPIO46 are
  strapping pins. GPIO35-37, which octal PSRAM takes on other variants, are free on the N8R2, but
  they are powered from the flash supply, which turns off in deep sleep. Nothing pulled up or driven
  during deep sleep goes on them.
