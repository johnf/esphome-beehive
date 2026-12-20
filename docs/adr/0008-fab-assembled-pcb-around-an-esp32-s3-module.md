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
- **What the board provides in place of the Feather:**
  - **3.3 V supply:** a TI TPS63802 buck-boost (C2845237) with a 0.47 µH
    inductor (WIP252012P-R47ML, C964119), fed from the cell through the load
    INA226, with 10 µF in (C96446), two 22 µF out (C45783), and 560 kΩ over
    100 kΩ on FB for 3.3 V from its 0.5 V reference (C23203, C25803). A
    buck-boost holds 3.3 V from a full lithium-ion cell down to an empty
    LiFePO4 one, so the rail doesn't depend on the chemistry #16 chooses. Its
    11 µA quiescent current costs about 0.26 mAh a day, under 0.2% of the
    180 mAh used.
  - **USB:** a USB-C socket (C2765186) wired to the ESP32-S3's native USB
    (GPIO19 and GPIO20) for flashing and logs, with 5.1 kΩ pull-downs on CC1
    and CC2 (C23186). Another SRV05-4 (C558418), the board's existing ESD
    array, clamps D+, D- and VBUS at the socket.
  - **USB charging:** VBUS feeds the charger's input through an SS14 Schottky
    diode (C2480), joining the panel after the solar INA226, so USB charge
    current isn't counted as solar. A cell can be topped up after a long wet
    spell without taking it out. A Schottky's leakage, which ADR 0003 rejects
    for the panel diode, is harmless here: with USB unplugged, the only path
    for reverse current out of VBUS is the ESD array. USB then reaches the
    charger at about 4.6 V, so it charges only if the charger's input
    regulation sits below that: the BQ24210's 5.0 V, set for the panel, would
    stop it. If the charger #16 chooses can't charge from 4.6 V, or needs more
    than a diode to share its input, USB charging is dropped instead.
  - **Sensor supply:** an AO3401A P-channel MOSFET (C15127, a Basic part)
    switches 3.3 V to the sensors, with a 10 kΩ pull-up (C25804) from gate to
    3.3 V. A GPIO pulls the gate low to turn the sensors on. In deep sleep the
    GPIO floats and the pull-up holds the supply off, so no GPIO hold is
    needed. A 1 kΩ series gate resistor (C21190) and 100 nF from gate to
    source (C14663) slow the turn-on to a few hundred microseconds, so
    charging the sensors' decoupling and the hive cable doesn't pull the 3.3 V
    rail into a brown-out reset. Layout checks the values against the
    sensor-side capacitance. The gate GPIO must not be one of GPIO33-37
    (below).
  - **I2C pull-ups:** one 3.3 kΩ pair, strong enough for the 1-2 m hive cable,
    to the switched sensor supply. Nothing on the bus is powered in deep
    sleep, so the bus needs no isolation.
  - **Buttons:** BOOT on GPIO0 and RESET on EN (TS-1187A, C318884), with a
    10 kΩ pull-up (C25804) and 1 µF (C15849) on EN as Espressif recommends, so a
    board whose firmware won't start can still be flashed over USB.
  - **Battery reading:** the load INA226 (0x41) already sees the cell on its
    bus-voltage pin, so the firmware reports battery voltage from it.
- **Boards:**
  - JLCPCB fabricates and assembles everything, through-hole parts included.
    It was the cheapest for runs of 1-10 boards built from LCSC stock in
    October 2026.
  - Two boards: a main board under the hive and a hive board on the centre top
    bars (ADR 0007), joined by a cable (ADR 0004). The hive board holds only
    the SHT40, the microphone and decoupling.
  - Both boards are as small as sensible; the case is redesigned around them.
  - Two layers, with the bottom kept as an almost unbroken ground plane under
    the NAU7802. Four layers were wanted for a forgiving first layout if they
    cost under about US$20 more, but five 72 x 56 mm boards quoted at US$74
    against US$4.
  - The first revision is the JLCPCB minimum order, with test pads on every
    power rail and on the I2C and I2S lines.
  - Firmware is not kept compatible with the stripboard units. Pins, addresses
    and rails can change where the layout benefits.

Rejected:

- **Keeping the FeatherS3D:** it ties the cell to lithium-ion, or to LiFePO4
  with a battery switch for USB and a rail below 3.3 V at low charge. It costs
  about US$15 more a board (below), and adds 8-11 mm of stack height.
- **ESP32-S3-WROOM-1-N16R8**, as the potential future design suggests: its
  octal PSRAM limits it to 65 °C, too close to a hot box's 45-50 °C plus the
  module's own heat. 2 MB of PSRAM is enough.
- **Keeping a MAX17048 fuel gauge:** LiFePO4's voltage is nearly flat over
  most of its charge, so the percentage would be rough. Battery voltage and
  the two INA226s show whether the cell is charging and when it is nearly
  empty, and the gauge would be one more Extended part.
- **USB that flashes but doesn't charge:** it saves one Basic diode, and
  leaves taking the cell indoors as the only way to charge it by hand.
- **An LDO in place of the buck-boost:** from a 3.2 V LiFePO4 cell it would be
  in dropout during WiFi bursts.

### Cost

Per board, for a run of five, at JLCPCB's catalogue prices on 20 December
2026. JLCPCB charges about US$3 per order for each unique Extended part.

| | FeatherS3D | Module |
|---|---|---|
| Parts that differ | FeatherS3D US$22.00 (Mouser, one unit), two female headers US$0.35 | Module US$4.64, TPS63802 US$0.95, inductor US$0.03, USB-C US$0.07, Basic passives, diode, buttons, MOSFET and ESD array about US$0.31: US$6.00 |
| Extended part fees | 2 headers: US$6 per order, US$1.20 a board | Module, TPS63802, inductor, USB-C: US$12 per order, US$2.40 a board |
| **Per board** | **about US$23.55** | **about US$8.40** |

The module saves about US$15 a board. Not counted: the Feather's shipping,
JLCPCB's hand-soldering of its through-hole headers, and the cell and charger,
which are #16's.

## Consequences

- A dead module means a new main board, not a quick swap.
- The antenna, USB and buck-boost are new layout on the first revision. A
  mistake in any of them means a second order.
- The antenna is fixed when the board is assembled: an external one means
  ordering the -1U.
- Battery state is a voltage, not a percentage, until the firmware estimates
  one.
- USB charging is invisible to both INA226s: the solar one sits before the
  diode joins, and the load one sees only what the board draws. It shows only
  as the battery voltage rising.
- The board runs from the cell, not from USB. Whether it can be flashed with
  no cell fitted depends on whether #16's charger has a power path.
- The firmware changes with the board: 8 MB of flash, not the Feather's 16 MB;
  a sensor supply pin that is active low; no MAX17048; and the ESP32's
  internal I2C pull-ups turned off, which ESPHome turns on by default. It must
  leave the I2C and I2S pins undriven while the sensor supply is off, or the
  module powers the sensors through their clamp diodes.
- The free GPIOs change: GPIO19 and GPIO20 are USB, and GPIO0, GPIO3, GPIO45
  and GPIO46 are strapping pins. GPIO33-37, which octal PSRAM takes on other
  variants, are free on the N8R2, but they are powered from the flash supply,
  which turns off in deep sleep. Nothing pulled up or driven during deep sleep
  goes on them.
