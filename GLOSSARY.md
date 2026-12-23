# ESP32 Beehive Monitor

A solar-powered monitor under a beehive that listens to the colony, weighs the hive and measures the brood box air,
and reports to Home Assistant.

## Boards and cables

**Main board**:
The board in the **main box** under the hive, with the ESP32-S3, the charger, the **scale**'s ADC and
the power monitors.

**Hive board**:
The small board lying on the centre top bars of the brood box, under a printed cap, with the microphone and the
in-hive temperature and humidity sensor.

**Main box**:
The sealed printed box on the blocks under the paver that holds the **main board** and the **battery**.
_Avoid_: main case, enclosure

**Junction box**:
The sealed printed box on the blocks that holds the **junction board**.

**Junction board**:
The board in the **junction box** that joins the four **load cells** into one bridge; today a SparkFun Load Sensor
Combinator.
_Avoid_: Combinator, when meaning the role

**Hive cable**:
The Cat5e cable from the **main board** to the **hive board**, soldered at the hive end. It carries power and sensor
signals, not Ethernet.
_Avoid_: patch lead, network cable

**Position**:
A numbered way of a screw terminal, counted from the left. It may not match the footprint's pad number.
_Avoid_: pin, for a terminal

**Load cell cable**:
The Cat5e or Cat6 cable from the **junction board** to the **main board**, which also carries the **temperature probes**.

**Sensor supply**:
The switched 3.3 V that powers every sensor while the device is awake, and is off in deep sleep.
_Avoid_: sensor rail, LDO2

**Board bus**:
The I2C bus for the sensors on the **main board**.

**Hive bus**:
The I2C bus that runs up the **hive cable** to the **hive board**.

**Order files**:
What JLCPCB needs to make and assemble one board: its Gerbers and drill files, parts list and positions, published with
the schematic PDF.
_Avoid_: fabrication files, production files

**Revision**:
A numbered version of one board, printed on it as "REV 1" and tagged `main-rev1` or `hive-rev1`. Once published, it
never changes.
_Avoid_: version

## Power

**Battery**:
The single LiFePO4 cell that runs the device between sunny spells.
_Avoid_: cell, which means a **load cell**

**Thermistor bead**:
One of two small NTC sensors taped to the **battery**: one stops charging outside safe temperatures, the other reports
the battery's temperature.
_Avoid_: probe

**Thermistor terminal**:
The 4-way screw terminal on the **main board** that takes both **thermistor beads**.

**Battery-side ground**:
The **battery**'s negative after the reverse-polarity MOSFET, ahead of the sense resistor and protection MOSFETs. Only the
**fuel gauge**, its **thermistor bead** and the protection IC use it.
_Avoid_: cell-side ground, GND

**Board ground**:
The ground of everything else, beyond the sense resistor and protection MOSFETs. Marked GND.

**Fuel gauge**:
The chip that counts charge in and out of the **battery** and reports its state of charge.

**Solar monitor**:
The current monitor between the solar panel and the charger.

**Load monitor**:
The current monitor between the charger and the device's 3.3 V supply, which measures what each **wake** costs.
_Avoid_: battery monitor

**Wake**:
One five-minute cycle's awake time, in which the device measures, reports and goes back to deep sleep.

## Scale

**Scale**:
The four **load cells** under the paver, and the cups, pads, rails and sleepers that hold them.

**Load cell**:
One of the four half-bridge strain gauges the hive's weight rests on. Always written in full.
_Avoid_: cell

**Temperature probe**:
A waterproof DS18B20 on the **load cell cable**: the load cell probe beside the **load cells**, and the ambient probe
in the shade of the stand.
_Avoid_: thermistor, bead

**Weighed side**:
Everything the **load cells** carry: the paver, rails, pads and hive. The **unweighed side** is everything else on the
blocks, which must never touch it.
