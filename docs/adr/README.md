# Design decisions

Each record states a decision as it stands now. Numbers are never reused, so a superseded record stays as a pointer.

## Where to find

| Looking for | Record |
|---|---|
| Main board's GPIO pin map | [0008](0008-fab-assembled-pcb-around-an-esp32-s3-module.md) |
| What runs from the sensor supply, and the two I2C buses | [0008](0008-fab-assembled-pcb-around-an-esp32-s3-module.md) |
| Hive cable's order and colours | [0012](0012-hive-cable.md) |
| Load cell cable's order and colours | [0009](0009-four-load-cells-joined-at-the-platform.md) |
| Thermistor terminal's order, and the two grounds | [0015](0015-battery-protection-and-fuel-gauge.md) |
| Terminal parts, pitches and position 1 | [0004](0004-connectors.md) |
| Main board's size, zones, layers, finish and test pads | [0014](0014-main-board-layout-and-fabrication.md) |
| Hive board's size, height limit, layers and finish | [0007](0007-hive-sensors-on-the-centre-top-bars.md) |
| Microphone's circuit and footprint | [0005](0005-hive-board-sensors.md), and its data line in [0012](0012-hive-cable.md) |
| A part's number and datasheet | [Datasheets](../datasheets/README.md) |

## Tools and boards

- [0001 KiCad for hardware design](0001-kicad-for-hardware-design.md): the tools, the shared
  libraries and the checks
- [0006 One KiCad project per board](0006-one-kicad-project-per-board.md): why the two boards aren't
  on one panel
- [0008 Fab-assembled PCBs around a soldered-on ESP32-S3
  module](0008-fab-assembled-pcb-around-an-esp32-s3-module.md): the module, 3.3 V supply, sensor
  supply, I2C buses, USB, box humidity, pin map
- [0014 Main board layout and fabrication](0014-main-board-layout-and-fabrication.md): size, zones,
  layers, finish, holes, test pads
- [0002 Fab-assembled PCBs around a plugged-in
  FeatherS3D](0002-fab-assembled-pcb-around-the-feather.md): superseded by 0008

## Power

- [0003 Power architecture](0003-power-architecture.md): battery chemistry, charger, solar and load
  monitors, low battery
- [0015 Battery protection and fuel gauge](0015-battery-protection-and-fuel-gauge.md): the battery's
  negative lead, the two grounds, thermistor beads
- [0013 Battery and panel sizing](0013-battery-and-panel-sizing.md): capacity, panel size and days
  without sun

## Connections

- [0004 Connectors](0004-connectors.md): main board terminals and their pitches
- [0012 Hive cable](0012-hive-cable.md): wires, termination, surge protection and data timing

## In the hive

- [0005 Hive board sensors](0005-hive-board-sensors.md): microphone, temperature and humidity, and
  their protection
- [0007 Hive sensors on the centre top bars](0007-hive-sensors-on-the-centre-top-bars.md): where the
  hive board sits, and its size

## Scale

- [0009 Four load cells joined at the platform](0009-four-load-cells-joined-at-the-platform.md):
  load cells, junction box and load cell cable
- [0010 Load cell and ambient temperature probes](0010-load-cell-and-ambient-temperature-probes.md):
  the probes, their buses and the weight correction
- [0011 Load cell ADC circuit](0011-load-cell-adc-circuit.md): supply, gain, clamps and input filter
