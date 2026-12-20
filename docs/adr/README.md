# Design decisions

Each record states a decision as it stands now. Numbers are never reused, so a superseded record stays as a pointer.

## Tools and boards

- [0001 KiCad for hardware design](0001-kicad-for-hardware-design.md)
- [0006 One KiCad project per board](0006-one-kicad-project-per-board.md)
- [0008 Fab-assembled PCBs around a soldered-on ESP32-S3 module](0008-fab-assembled-pcb-around-an-esp32-s3-module.md): the module, 3.3 V supply, sensor supply, I2C buses, USB, fuel gauge, box humidity
- [0002 Fab-assembled PCBs around a plugged-in FeatherS3D](0002-fab-assembled-pcb-around-the-feather.md): superseded by 0008

## Power

- [0003 Power architecture](0003-power-architecture.md): battery, charger, protection, monitors, low battery
- [0013 Battery and panel sizing](0013-battery-and-panel-sizing.md)

## Connections

- [0004 Connectors](0004-connectors.md): main board terminals and their pitches
- [0012 Hive cable](0012-hive-cable.md)

## In the hive

- [0005 Hive board sensors](0005-hive-board-sensors.md)
- [0007 Hive sensors on the centre top bars](0007-hive-sensors-on-the-centre-top-bars.md)

## Scale

- [0009 Four load cells joined at the platform](0009-four-load-cells-joined-at-the-platform.md)
- [0010 Load cell and ambient temperature probes](0010-load-cell-and-ambient-temperature-probes.md)
- [0011 Load cell ADC circuit](0011-load-cell-adc-circuit.md)
