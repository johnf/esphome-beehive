# Load cell and ambient temperature probes

## Context

The scale's four 50 kg cells drift by 0.3-1% of full scale per 10 °C on zero,
up to about 2 kg over a 10 °C day (ADR 0009), which hides a day's honey gain.
The drift can only be removed against a temperature that follows the cells,
with a slope fitted from each site's data. The sound research also wants an
outside air reference for brood temperature.

The cells are a few grams of aluminium between PLA cups and pads and timber
sleepers and rails, under the paver. The junction box stands on the concrete
blocks, which hold far more heat and follow the day hours later.

## Decision

- **Two waterproof DS18B20 probes on 1 m leads out of the junction box:** the
  load cell probe against one cell's frame inside its cup, and the ambient
  probe hung on the shaded south side of the stand, in air, at least 100 mm
  clear of the paver and blocks. Field testing may move the load cell probe to
  beside the junction box; the lead lets it move without opening the box.
- **To the main board on the load cell cable's spare pairs:** green for the
  load cell probe's data and ground, brown for the ambient probe's data and
  3.3 V, into a 4-way pluggable screw terminal at a different pitch from the
  battery thermistor terminal (ADR 0003, pitches in ADR 0004), which carries no
  supply.
- **Two 1-Wire buses, one probe each,** each on its own GPIO with a 4.7 kΩ
  pull-up to the switched sensor supply and an ESD clamp. The probes are off in
  deep sleep like the other sensors.
- **The firmware corrects the weight:** Hive Weight is Raw Weight minus a
  slope, in grams per °C, times the load cell temperature less 20 °C. The slope
  is a substitution, 0 until fitted, beside the weight calibration. Raw Weight
  is reported too, so the slope can be refitted.

Rejected:

- **The junction board's DS18B20 footprint:** it would follow the concrete
  blocks, not the cells. A lagging probe turns the weight-temperature line into
  a loop and leaves a daily wobble.
- **The battery's thermistor bead as a proxy:** it reads a heavy cell inside a
  closed box that warms while charging, around midday, when the cells warm too.
- **One shared bus:** each builder would copy the probes' 64-bit addresses from
  the boot log into their config, and could swap them.
- **Correcting in Home Assistant:** retunable without reflashing, but every
  builder would set it up, and the device's own Hive Weight would stay
  uncorrected.

## Consequences

- One probe stands for all four cells. Cells that drift differently, or a
  corner the afternoon sun reaches, still leave some error.
- The correction does nothing for creep after an inspection or for timber
  swelling in the wet.
- Until a slope is fitted, Hive Weight equals Raw Weight and readings are best
  compared at the same time of day.
- The ambient probe has no radiation shield, so a hot paver edge or reflected
  sun can lift its afternoon readings.
