# Load cell and ambient temperature probes

## Context

The scale's four 50 kg load cells drift by 0.3-1% of full scale per 10 °C on zero, up to about 2 kg
over a 10 °C day (ADR 0009), which hides a day's honey gain. The drift can only be removed against a
temperature that follows the load cells, with a slope fitted from each site's data. The sound
research also wants an outside air reference for brood temperature.

The load cells are a few grams of aluminium between PLA cups and pads and timber sleepers and rails,
under the paver. The junction box stands on the concrete blocks, which hold far more heat and follow
the day hours later.

## Decision

- **Two waterproof DS18B20 probes on 1 m leads out of the junction box:** the load cell probe
  against one load cell's frame inside its cup, and the ambient probe hung on the shaded south side
  of the stand, in air, at least 100 mm clear of the paver and blocks. Field testing may move the
  load cell probe to beside the junction box; the lead lets it move without opening the box.
- **To the main board on the load cell cable's spare pairs:** green for the
  load cell probe's data and ground, brown for the ambient probe's data and
  3.3 V, on the same 8-way terminal as the bridge (positions in ADR 0009).
- **Two 1-Wire buses, one probe each,** each on its own GPIO with a 4.7 kΩ
  pull-up to the switched sensor supply, an ESD clamp at the terminal (ADR 0011)
  and 100 Ω between the clamp and the GPIO. The probes are off in deep sleep like
  the other sensors.
- **The probes' 3.3 V leaves the board through about 50 Ω:** two 100 Ω 1206
  resistors (C17901) in parallel, the part the hive cable uses (ADR 0012). A short
  in the cable or a probe then draws at most 66 mA and can't pull down the sensor
  supply. Both probes converting draw up to 3 mA, which leaves them about 3.1 V,
  above their 3.0 V minimum.
- **The firmware corrects the weight:** Hive Weight is Raw Weight minus a
  slope, in grams per °C, times the load cell temperature less 20 °C. The slope
  is a substitution, 0 until fitted, beside the weight calibration. Raw Weight
  is reported too, so the slope can be refitted.

Rejected:

- **The junction board's DS18B20 footprint:** it would follow the concrete blocks, not the load
  cells. A lagging probe turns the weight-temperature line into a loop and leaves a daily wobble.
- **The battery's thermistor bead as a proxy:** it reads a heavy load cell inside a closed box that
  warms while charging, around midday, when the load cells warm too.
- **One shared bus:** each builder would copy the probes' 64-bit addresses from
  the boot log into their config, and could swap them.
- **No resistor in the probes' 3.3 V:** a wet cable or a failed probe would pull
  down the supply every sensor shares, and probably reset the board each wake.
- **A single 100 Ω, as on the hive cable:** both probes converting could drop
  0.3 V, which takes them below 3.0 V.
- **Correcting in Home Assistant:** retunable without reflashing, but every
  builder would set it up, and the device's own Hive Weight would stay
  uncorrected.

## Consequences

- One probe stands for all four load cells. Load cells that drift differently, or a corner the
  afternoon sun reaches, still leave some error.
- The correction does nothing for creep after an inspection or for timber
  swelling in the wet.
- Until a slope is fitted, Hive Weight equals Raw Weight and readings are best
  compared at the same time of day.
- The ambient probe has no radiation shield, so a hot paver edge or reflected
  sun can lift its afternoon readings.
