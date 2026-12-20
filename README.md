# ESP32 Beehive Monitor

A solar-powered monitor that sits under a beehive and reports to Home Assistant.
It listens to the colony, weighs the hive and measures the air in the brood box,
so you can see how the bees are doing without opening it.

## What it tells you

- **Colony sound**: whether the colony is humming, quiet or silent for days,
  and how strongly its buzz is modulated, a sign of colony strength
- **Queen piping**: tooting and quacking from virgin queens, so an afterswarm
  is likely. Piping comes after the first swarm, not before it, unless the hive
  has just been opened
- **Weight**: the whole hive on four 50 kg load cells, for nectar flow and stores
- **Brood box climate**: temperature and humidity inside the hive
- **Power**: solar input, battery level and what each reading costs

The device wakes every five minutes, takes its readings, sends them to Home
Assistant over WiFi and sleeps again, using about 180 mAh a day (measured on
the stripboard build, 21 November to 20 December 2026). In Sydney a
3 W solar panel keeps it running through winter; with no sun at all a full
2000 mAh battery lasts about 8 days. Elsewhere, scale the battery and panel
([sizing](docs/building.md#battery-and-panel)).

## Status

The monitor is moving from a hand-built stripboard prototype to two
fab-assembled PCBs: a main board under the hive and a hive board inside the
brood box, joined by a network patch lead. The PCBs are designed but not yet
ordered, and the firmware on `main` targets them.

The stripboard build, its wiring and its firmware live on the
[`stripboard`](https://github.com/johnf/esphome-beehive/tree/stripboard) branch.

## Getting started

1. [Build it](docs/building.md): order the boards and the other parts,
   assemble them and print the case.
2. [Set it up](docs/setup.md): install the firmware with ESPHome, add it to Home
   Assistant and calibrate the scale.
3. [Use it](docs/using.md): what each sensor means, the dashboard, alerts and
   troubleshooting.

## More

- [How it works](docs/how-it-works.md): the audio analysis, the measurement
  cycle and the power system
- [Development](docs/development.md): building the firmware, the KiCad
  projects and the case model
- [Design decisions](docs/adr/): why it is built the way it is
- [Potential future design](docs/potential-future-design.md): a clean-sheet
  design to compare against, not yet adopted

## References

- [Decoding the Behavior of a Queenless Colony Using Sound Signals](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10669568/):
  source of the queenless frequency bands
- [Abdollahi et al. 2026, Modulation Tensorgrams for Colony Strength](https://arxiv.org/abs/2607.20386):
  basis for the modulation spectrum sensors
- [ESPHome](https://esphome.io/) and the [ESP-DSP library](https://github.com/espressif/esp-dsp)

## Licence

ISC License. See [LICENSE](LICENSE).
