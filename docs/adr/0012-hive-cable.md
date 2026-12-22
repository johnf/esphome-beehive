# Hive cable

## Context

The hive board on the centre top bars (ADR 0007) carries the SHT40 and the IM73D122 PDM microphone
(ADR 0005), and the main board under the hive reads them. Between them run up to a metre of cable,
a 1.536 MHz PDM clock, an I2C bus and a 3.3 V feed, through a hive full of moisture, propolis and
bees. Vendors are cautious about PDM past 15-20 cm, because of load and termination. The timing and
signal integrity evidence is in [Choosing a microphone](../research/microphone.md#the-hive-cable).

## Decision

- **Cable:** Cat5e with a jacket at most 5.5 mm across, at most 1 m. The real run, across the top,
  down the side and under the stand, is 60-100 cm, and the PDM timing was worked for 1 m (see
  **Data timing**).
- **Wires**, in the same order on the main board's terminal and the hive board's pads. Each signal is
  twisted with its return, and each pair lands on neighbouring positions:

  | Position | Colour | Conductor | Main board end | Hive board end |
  |---|---|---|---|---|
  | 1 | white-orange | CLK | about 68 Ω source termination | unfitted 10-22 pF at the microphone's clock pin |
  | 2 | orange | GND | | |
  | 3 | white-green | SCL | hive I2C bus, 3.3 kΩ pull-up | |
  | 4 | green | GND | | |
  | 5 | blue | 3V3 | through 100 Ω | decoupling |
  | 6 | white-blue | SDA | hive I2C bus, 3.3 kΩ pull-up | |
  | 7 | white-brown | GND | | |
  | 8 | brown | DATA | | 100 Ω in series, then the unfitted buffer footprint, bridged by 0 Ω, at the microphone |

  The clock's source resistance, the pin's own plus the resistor, should total about 100 Ω to match
  the pair. Much more and the first step at the microphone lands near its 0.65 × VDD input
  threshold, which risks double-clocking; the microphone also needs edges under 13 ns. So the pin
  runs at its default drive strength with about 68 Ω, and the value is checked on the first board.
  Position 7 is the data line's return, tied to ground at both ends with no GPIO, so it is a solid
  return whatever the firmware does. The I2C lines have no series resistors.
- **I2C:** the cable is the main board's hive bus, on the ESP32-S3's second controller, not the bus
  the main board's own sensors share (ADR 0008). A wet, chewed or propolised cable that holds SDA or
  SCL low then stops the hive's readings and nothing else.
- **3V3:** leaves the main board through 100 Ω in a 1206 package (C17901), so a short in the cable
  or at its joints draws at most 33 mA (0.11 W) and can't pull down the sensor supply. The hive
  draws about 1.5 mA and sees about 3.15 V, within both sensors' range. The resistor and the
  microphone's 10 µF filter its supply above about 160 Hz; the datasheet's 1 µF would start at about
  1.3 kHz. The SHT40's heater can't be used: even its lowest setting drops 0.6-1 V across the
  resistor.
- **ESD:** two SRV05-4 arrays (C558418) at each end clamp every line, 3V3 included. Their VP pin is
  left open, so the steering diodes can't back-power the sensor supply while it is off (ADR 0008).
  At up to 1.45 mm they are the hive board's tallest parts, and set its height limit (ADR 0007).
- **Main board end:** an 8-way pluggable screw terminal beside the gland (ADR 0004 says why not
  RJ45). The pairs stay twisted right up to the screws.
- **Hive board end:** soldered to pads near the middle of one 40 mm edge, over the gap, in the order
  above. There is no room for a connector: the lowest 8-way wire-to-board connector, JST-SH, is
  about 3 mm tall against the 1.6 mm allowed (ADR 0007). A small cable tie through two slots between
  that edge and the pads holds the jacket, so lifting the board by its cable pulls on the board, not
  the joints. The pads are plated holes in two staggered rows, odd positions nearest the edge, and
  the wires come up through them from the gap. With their insulation they are 7.3 mm across, inside
  the narrowest gap of 8 mm. The joints are conformally coated with the rest of the board (ADR 0005)
  and lie under the cap. Rejected:
  - Potting the joints: the coating and the cap already keep moisture and bees off, and potting turns
    a broken wire into cutting back, resoldering and repotting.
  - One row of pads at 2.54 mm: it is 19 mm wide, so the wires would lie on the top bars and lift the
    board 1 mm.
  - Cat6: a typical 6.2 mm jacket fits the gap, but with a 1.1 mm tie down each side it is 8.4 mm. It
    would need a thinner tie, and gains nothing over 1 m.
- **Data timing:** the microphone's LR pin is tied to ground, the ESP32-S3's left slot, so data is
  driven while the clock is low. It arrives about 135 ns after the clock falls, by estimate.
  Espressif doesn't document when the ESP32-S3 reads it: 28 ns of margin at 1.536 MHz if in the
  middle of the low half, 190 ns if at its end. If that fails, firmware can read half a clock later,
  when the cable's capacitance should still hold the bit, so DATA has no pull-up or pull-down.
- **Buffer:** the unfitted footprint on DATA takes an SN74LVC1G17 (C10425) in SC-70-5, with pin 1 to
  ground and its own unfitted 100 nF. The 0 Ω across it comes off when the buffer goes on. At 1.1 mm
  it is well under the hive board's height limit.
- **Clock rate:** 1.536 MHz. 3.072 MHz may not work at all: the middle of its low half is 81 ns after
  the clock falls, and the microphone alone can take 100 ns. It also needs a 48-52% duty cycle.

## Consequences

- PDM over the cable isn't bench-tested. The unfitted capacitor and buffer footprints are there in
  case the first board needs them. When the ESP32-S3 reads the data is measured with the PDM firmware,
  not before the boards are ordered, because either result changes only a firmware setting.
- The cable is threaded through its gland first, then stripped and screwed into its plug.
- Eight wires can go in the wrong order, so the silkscreen carries the colours.
- The hive board comes with its cable attached, so the cable's length is set when the board is made
  up. A damaged cable is resoldered at the bench: solder through the coating, or wipe it off with
  solvent, and recoat.
