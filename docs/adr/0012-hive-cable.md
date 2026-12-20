# Hive cable

## Context

The hive board on the centre top bars (ADR 0007) carries the SHT40 and the IM73D122 PDM microphone
(ADR 0005), and the main board under the hive reads them. Between them run up to a metre of cable,
a 1.536 MHz PDM clock, an I2C bus and a 3.3 V feed, through a hive full of moisture, propolis and
bees. Vendors are cautious about PDM past 15-20 cm, because of load and termination. The timing and
signal integrity evidence is in [Choosing a microphone](../research/microphone.md#the-hive-cable).

## Decision

- **Cable:** Cat5e or Cat6, at most 1 m. The real run, across the top, down the side and under the
  stand, is 60-100 cm, and the PDM timing was worked for 1 m: about 125 ns of margin at 1.536 MHz.
- **Pins**, T568B, so each signal is twisted with its return:

  | Pin | Colour | Conductor | Main board end | Hive board end |
  |---|---|---|---|---|
  | 1 | white-orange | CLK | about 68 Ω source termination | unfitted 10-22 pF at the microphone's clock pin |
  | 2 | orange | GND | | |
  | 3 | white-green | SCL | hive I2C bus, 3.3 kΩ pull-up | |
  | 6 | green | GND | | |
  | 4 | blue | 3V3 | through 100 Ω | decoupling |
  | 5 | white-blue | SDA | hive I2C bus, 3.3 kΩ pull-up | |
  | 7 | white-brown | GND | | |
  | 8 | brown | DATA | | 100 Ω in series at the microphone, unfitted buffer footprint |

  The clock's source resistance, the pin's own plus the resistor, should total about 100 Ω to match
  the pair. Much more and the first step at the microphone lands near its 0.65 × VDD input
  threshold, which risks double-clocking; the microphone also needs edges under 13 ns. So the pin
  runs at its default drive strength with about 68 Ω, and the value is checked on the first board.
  Pin 7's ground was the I2S WS line. Under PDM it is the data line's return, tied to ground at both
  ends with no GPIO, so it is a solid return whatever the firmware does. The I2C lines have no
  series resistors.
- **I2C:** the cable is the main board's hive bus, on the ESP32-S3's second controller, not the bus
  the main board's own sensors share (ADR 0008). A wet, chewed or propolised cable that holds SDA or
  SCL low then stops the hive's readings and nothing else.
- **3V3:** leaves the main board through 100 Ω in a 1206 package, so a short in the cable or at its
  joints draws at most 33 mA (0.11 W) and can't pull down the sensor supply. The hive draws about
  1.5 mA and sees about 3.15 V, within both sensors' range, and the resistor and the hive board's
  decoupling filter the microphone's supply.
- **ESD:** two SRV05-4 arrays at each end clamp every line, 3V3 included. Their VP pin is left open, so the steering
  diodes can't back-power the sensor supply while it is off (ADR 0008).
- **Main board end:** an unshielded RJ45 jack without magnetics, just behind the gland, silkscreened
  "NOT ETHERNET". The latch holds it.
- **Hive board end:** soldered to pads at one edge, in T568B colour order. There is no room for a
  connector: the lowest 8-way wire-to-board connector, JST-SH, is about 3 mm tall against the 1.5 mm
  allowed (ADR 0007). A small cable tie through two slots behind the pads holds the jacket, so
  lifting the board by its cable pulls on the board, not the joints. The joints are conformally
  coated with the rest of the board (ADR 0005) and lie under the cap. Rejected:
  - Potting the joints: the coating and the cap already keep moisture and bees off, and potting turns
    a broken wire into cutting back, resoldering and repotting.
- **Clock rate:** 1.536 MHz. 3.072 MHz leaves about 20 ns of margin and needs a 48-52% duty cycle,
  so it is an option, never the only path.

## Consequences

- PDM over the cable isn't bench-tested. The unfitted capacitor and buffer footprints are there in
  case the first board needs them.
- An RJ45 plug won't pass through a PG9 gland, so the cable is threaded through first and crimped
  after.
- The hive board comes with its cable attached, so the cable's length is set when the board is made
  up. A damaged cable is resoldered at the bench: solder through the coating, or wipe it off with
  solvent, and recoat.
- Plugging an Ethernet device into the jack would put 3.3 V on its pins, and a passive PoE injector
  would put 24-48 V on pins 4-5 against 7-8, onto 3V3 and SDA. The silkscreen is the only guard.
