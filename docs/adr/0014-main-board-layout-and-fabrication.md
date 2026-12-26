# Main board layout and fabrication

## Context

The main board carries the ESP32-S3 module, the charger, the buck-boost and the scale's ADC ([ADR
0008](0008-fab-assembled-pcb-around-an-esp32-s3-module.md)). A 2 MHz switching supply shares it with
a signal of 16 µV per kg ([ADR 0011](0011-load-cell-adc-circuit.md)), and it is a first layout. The
main box is built around it afterwards. The hive board's size, layers and finish are in [ADR
0007](0007-hive-sensors-on-the-centre-top-bars.md).

## Decision

- **Fabrication:** JLCPCB fabricates and assembles everything, through-hole parts included. It was
  the cheapest for runs of 1-10 boards built from LCSC stock in October 2026.
- **Assembly:** Standard, because JLCPCB doesn't assemble the ESP32-S3-WROOM-1 module on its cheaper
  Economic service. Its quote page switched to Standard for that reason on 27 December 2026. By its
  published fees that adds roughly A$40 to an order of two assembled boards. Standard also needs
  boards of at least 70 × 70 mm with edge rails, so JLCPCB adds a 5 mm rail along the top and bottom
  edges, making 92 × 75 mm. The module's antenna lies over the top rail and the cable plugs need the
  bottom edge clear, so JLCPCB has to remove both, which is an option in the order.
- **Size:** the main board is about 92 × 65 mm, because the main box is built around it and has to
  hold the battery too. That puts an M3 hole in each corner and leaves room to probe and rework the
  first boards. Rejected:
  - 80 × 60 mm: everything fits, but one hole moves inboard, behind the solar and battery terminals,
    and USB-C sits 1 mm from the thermistor terminal.
- **Zones,** seen from above with the antenna at the top:
  - Bottom edge, left to right: solar, hive cable, load cell cable.
  - Left edge, top to bottom: USB-C, the thermistor terminal, battery. The fuel gauge and the
    battery's protection sit behind them.
  - The solar parts and the charger are above the solar and hive cable terminals, with the
    buck-boost above the charger.
  - The module is on the top edge, right of centre, its antenna fully over the edge. The serial
    holes and buttons are to its right.
  - The NAU7802 is above the load cell cable's terminal, its analogue side facing it, at least 30 mm
    from the buck-boost's inductor.
  - The box SHT40 is near the right edge, at least 30 mm from the module and 50 mm from the charger,
    measured between centres.
- **Layers:** the main board has four: parts and tracks on top, an unbroken ground plane with no
  tracks on the first inner layer, 3.3 V and the other supplies on the second, and crossing tracks
  with a ground fill on the bottom. Under the NAU7802 the second inner layer is ground too. Parts go
  on the top only, because assembling both sides doubles JLCPCB's setup and stencil fees, and vias
  are 0.3 mm or larger, because 0.2 mm adds US$37 or more an order. Rejected:
  - Two layers: every track that crosses another would cut the ground plane between the buck-boost
    and the NAU7802's 16 µV per kg signal, and a noisy scale means a second order. It saves only
    US$6-10 on five 72 × 56 mm boards (JLCPCB, 22 December 2026, normal build time), and nothing on
    assembly.
- **Thickness and finish:** 1.6 mm thick, and green, with an ENIG finish: gold over nickel. ENIG
  leaves the pads flat under the charger and fuel gauge, whose pitch is only 0.4 mm, and keeps bare
  test pads from corroding in a damp box. Rejected:
  - Lead-free HASL: US$13.20 for five bare boards against US$25.30 (JLCPCB, 23 December 2026, 92 ×
    65 mm), but its pads are uneven, and a bad joint under a chip is hard to see.
  - 1.2 mm: the same price, but it flexes more as plugs go in. 2.0 mm costs US$88 with ENIG.
- **Mounting holes:** the four M3 holes are 3.2 mm, unplated, and 3.7 mm in from both edges. No part
  or copper comes within 3.5 mm of their centres on any layer, which leaves room for a 7 mm washer.
  The posts are plastic, so there is nothing to ground.
- **Test points:** the first revision is the JLCPCB minimum order, with test pads on every power
  rail and signal that no terminal screw reaches. That is eight on the main board: the charger's
  input (after the reverse-polarity MOSFET), SYS, 3.3 V, the sensor supply, the board bus's SDA and
  SCL, the NAU7802's DRDY (ADR 0011), and the battery-side ground. They are 1.5 mm, labelled, and on
  top, so they can be reached in the box. The last is marked "not GND", because an earthed scope
  clip there bypasses the battery protection. Two holes take soldered ground loops for a clip, one
  by the buck-boost and one by the NAU7802. Rejected:
  - Pads on the lines that reach a screw too, such as the hive bus and the microphone's: about twice
    the pads, and extra copper on the load cell signals.
  - A 0 Ω link after the buck-boost, to isolate it or measure the module's sleep current: a meter in
    the battery lead reads the whole board's, and lifting the load monitor's shunt cuts the
    buck-boost's input.
- **Bare pads:** on the outer layers, the copper pours stay 0.5 mm from the solar and battery
  terminals and the test points, against 0.2 mm elsewhere. Those pads are always bare and often live,
  and condensation in the box could slowly grow a short across a narrower gap. A custom rule in
  `beehive-main.kicad_dru` enforces it.
- **Module's ground pad:** it takes 0.3 mm holes. KiCad's stock footprint has 0.2 mm ones.

## Consequences

- The antenna, USB and buck-boost are new layout on the first revision. A mistake in any of them
  means a second order.
- Quote again before ordering: JLCPCB's prices for the bare boards are special offers.
