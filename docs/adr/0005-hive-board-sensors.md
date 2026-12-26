# Hive board sensors

## Context

The hive board sits in the brood box at around 35 °C and 50-80% RH, among wax
and propolis; bees seal any gap they can reach. The INMP441 microphone the
stripboard build used is out of production, and in October 2026 no 3.3 V I2S
MEMS microphone in current production was stocked by LCSC. By December 2026
the ICS-43434 chosen then was listed as obsolete.

## Decision

- **Microphone:** Infineon IM73D122 (C5563886), a bottom-port PDM part rated IP57 at the component,
  running from 3.3 V. It is active and has the lowest noise of any part found (71 dBA at the 1.536
  MHz clock the cable allows). The ESP32-S3's 16-bit PDM output would leave about 65 dBA, against
  today's 64 dBA, so `bee_audio` may decode raw PDM in software instead. There is no fallback part:
  if it can't be used, the choice is researched again, because stock and lifecycles will have moved
  by then. The TDK T5837 and T5848 were rejected for their 1.8 V supply. The evidence, dated
  December 2026, is in [Choosing a microphone](../research/microphone.md).
- **Temperature and humidity:** SHT40-AD1F (C7461846, address 0x44), whose polyimide membrane keeps
  wax, propolis and liquid water off the sensing element without slowing its response.
- **SHT40's capacitor:** 100 nF, on the top side.
- **Microphone's circuit:** LR to ground, and 10 µF plus 100 nF close to VDD. The datasheet asks for
  the 100 nF as well as the bulk capacitor. The rest of its data line is in [ADR
  0012](0012-hive-cable.md).
- **Microphone's footprint:** KiCad's `Sensor_Audio:Infineon_PG-LLGA-5-2`, with two changes. The
  ground ring's inner radius is 0.60 mm, not 0.58 mm, because JLCPCB wants 0.2 mm from an unplated
  hole to copper. The ring's paste is the six segments in the datasheet. No copper, vias or
  silkscreen lie between the ring and the hole.
- **Protection:** the board lies on the top bars under a printed cap
  ([ADR 0007](0007-hive-sensors-on-the-centre-top-bars.md)). The microphone
  hears through a 0.8 mm unplated hole in the PCB, sealed underneath by an
  adhesive ePTFE acoustic vent (1-2 dB loss over 100 Hz-10 kHz): a Gore GAW334,
  5.0 mm across with a 2.4 mm opening, placed by hand after assembly. The 6.0 mm
  size would fill the 6 mm strip and leave no room for error. A 6 mm circle
  around the hole stays flat solder mask, so another make can fit. The SHT40 is on the
  top side, because JLCPCB's cheaper assembly fits parts on one side only (ADR 0007). Its
  opening faces up, so a hole under it would do nothing. Instead, two 1.2 × 4 mm slots, one
  each side of it, let air up from the gap between the top bars. Mesh across the
  underside keeps bees off the slots and the microphone's vent. The board, the hive
  cable's joints included,
  is conformally coated with an acrylic coating that can be soldered through,
  except over the microphone port and the SHT40.

## Consequences

- `bee_audio` needs a PDM capture, at 12 kHz with a 1.536 MHz clock,
  analysed at that rate or decimated. Band thresholds are rechecked, because
  the PDM-to-PCM gain is unknown.
- The PDM clock, data and their returns over the hive cable, and the
  precautions for it, are [ADR 0012](0012-hive-cable.md).
- The SHT40 reads the air under the cap, which reaches it only through the two slots, so it follows
  changes in the gap more slowly than it would on the underside. How much more isn't measured.
- If bees propolise the mesh or the slots, the SHT40 reads stale air. It is checked at each
  inspection, when the board is lifted out, and replaced if it is sealed.
