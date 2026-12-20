# Hive board sensors

## Context

The hive board sits in the brood box at around 35 °C and 50-80% RH, among wax
and propolis; bees seal any gap they can reach. The INMP441 microphone the
stripboard build used is out of production, and in October 2026 no 3.3 V I2S
MEMS microphone in current production was stocked by LCSC. By December 2026
the ICS-43434 chosen then was listed as obsolete.

## Decision

- **Microphone:** Infineon IM73D122, a bottom-port PDM part rated IP57 at
  the component, running from 3.3 V. It is active and has the lowest noise of
  any part found (71 dBA at the 1.536 MHz clock the cable allows). The
  ESP32-S3's 16-bit PDM output would leave about 65 dBA, against today's
  64 dBA, so `bee_audio` may decode raw PDM in software instead. There is
  no fallback part: if it can't be used, the choice is researched again,
  because stock and lifecycles will have moved by then. The TDK T5837 and
  T5848 were rejected for their 1.8 V supply. The evidence, dated December 2026, is in
  [Choosing a microphone](../research/microphone.md).
- **Temperature and humidity:** SHT40-AD1F (address 0x44), whose PTFE membrane
  keeps wax, propolis and liquid water off the sensing element at the cost of a
  slower response that a five-minute interval doesn't notice.
- **Protection:** the board lies on the top bars under a printed cap
  ([ADR 0007](0007-hive-sensors-on-the-centre-top-bars.md)). The microphone
  hears through a hole in the PCB, sealed underneath by an adhesive ePTFE
  acoustic vent (1-2 dB loss over 100 Hz-10 kHz). The SHT40 is on the
  underside, reading the air in the gap between the top bars. Mesh across the
  underside keeps bees off both. The board, the hive cable's joints included,
  is conformally coated with an acrylic coating that can be soldered through,
  except over the microphone port and the SHT40.

## Consequences

- `bee_audio` needs a PDM capture, at 12 kHz with a 1.536 MHz clock,
  analysed at that rate or decimated. Band thresholds are rechecked, because
  the PDM-to-PCM gain is unknown.
- Under PDM the hive cable's WS conductor carries no signal and becomes the
  data line's return: grounded at both ends, with no GPIO, so it is a solid
  return whatever the firmware does.
- PDM over the hive cable isn't bench-tested. Desk research found 1.536 MHz
  has comfortable timing over 60-100 cm of Cat5e and 3.072 MHz doesn't. The
  boards carry precautions instead: source termination near 100 Ω on the
  clock, a series resistor on data, and unfitted filter and buffer
  footprints.
- If bees propolise the mesh, the SHT40 reads stale air. It is checked at each
  inspection, when the board is lifted out, and replaced if it is sealed.
