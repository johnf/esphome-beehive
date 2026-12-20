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
  any part found (73 dBA), though the ESP32-S3's 16-bit PDM output leaves
  about 68 dBA at a 24 kHz capture. That still beats today's 64 dBA. There is
  no fallback part: if it can't be used, the choice is researched again,
  because stock and lifecycles will have moved by then. The TDK T5837 and
  T5848 were rejected for their 1.8 V supply. The evidence, dated December 2026, is in
  [Choosing a microphone](../research/microphone.md).
- **Until the next board revision:** the current board keeps the obsolete
  ICS-43434, ordered by the stock rule in [Building](../building.md).
- **Temperature and humidity:** SHT40-AD1F (address 0x44), whose PTFE membrane
  keeps wax, propolis and liquid water off the sensing element at the cost of a
  slower response that a five-minute interval doesn't notice.
- **Protection:** the board lies on the top bars under a printed cap
  ([ADR 0007](0007-hive-sensors-on-the-centre-top-bars.md)). The microphone
  hears through a hole in the PCB, sealed underneath by an adhesive ePTFE
  acoustic vent (1-2 dB loss over 100 Hz-10 kHz). The SHT40 is on the
  underside, reading the air in the gap between the top bars. Mesh across the
  underside keeps bees off both. The board is conformally coated except over
  the microphone port and the SHT40.

## Consequences

- `bee_audio` needs a PDM capture. 8 kHz works, in the microphone's
  low-power mode, but gains nothing over the ICS-43434, so it captures at
  24 kHz and analyses at that rate or decimates. Band thresholds are
  rechecked, because the PDM-to-PCM gain is unknown.
- Under PDM the hive cable's WS conductor carries no signal and becomes the
  data line's return: grounded on the hive board and driven low by the main
  board.
- PDM over the hive cable is untested. Its clock is 3-6 times faster than
  today's I2S. A bench test over Cat5e and ribbon, with WiFi transmitting,
  comes before the board change. The IM73D122 goes ahead if PDM passes at
  3.072 MHz on the cable the next board uses. Passing only at 1.536 MHz,
  or failing, reopens the choice with fresh research.
- While a board carries the ICS-43434, `bee_audio` accepts only its
  6.25-18.75 kHz and 23-48 kHz sample rates. 8 kHz gives a 512 kHz bit clock,
  above its 400 kHz minimum.
- If bees propolise the mesh, the SHT40 reads stale air. It is checked at each
  inspection, when the board is lifted out, and replaced if it is sealed.
