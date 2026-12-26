# Load cell ADC circuit

## Context

The main board carries a bare NAU7802 in place of the breakout module (ADR 0008). The bridge it reads
comes in over about a metre of unshielded Cat5e from the platform (ADR 0009). The signal is small:
with 3.25 V of excitation a 200 kg full scale is about 3.2 mV, about 16 µV per kg. The bridge's
outputs sit at half the excitation. At gain 64 and 128 the NAU7802's amplifier needs its inputs at
least 1.5 V from both ground and AVDD, so AVDD must be over 3.0 V. It must not exceed DVDD, the
3.3 V sensor supply, either. The buck-boost behind that supply stays in power-save mode (ADR 0008),
with about 15 mV of ripple at 40 kHz or more, read off its datasheet's figures.

## Decision

- **Chip:** the NAU7802SGI in SOP-16 (C2614351), with 100 nF from VBG to ground and the second input
  pair unused.
- **Analogue supply:** AVDD, REFP and E+ come from the sensor supply through 10 Ω (C22859), with
  10 µF and 100 nF to ground at the chip. The NAU7802's internal regulator stays off, and DVDD
  connects to the sensor supply ahead of the resistor. The chip and a bridge of about 1 kΩ draw
  about 5.4 mA, so AVDD is about 3.25 V. The inputs may then sit between 1.50 and 1.75 V, and the
  bridge sits at about 1.62 V. The filter cuts the ripple to under 1 mV by estimate, the reading is
  ratiometric, and the ADC averages over 100 ms at 10 samples a second. Rejected:
  - The internal regulator at 2.7 V: it rejects the supply's noise best, but the inputs have no
    valid range, so linearity and drift would rest on bench results alone.
  - The internal regulator at 3.0 V: the valid range is the single point 1.5 V, and the datasheet
    wants DVDD 0.3 V above the output, which 3.3 V only just gives.
  - A ferrite in place of the resistor: it does little at 40 kHz.
- **Gain:** 128. The datasheet gives no input range for gains under 64, so a lower gain doesn't make
  2.7 V valid. Bypassing the amplifier widens the range but loses its gain, and ESPHome doesn't
  support it.
- **ESD on the load cell cable:** two TI TPD4E1U06 arrays (SOT-23-6, C124691) at the terminal clamp
  all seven lines: E+, E−, S+, S−, and the probes' 3.3 V and two data lines (ADR 0010). S+ and S−
  need low leakage, because it flows through the bridge's roughly 1 kΩ and reads as weight that
  moves with temperature. This part typically leaks about 10 pA at 50 °C, or about a gram. TI
  guarantees only 10 nA, which is under a kilogram. S+ and S− share one array, so that what leaks
  from each is more nearly equal and cancels. Rejected:
  - SRV05-4 arrays, the board's other clamp, on the lines that aren't signal: about US$2 less per
    five boards, but the two parts share a footprint, so a mix-up would quietly spoil the weight.
- **Input filter:** 100 Ω in series with each of S+ and S−, between the clamp and the NAU7802, then
  100 nF across the pair and 1 nF from each input to ground.
- **DRDY:** a test pad only. ESPHome polls the NAU7802 over I2C.
- **Ground:** E− and REFN join the NAU7802's analogue ground (AVSS) at the chip. That ground joins
  the plane directly under it, which ADR 0014 keeps unbroken.

## Consequences

- The firmware sets `ldo_voltage: EXTERNAL` and keeps `gain: 128` on the NAU7802, and the scale is
  recalibrated after the change.
- The first board must show that the weight is linear across the load range, and that its noise is no
  worse with WiFi on than off. If the supply's noise shows, removing the 10 Ω resistor and setting
  `ldo_voltage: 3.0V` changes to the internal regulator without a new board. The regulator must never
  be on with the resistor fitted, because the two supplies would fight.
- A short between E+ and E− puts about 1 W through the 10 Ω resistor, which is rated for 0.1 W, and
  burns it out. More resistance would lower AVDD towards its 3.0 V limit, so the build guide warns
  about it instead, and the resistor is easy to replace.
- The clamps are an Extended part: about US$7 per five boards, with JLCPCB's US$3 fee.
