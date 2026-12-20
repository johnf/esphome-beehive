# Load cell ADC circuit

## Context

The main board carries a bare NAU7802 in place of the breakout module (ADR 0008). The bridge it reads
comes in over about a metre of unshielded Cat5e from the platform (ADR 0009). The signal is small:
with 2.7 V of excitation a 200 kg full scale is about 2.7 mV, about 13 µV per kg. The chip's
regulator runs from the 3.3 V sensor supply, which the buck-boost holds through WiFi bursts.

## Decision

- **Analogue supply:** the NAU7802's internal regulator at 2.7 V. The default 3.0 V leaves about
  0.3 V of headroom below the 3.3 V supply, near the regulator's limit, so a dip during a WiFi burst
  could show up as weight noise. 2.7 V leaves 0.6 V and costs about 10% of the signal. The reading
  is ratiometric, so the lower excitation itself doesn't move it, and the loss is small against
  the drift of the load cells and their mounts. Rejected:
  - AVDD from the sensor supply through a ferrite and capacitor: full signal, but the buck-boost's
    ripple reaches the bridge with no regulator to reject it, and it adds parts.
  - Keeping 3.0 V.
- **ESD on the load cell lines:** ordinary clamps on E+ and E−. S+ and S− get a clamp leaking under
  about 1 nA at 50 °C, and a small RC filter on each input. A typical ESD array leaks enough
  through the bridge's roughly 1 kΩ to shift the reading by about a kilogram as its temperature
  changes. The schematic picks the parts and values against their datasheets.
- **DRDY:** a test pad only. ESPHome polls the NAU7802 over I2C.
- **Ground:** the NAU7802's analogue ground joins the plane directly under the chip, which ADR 0008
  keeps unbroken.

## Consequences

- The firmware sets `ldo_voltage: 2.7V` on the NAU7802, and the scale is recalibrated after the
  change.
- Low-leakage clamps are likely Extended parts, about US$3 per order each.
