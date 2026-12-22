# Choosing a microphone that will stay in production

Checked on 2026-12-20. Stock and prices change weekly, so recheck them before any order.

## Summary

**Recommended: Infineon IM73D122.** The IM73D122 is an active, IP57, 3.3 V PDM part with the lowest noise of any part found, though the ESP32-S3's 16-bit PDM output gives some of that back ([noise floor](#the-noise-floor-the-board-will-reach)). It needs PDM capture in `bee_audio`, a new footprint, and [cheap precautions on the hive cable](#the-hive-cable), with a 1.536 MHz clock. There is no fallback: if PDM fails on the cable, the choice needs fresh research, because the market will have moved by then.

[The ICS-43434](#the-ics-43434) is obsolete, but stock remains, so the current board can still be ordered with it while the change is built.

## Requirements

These come from [What in-hive sound can tell us](sound.md):

- flat within ±3 dB from 80 Hz or lower to 2 kHz or higher
- SNR of at least 64 dBA, ideally 67-70 dBA
- acoustic overload point of at least 110 dB SPL
- bottom port, so sound reaches it through a hole in the PCB under an ePTFE vent

The hive board also wants a 3.3 V supply, because it has no other rail, and a part JLCPCB can assemble.

## Where we looked and how

- **Maker pages:** TDK, Infineon, Knowles (now sold under Syntiant), MEMSensing and ST. TDK's site returned 503 and Infineon's renders client-side, so their lifecycle status comes from DigiKey's "Part Status" field and Infineon's [May 2026 selection guide](https://www.infineon.com/assets/row/public/documents/24/66/infineon-xensiv-mems-microphones-productselectionguide-en.pdf).
- **LCSC's MEMS microphone category and the JLCPCB parts library**, read through their product and parts-search APIs, because the web pages don't render stock for scripts.
- **DigiKey product pages**, for stock and lifecycle. Mouser timed out and Octopart refused, so neither is used.
- **Datasheets:** each was downloaded and read. Links are in the tables.

Every part in stock below is a JLCPCB Extended part held in JLCPCB's own stock, so none needs global sourcing. Stock is JLCPCB's figure unless stated. Prices are US$ each at quantity 10.

## Shortlist

| Rank | Part | Interface | SNR (dBA) | AOP (dB SPL) | Low-frequency corner | Port, ingress | Supply (V) | Stock | Price | Lifecycle |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | [Infineon IM73D122V01](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf) ([C5563886](https://jlcpcb.com/partdetail/C5563886)) | PDM | 73 at 3.072 MHz, 71 at 1.536 MHz, 69 at 768 kHz | 122 | 20 Hz | Bottom, IP57 | 1.62-3.6 | 4,575; [DigiKey](https://www.digikey.com/en/products/detail/infineon-technologies/IM73D122V01XTMA1/16999563) 38,676 | 2.13 | Active |
| 2 | [Infineon IM72D128V01](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im72d128-datasheet-en.pdf) ([C5119248](https://jlcpcb.com/partdetail/C5119248)) | PDM | 72 at 3.072 MHz, 68 at 1.536 MHz, 67 at 768 kHz | 128 | 20 Hz | Bottom, IP57 | 1.62-3.6 | 4,152; [DigiKey](https://www.digikey.com/en/products/detail/infineon-technologies/IM72D128V01XTMA1/16730911) 126,789 | 2.60 | Active |
| 3 | [Infineon IM70D122V01](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im70d122-datasheet-en.pdf) ([C6061785](https://jlcpcb.com/partdetail/C6061785)) | PDM | 70 at 3.072 MHz, 69 at 1.536 MHz, 67 at 768 kHz | 122 | 30 Hz | Bottom, IP57 | 1.62-3.6 | 415; DigiKey 0, 5,000 due March 2027 | 1.88 | In Infineon's 05/2026 portfolio |
| Today's part, not shortlisted | [ICS-43434](https://cdn.sparkfun.com/assets/a/9/c/9/1/DS-000069-ICS-43434-v1.2.pdf) ([C5656610](https://jlcpcb.com/partdetail/ICS-43434/C5656610)) | I2S | 65, or 64 in the low-power mode 8 kHz uses | 120 | 24 Hz high-pass | Bottom | 1.65-3.63 | 4,747; [DigiKey](https://www.digikey.com/en/products/detail/tdk-invensense/ICS-43434/6140298) 42,334 | 3.66 | **Obsolete** (DigiKey) |

**Why this order.** The two Infineon parts share a maker that publishes lifecycle status, a 4 × 3 × 1.2 mm package, IP57, and a low-frequency corner well below 80 Hz, and both meet the preferred noise floor. The IM73D122 is 1-3 dB quieter at every clock and cheaper. The IM72D128 trades that for 6 dB more overload headroom, which a hive doesn't need. If their pinouts also match, one footprint takes either, which keeps a second source open. The IM70D122 is smaller (3.5 × 2.65 mm) and also IP57, but quieter only than the IM72D128 at low clocks, and JLCPCB holds just 415.

The [Gettop MD-DRA371-H10](https://datasheet.lcsc.com/datasheet/pdf/1631ea67284207de8d6100afc437721f.pdf?productCode=C50275760) (C50275760, 2,407 in stock) is quieter (70 dBA, 8 kHz bandwidth) and guaranteed within ±2 dB from 50 Hz. But its supply maximum is 3.3 V, which leaves no margin on a 3.3 V rail, so it is left off.

## Candidates rejected

| Part | Why not |
|---|---|
| [Gettop GTD3526BA-1N](https://datasheet.lcsc.com/datasheet/pdf/60d5f37556ecd45b7b1950c277ee9685.pdf?productCode=C50275765) (C50275765) | The cheapest part that meets every requirement (PDM, 66.5 dBA over an 8 kHz bandwidth, 121 dB SPL, below 20 Hz, bottom port, 1,687 in stock, US$0.52). But its maker publishes no lifecycle status, and as a PDM part it adds nothing the Infineon parts don't. |
| TDK T5837 (C6909259), the old fallback | Active, 68 dBA, 6,057 in stock, but it runs only on 1.65-1.98 V. That means a 1.8 V regulator and level shifting on the hive board, and PDM capture anyway. The IM73D122 is quieter, needs neither, and costs about the same. |
| TDK T5848 (C20344623) | Active I2S, but 1.62-1.98 V only. Its high-quality mode needs a 2.0-3.7 MHz clock (about 31 kHz sampling or more), and its low-power mode gives 16-bit words at about 12.5-16.7 kHz. JLCPCB holds 1,023. |
| Knowles SPH0645LM4H-B | Obsolete on [DigiKey](https://www.digikey.com/en/products/detail/knowles/SPH0645LM4H-B/5332440), none in stock under any LCSC code, and no 8 kHz sample rate (BCLK 1.024-4.096 MHz). |
| MEMSensing MSM261DGT003 (C48227730) | Top port, which doesn't fit sound arriving through a hole in the PCB. 64 dBA. Stock has fallen to 3,536. |
| Infineon IM69D130 / IM69D120 | Active and meet the noise floor, but older designs without IP57, and only 246 and 431 at JLCPCB. |
| Infineon IM69D128S | IP57 and 69 dBA, but 483 at JLCPCB. |
| [ZILLTEK ZTS6672](https://datasheet.lcsc.com/datasheet/pdf/ce383677603712d007ca3dd3c3b0b642.pdf?productCode=C55317711) (C55317711) | The only 3.3 V I2S part in stock (5,079, US$1.24): bottom port, 64 dBA, 120 dB SPL. But ZILLTEK publishes no lifecycle status, its response is specified only from 100 Hz and its performance only from 0 to 45 °C. It would avoid PDM over the cable, which makes it the first thing to recheck if the bench test fails. |
| Knowles SPH0641LU4H-1 | Active, 2,284 in stock, but 64.3 dBA and no data below 100 Hz. |
| Knowles SPH0690LM4H-1 | No datasheet obtained, and its SNR is quoted as both 66 and 69 dB. |
| ST MP34DT06J / MP23DB01HP | The MP34DT06J is obsolete. The MP23DB01HP's status conflicts between sources, and JLCPCB has 5. |
| TDK ICS-43432 | End of life, 4 × 3 mm, US$7.90. |
| INGHAi GSA3526H10 I2S | 40 in stock. |
| LinkMems, Goertek SD18OB261-060, ZILLTEK ZTS6872SE, MEMSensing MSM261DDB019 | Cheap PDM parts in stock, but at or below 65 dBA, top port, or no stated low-frequency corner. None beats the Infineon parts. |
| CUI CMM-4030D-261-I2S, PUI DMM-4026-B-I2S, Vesper VM3011, MSM261S4030H0R, INMP441 | No stock at LCSC or JLCPCB. |

## The ICS-43434

**Its last-time-buy has passed.** [DigiKey](https://www.digikey.com/en/products/detail/tdk-invensense/ICS-43434/6140298) lists it as "Obsolete. This product is no longer manufactured", which only follows the last-time-buy. The exact date is unconfirmed: older DigiKey pages, seen only in search results, gave 15 June 2026, and TDK's own page couldn't be read.

The current hive board can still be built with it:

- **How many:** one per board, plus one spare for every five boards (at least one), bought with the board order. Assembly at JLCPCB is the only practical way to fit the 6-pad LGA.
- **When to stop relying on it:** once JLCPCB's stock falls below 1,000, or below ten times the planned run. From then on, order only boards built for the recommended part.

The [TDK datasheet](https://cdn.sparkfun.com/assets/a/9/c/9/1/DS-000069-ICS-43434-v1.2.pdf) (DS-000069 v1.2) confirms the figures the sound research quoted from memory, now corrected there. Its low-power mode covers 6.25-18.75 kHz and its high-performance mode 23-51.6 kHz, so at 8 kHz the board gets 64 dBA, not 65. SCK runs between about 400 kHz and 3.3 MHz, and data is Philips I2S, 24 bits in a 32-bit slot.

## What each choice costs elsewhere

| | IM73D122 / IM72D128 / IM70D122 | ICS-43434 (today) |
|---|---|---|
| `bee_audio` | New PDM capture on I2S0, the only controller with hardware PDM-to-PCM ([ESP-IDF I2S](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/i2s.html), v6.1.1). It outputs 16-bit PCM and has no high-pass filter on receive. Sample-rate validation moves from the ICS-43434's ranges to the PDM clock ranges. | None |
| Clock and sample rate | ESP-IDF sets the PDM clock to 64 or 128 times the sample rate. At 8 kHz that is 512 kHz, inside the IM73D122's 450-850 kHz low-power mode (69 dBA at 768 kHz; no figure at 512 kHz), or 1.024 MHz, in the gap between its modes. 12 kHz × 128 gives 1.536 MHz (normal mode, 71 dBA) and 24 kHz × 128 gives 3.072 MHz (73 dBA). The faster rates mean running the FFT at that rate or decimating to 8 kHz in software. The IM72D128 has the same modes; the IM70D122's run 450-850 kHz and 1.2-3.3 MHz. | 8 kHz, 512 kHz SCK |
| Hive board | New footprint (4 × 3 mm, or 3.5 × 2.65 mm for the IM70D122) and sound-port hole. The WS conductor becomes the data line's return (see below). | None |
| Supply, ingress, temperature | 3.3 V, IP57, −40 to 85 °C | 3.3 V, no rating, −40 to 85 °C |

The IM73D122 and IM70D122 have the ICS-43434's −26 dBFS sensitivity, and the IM72D128 is 10 dB less sensitive. Whether band levels stay comparable also depends on the gain of the ESP32-S3's PDM-to-PCM filter and on how `bee_audio` scales 16-bit samples, neither checked here. Thresholds tuned on ICS-43434 boards should be rechecked.

### The noise floor the board will reach

The ESP32-S3 hands PDM audio over as 16-bit PCM, and 16-bit quantisation noise (98 dB below full scale) is spread over half the sample rate. Comparing its density with the IM73D122's self-noise (sensitivity −26 dBFS, SNR over 20 kHz) gives the floor the board would reach. This is a rough estimate, good to a couple of dB. It spreads the A-weighted SNR evenly over 20 kHz, though real MEMS noise rises at low frequencies and A-weighting discounts it there. It also assumes the conversion keeps the microphone's full scale and adds no noise of its own. Read it for direction, not exact figures.

| Capture | PDM clock | Microphone noise (dBFS/Hz) | 16-bit noise (dBFS/Hz) | Combined, as an equivalent SNR |
|---|---|---|---|---|
| 8 kHz | 512 kHz | −138 (taking 69 dBA) | −134 | about 64 dBA, no better than the ICS-43434 today |
| 12 kHz | 1.536 MHz | −140 | −136 | about 65 dBA |
| 24 kHz | 3.072 MHz | −142 | −139 | about 68 dBA |

So the IM73D122 is about level with today's 64 dBA at 8 kHz, about 1 dB better at 12 kHz, and about 4 dB better at 24 kHz, within the preferred 67-70 dBA. Capturing raw PDM, which every I2S port supports, and decimating in software would recover the microphone's full figure, at a CPU cost. The cable favours the 1.536 MHz clock (see below), where the 16-bit path leaves about 65 dBA and software decoding of raw PDM gives 71 dBA. The IM73D122 still ranks first for IP57 and its lifecycle, but its noise lead depends on that decoding.

## The hive cable

This section was written while the cable still carried I2S, which is what "the current design" means below. The cable as decided is [ADR 0012](../adr/0012-hive-cable.md).

The current design carries I2S from the hive board to the main board over 1-2 m of Cat5e, with each clock twisted with a ground and 33 Ω series resistors at each end ([connectors ADR](../adr/0004-connectors.md)). [#14](https://github.com/johnf/esphome-beehive/issues/14) may move the sensors onto a thin tab on the brood box top bars, joined by a short ribbon instead.

| | I2S | PDM |
|---|---|---|
| Over Cat5e, 1-2 m | The current design, at 512 kHz. The PCB hasn't been built, so it is untested at full cable length. | Two signals. The clock rides the SCK pair with its ground as today. The [connectors ADR](../adr/0004-connectors.md) pairs SD with WS, which only worked because both change on the same clock edge. Under PDM, WS has no signal, so it should become the data line's return: grounded on the hive board and driven low by the main board, through its 33 Ω resistor, unless the main board ties it to ground directly. The clock runs at 1.536-3.072 MHz, 3-6 times faster than today. The ESP32-S3 samples data that has made a round trip through the cable (about 5 ns/m each way) plus the microphone's own data delay. At 1.536 MHz that must fit in a 325 ns half-period; at 3.072 MHz, 163 ns. |
| Over a short ribbon, about 0.8 m | Three signals plus I²C. Untwisted, but at 512 kHz the risk is low. | The [potential future design](../potential-future-design.md#7-risks) rates this its second-biggest risk: a 1-2 MHz clock on unshielded cable beside WiFi bursts. Shorter than the Cat5e run, but with no twist. |

There won't be a bench test, so [desk research on #28](https://github.com/johnf/esphome-beehive/issues/28) worked it out for the real run of 60-100 cm, across the top, down the side and under the stand. The IM73D122 has data valid at most 100 ns after the clock edge at a 100 pF load ([datasheet](https://static.chipdip.ru/lib/911/DOC028911535.pdf)). At 1 m the data line carries about 70 pF (Cat5e at most 56 pF/m, plus the ESD array). The cable round trip, data delay, RC and the ESP32-S3's input matrix add up to about 135 ns (estimate). Espressif doesn't document when the ESP32-S3 reads the data. At 1.536 MHz the margin is about 28 ns if it reads in the middle of the clock's low half, or about 190 ns if at its end ([#61](https://github.com/johnf/esphome-beehive/issues/61)). At 3.072 MHz the middle comes before the data does, and the microphone also needs a 48-52% duty cycle. **So the clock runs at 1.536 MHz, and 3.072 MHz may not work at all.**

The main signal-integrity risk is clock ringing, not length. An ESP32 pin driving through 33 Ω into a 100 Ω pair overshoots by about 25% at the microphone, which could double-clock it. Vendors are cautious past 15-20 cm ([InvenSense AN-1003](https://invensense.tdk.com/?p=6984), [ST](https://community.st.com/t5/mems-sensors/guidelines-on-maximum-length-allowable-on-pdm-microphone-lines/m-p/185673)), but their concern is load and termination, which these precautions cover:

- about 68 Ω of source termination on the clock at the main board, and the pin at its lowest drive strength
- about 100 Ω in series with data at the microphone, as Infineon suggests
- an unfitted 10-22 pF footprint at the microphone's clock pin, against WiFi pickup and ringing
- an unfitted buffer footprint on data at the microphone, in case the line needs driving
- a low-capacitance ESD array, and test points at both ends

## What wasn't verified

- Lifecycle on TDK's and Infineon's own pages. Both sites refused automated access, so status comes from DigiKey and Infineon's selection guide.
- Mouser stock for every part.
- Whether the IM73D122 and IM72D128 share a pinout as well as a package.
- Which clock edge the ESP32-S3 samples PDM data on, and its setup and hold times. Espressif doesn't document them.
- The ICS-43434's last-time-buy date.
- The ESP32-S3 PDM-to-PCM filter's gain and noise, which the noise-floor estimate assumes away.

[`docs/potential-future-design.md`](../potential-future-design.md) says the IM72D128 isn't stocked at LCSC. JLCPCB now holds 4,152, though LCSC's own API returned no stock for it.
