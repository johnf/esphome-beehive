# Potential future design

> **This is not the design of record.** It is a clean-sheet design written in December 2026 to
> test whether the history of this project had locked in the wrong parts or architecture. An agent
> was given only the requirements (brood temperature and humidity, in-hive sound, hive weight,
> ESPHome, solar and battery, WiFi, hobbyist builders) and no access to this repository. Where it
> disagrees with the current design, the open issues that cite this page decide what changes. Part
> stock, currents and several datasheet figures below are unverified, as the document says.

## Beehive monitor for Home Assistant: clean-sheet design

Written 20 December 2026. Part availability was checked on 19 and 20 December 2026 (method and
limits in [Parts](#parts-status-and-fallbacks)).

**Independence.** I did not look up or read `johnf/esphome-beehive` or any fork. Everything here
comes from the brief, the literature and other projects, which are named where used.

## The design in one page

```
                      ┌──────────── lid ────────────┐
                      │        honey supers         │
                      ├──── queen excluder ─────────┤
   brood tab ───────► │ ▄▄  on the two centre top   │◄── 8-way ribbon leaves over the
   (T, RH, mic)       │     bars, sensors face down │    back rim, runs down the back wall
                      │        brood box            │
                      ├──── bottom board ───────────┤
  live frame ───────► ╞═════════════════════════════╡──┐ node enclosure, on the live frame,
  one single-point    │        [ load cell ]        │  │ at the shaded rear: ESP32-S3, ADC,
  load cell           ╞═════════════════════════════╡──┘ charger, LiFePO4 cell
  base frame ───────►        existing hive stand
                                                         solar panel on its own stake,
                                                         limp 2-core lead to the node
```

| Must have | How | Key parts |
|---|---|---|
| Brood temperature and humidity | A 1 mm thick "brood tab" on the two centre top bars of the brood box, sensor facing down into the seam | Sensirion SHT40-AD1F (PTFE membrane) |
| Sound | PDM MEMS microphone on the same tab; indicators computed on the device, research-grade models on the Home Assistant host from optional uploaded clips | Infineon IM72D128V01 (IP57) |
| Weight | One 200 kg OIML C3 single-point load cell between two aluminium H-frames, 24-bit ratiometric ADC, temperature compensation from a sensor on the cell | Zemic L6G-C3-200kg, Nuvoton NAU7802 |
| ESPHome and Home Assistant | One custom board per hive, deep sleep with timed wakes, MQTT to Home Assistant, one custom ESPHome component for audio | ESP32-S3-WROOM-1-N16R8 |
| Power | One LiFePO4 cell, linear solar charger with temperature cut-off, buck-boost to 3.3 V, 6 V 3 W panel | 32700 LiFePO4 6 Ah, TI BQ25185, TI TPS63802 |

Estimated cost is about A$220 to A$280 per hive at five units (details in [Cost](#cost)).

Three things in this design are worth arguing about, and I would rather be compared on them than
on part numbers:

1. **Nothing is attached to the hive woodware.** The tab lifts out with its ribbon and hangs
   outside during an inspection. No drilled boxes, no modified frames.
2. **Audio is split.** The device computes cheap, robust indicators at a high listening duty. The
   heavier models run on the Home Assistant host from raw clips, because the published models do
   not yet generalise well enough to freeze into firmware.
3. **One good load cell, not four cheap ones.** Temperature stability decides whether the daily
   nectar flow is visible, and it is bought, not calibrated in.

---

## 1. Requirements as I read them

### The requirement, restated

A beekeeper with one to ten Langstroth hives in a Sydney backyard wants each colony's brood
temperature and humidity, hive weight, and acoustic state in Home Assistant, from a device that
other hobbyists can build, that survives bees, weather and weekly inspections, and that runs
unattended on solar power through winter.

### Assumptions

| # | Assumption | Why it matters |
|---|---|---|
| A1 | Frames run front to back, with Hoffman self-spacing end bars, leaving a gap of roughly 10 mm between adjacent top bars. | The tab's sensors sit in that gap. |
| A2 | There is at least 2 mm of space above the brood top bars under the queen excluder (top bee space, or a framed excluder). | The tab plus ribbon is 2 mm high. |
| A3 | The hive sits on a rigid, level stand, and the beekeeper accepts the hive being about 105 mm higher. | The scale goes between stand and bottom board. |
| A4 | The rear of the hive is shaded for most of the day (entrance facing north to east, as is usual in Sydney). | The node and load cell live there. |
| A5 | WiFi at the hive is usable but not strong: 2.4 GHz, WPA2, about -75 dBm or better. | Sets wake time and the antenna choice. |
| A6 | Home Assistant runs on a host that can run add-ons (Mosquitto, and a small audio service). | MQTT transport and host-side audio models. |
| A7 | A 10-minute reporting interval is enough. Swarms and robbing show within one or two samples. | Power budget. |
| A8 | The beekeeper accepts replacing the brood tab (about A$15) every season or two. | Propolis is not fully beatable. |
| A9 | Recording audio in the backyard is acceptable when it stays on the owner's own network, and clip upload is off by default. | A hive microphone can pick up faint voices. |
| A10 | "Modest cost" means clearly under the commercial equivalent, so about A$250 per hive, not A$80. | Justifies a certified load cell. |
| A11 | Builders can solder eight ribbon wires to 2.54 mm pads, crimp an IDC connector, drill and bolt aluminium, and print ASA. | Sets the build difficulty. |

### Questions for the owner

1. Do your boxes have top bee space, and do you use a flat or a framed queen excluder? (Tests A2.)
2. Do you run a single brood box all year, or ever a double? The tab belongs in the box with the queen.
3. Which way do the hives face, and is the back shaded in the afternoon? (Tests A4.)
4. What is the WiFi signal at the hive, measured with a phone at ground level behind it?
5. Are you comfortable with audio clips being stored on the Home Assistant host, and could the
   microphone hear a neighbour's yard?
6. Do you move hives (pollination, splits)? A scale that must travel changes the frame design.
7. Do you use a hive mat, a migratory lid or a telescopic lid? It affects where the ribbon can run.
8. Which matters more if they conflict: weeks of battery life in "swarm watch" listening, or a
   smaller panel and battery?
9. Do you already run an MQTT broker?
10. How many hives, and are they close enough together to share one solar panel? (Each node is
    independent in this design. Sharing is possible but adds cables across weighed platforms.)

---

## 2. Architecture

### What goes where

| Place | What | Why there |
|---|---|---|
| Inside, on the centre top bars of the brood box | Brood tab: SHT40-AD1F, IM72D128 microphone, decoupling. No processor, no connector. | This is where the colony regulates, and it is where the largest public audio dataset placed its microphone ([UrBAN](https://arxiv.org/abs/2406.03657), "atop the central frame of the bottom brood box", per [Abdollahi et al. 2026](https://arxiv.org/abs/2607.20386)). |
| Over the back rim and down the back wall | 8-way 1.27 mm ribbon, about 0.8 m | Field-makeable, 0.9 mm thick so bees cannot pass, and the tab lifts out without tools. |
| Under the hive | Scale: base H-frame, one load cell, live H-frame. DS18B20 bolted to the load cell. | Shade, and the hive protects it from rain. |
| On the live frame, at the rear | Node enclosure: ESP32-S3, NAU7802, charger, regulator, LiFePO4 cell | Shaded all day. Because it rides on the live side, only the solar lead crosses the weighing gap. |
| Beside the hive, 1 to 3 m away | 6 V 3 W panel on a stake, facing north at about 50° tilt | The hive would shade a panel behind it in winter, and the front is the flight path. |

### How the pieces connect

| Link | Signals | Cable |
|---|---|---|
| Tab to node | 3V3 (switched), GND, SDA, SCL, GND, PDM clock, GND, PDM data | 8-way ribbon, soldered and potted at the tab, IDC socket at the node |
| Load cell to node | E+, E-, S+, S-, shield | The cell's own 4-core cable, shortened, to a screw terminal |
| Cell temperature | 1-Wire | DS18B20 probe to a screw terminal |
| Panel to node | PV+, PV- | Thin silicone 2-core with a slack loop across the weighing gap |
| Node to Home Assistant | WiFi, MQTT, plus HTTP POST for audio clips | None |

The microphone clock runs only while recording, and the I²C sensor is read only while the clock is
stopped, so the two never share the ribbon at the same time.

### Where the audio analysis runs

| Option | For | Against |
|---|---|---|
| A. All on the device | Works without the host. No audio leaves the hive. Tiny payloads. | Models are frozen into firmware, but the science is not settled. No way to listen or label. Updating means reflashing every hive. |
| B. Raw audio to the host, all analysis there | Any model, easily updated. Clips can be kept and labelled. | Needs WiFi up for every listen, which costs power. Nothing works when the host is down. Privacy. |
| **C. Hybrid (recommended)** | Device does level, band spectrum, piping detection and an anomaly score, at high listening duty and with WiFi off. Host runs the strength and queen-state models on a few uploaded clips per hour, and keeps clips the beekeeper can play. | Two code bases: a custom ESPHome component and a small host service. |

Why hybrid wins:

- **The cheap indicators are the trustworthy ones.** Sound level, band energies and queen piping
  are well characterised and need only an FFT. They deserve a high listening duty, which is only
  affordable with the radio off.
- **The valuable models do not generalise yet.** The 2026 colony-strength model drops from
  r = 0.97 to r = 0.78 (mean error 3.3 frames of bees) when tested on hives it has not seen
  ([Abdollahi et al. 2026](https://arxiv.org/abs/2607.20386)). Queen-state classifiers show the
  same pattern ([Nolasco et al. 2019](https://www.arxiv.org/abs/1811.06330);
  [a 2026 preprint on unseen conditions](https://arxiv.org/pdf/2609.37845)). Models like this
  will be retrained, so they belong where they can be swapped.
- **Uploading is cheaper than it sounds.** A 60-second clip at 16 kHz, stored as 4-bit ADPCM, is
  about 480 kB. That is a few seconds of WiFi, roughly 0.2 mAh.
- **Exactness.** The published modulation tensorgram uses a 100 ms window, 12.5 ms hop and a
  60-second second-stage window over 15-minute segments. A device approximation would not match
  the published models' inputs. The host can compute them exactly from raw audio.

Clip upload is off by default (assumption A9). With it off, the device still gives level,
spectrum, piping and the anomaly score.

### Why one board per hive, and why this processor

- **ESP32-S3**, not C6 or the original ESP32: ESPHome supports PDM microphones only on the ESP32
  and ESP32-S3 ([ESPHome I²S microphone](https://esphome.io/components/microphone/i2s_audio/)), and
  the S3 has a floating-point unit, vector instructions for FFTs, and PSRAM for audio buffers.
- **A custom board**, not a dev board on a carrier: dev boards waste tens of microamps to
  milliamps in sleep (USB bridges, LEDs, poor regulators), and the board needs the ADC, charger and
  connectors anyway. JLCPCB assembles it from stocked parts.
- **MQTT**, not the native API, for the sleeping node. A sleeping native-API device shows as
  unavailable between wakes and must wait for Home Assistant to connect to it. MQTT publishes and
  sleeps, and the last values stay visible. This is close: the native API is simpler to set up and
  I would switch if ESPHome's handling of sleeping devices has improved. I could not confirm that
  it has.

---

## 3. Each must have

### 3.1 Brood temperature and humidity

**Measurement.** A Sensirion SHT40-AD1F on the underside of the brood tab. The tab is a 45 × 28 mm,
1.0 mm FR4 board that lies across the two centre top bars. The sensors sit on a strip along its
centre line, over the gap between the bars, so they look straight down the seam between the two
central combs. The "-AD1F" variant has a factory PTFE membrane over the sensing opening
([Sensirion SHT4x datasheet](https://sensirion.com/resource/datasheet/sht4x)).

**Targets.**

| | Target |
|---|---|
| Temperature accuracy | ±0.2 °C (sensor typical), reported to 0.01 °C |
| Humidity accuracy | ±2 to 3% RH when new, degrading as bees coat the membrane |
| Sampling | Every 5 minutes, published every 10 |
| What it should show | 34 to 36 °C and very stable when there is brood beneath it; drifting towards ambient when there is not |

**Honest limits.**

- The top bars above the brood are a proxy for the brood nest core, typically a degree or so
  cooler. It is the same compromise BroodMinder makes with a sensor resting on the top bars
  ([retailer description](https://foxhoundbeecompany.com/products/broodminder-th2-temperature-and-humidity-sensor)).
  The stability of the reading matters more than its absolute value.
- If the brood nest moves off-centre, the reading falls even though the colony is fine. A second
  tab position, or the temperature array in section 8, fixes that.
- Humidity sensors do not last in hives. Bees varnish everything. The design answers this with the
  membrane, a self-test, and a cheap replaceable tab. The self-test: fire the SHT40's built-in
  heater for one second once a day and check that humidity dips and recovers. A blocked membrane
  responds slowly, and the device raises a "humidity sensor blocked" flag.

**Rejected.**

| Alternative | Why not |
|---|---|
| Probe through a hole in the box wall into the seam | Measures the true core, but it pins the seam: frames cannot be slid sideways, bees build comb around it, and every brood box needs drilling. |
| Sensor built into a frame | The frame gets moved, swapped and extracted. The cable gets in the way of every inspection. |
| Sensor at the wall, serviced from outside | Easy to service, but the wall is the edge of the cluster, not the brood nest. |
| BME280 or BME680 | No membrane option, more self-heating, and the barometer adds nothing. |
| DS18B20 alone | Robust, and it is the fallback if humidity proves hopeless, but the brief asks for humidity. |
| SHT45 (±1% RH) | Paying for accuracy that propolis removes in a month. |

### 3.2 Sound

#### What the research supports

| Claim | Evidence | My confidence | What the device does |
|---|---|---|---|
| Colony activity, daily rhythm | Bee sound energy sits at 100 to 600 Hz, never above 2 kHz for the informative bands ([Książek et al. 2025](https://www.mdpi.com/1424-8220/25/14/4424)). | High | Level and band spectrum every listen. |
| Queen piping | Toots: about 400 Hz (350 rising to 500 Hz as the queen ages), a one-second pipe then 0.2-second pulses. Quacks: 300 to 350 Hz, trains of 0.2-second pulses ([Ramsey et al. 2020](https://pmc.ncbi.nlm.nih.gov/articles/PMC7298004); Michelsen et al. 1986, *J. Comp. Physiol. A* 158:605, cited from memory). | High for detection | On-device detector, with the triggering clip kept for a human to hear. |
| Piping predicts swarming | Only afterswarms. In undisturbed colonies there was **no piping before the primary swarm**. Tooting began 4 to 7 days after it and continued until the last afterswarm ([Ramsey et al. 2020](https://pmc.ncbi.nlm.nih.gov/articles/PMC7298004)). | High | Alert reads "virgin queens present, afterswarm likely", not "swarm warning". |
| Primary swarm prediction days ahead | Ramsey reports over 90% accuracy up to 30 days ahead, from night-time 18 to 800 Hz spectra. But that used accelerometers embedded in the comb, a few dozen colonies, and has not been shown with a microphone. | Low for this device | Store 3-minute averaged night spectra so the method can be tried later. No alert promised. |
| Queenlessness | Sound changes within about an hour of queen removal, strengthens over five hours, becomes lower and louder, and returns to normal 9 to 10 days after a queen is reintroduced. Five colonies, visual comparison, no classifier ([Kanelis et al. 2023](https://pmc.ncbi.nlm.nih.gov/articles/PMC10669568/)). Classifiers exist but drop sharply on unseen hives ([Nolasco et al. 2019](https://www.arxiv.org/abs/1811.06330)). | Medium within one hive, low across hives | Per-hive anomaly score against that hive's own baseline, confirmed by brood temperature. |
| Colony strength | Modulation features predict frames of bees: mean error 1.0 frame on random splits, 3.3 frames on unseen hives ([Abdollahi et al. 2026](https://arxiv.org/abs/2607.20386)). | Medium for trend, low for absolute | Host-side model, shown as a trend. |

The owner should expect activity and piping to work, queenlessness to be a useful hint, and
strength to be a rough trend. Anyone promising more from a single microphone is ahead of the
literature.

#### Microphone and placement

- **Part:** Infineon IM72D128V01, a bottom-port PDM microphone rated IP57 at the component, 1.62 to
  3.6 V ([DigiKey listing](https://www.digikey.com/en/products/detail/infineon-technologies/IM72D128V01XTMA1/16730911),
  [Infineon](https://www.infineon.com/part/IM72D128)). The dust and water rating is the reason to
  choose it: the brood nest is at 50 to 80% RH with condensation events.
- **Mounting:** on the top side of the tab, sound port through the board to the underside, next to
  the SHT40. The top side is potted flat.
- **Guard:** a 316 stainless woven mesh cap, 8 mm wide and 1 mm proud, soldered to the underside
  over both sensors. It sits in the gap between the top bars, which also locates the tab. Bee sound
  of interest is below 2 kHz, where a thin propolis film attenuates little. The guard is the least
  certain part of the whole design. See [Risks](#7-risks).
- **Why PDM:** two signal wires instead of three, and ESPHome supports it on the S3.

#### Capture and processing

| Setting | Value | Reason |
|---|---|---|
| Sample rate | 16 kHz, 16-bit | Matches UrBAN. Leaves margin above the 2 kHz of interest. |
| Normal listening | 30 seconds every 5 minutes (10% duty) | Catches piping bouts over a day at low power. |
| Swarm watch | 60 seconds every 2 minutes, dawn to dusk, switched from Home Assistant | For the week after a swarm or when queen cells are seen. |
| Night spectra | 3-minute averages, 18 to 800 Hz, 3 Hz bins, 10 pm to 4 am | Matches Ramsey's method, for later experiments. |
| Clip upload (optional) | One 60-second clip every 30 minutes, plus any clip that triggered the piping detector | Feeds host models and lets the beekeeper listen. |

On the device, per listen:

1. **Level:** RMS in dB over 80 to 2000 Hz, after a 75 Hz high-pass (the cut-off Książek et al. use
   against mains and wind).
2. **Band spectrum:** 16 log-spaced bands from 80 to 2000 Hz.
3. **Piping detector:** in 280 to 550 Hz, look for a narrow tone standing well above the hum, held
   for at least 0.6 seconds and followed by three or more 0.2-second pulses (toot), or a train of
   at least four 0.2-second pulses at 280 to 360 Hz (quack). Count per hour.
4. **Anomaly score:** distance of the current band spectrum from this hive's own median for the
   same hour over the past 7 days.
5. **Microphone health:** the ratio of energy above and below 1 kHz. A blocked port shows as a
   falling ratio.

On the host: exact modulation tensorgrams and the strength model from uploaded clips, a
queen-state model when a trustworthy one exists, and clip storage with playback in Home
Assistant's media browser.

**Rejected.**

| Alternative | Why not |
|---|---|
| TDK ICS-43434 or INMP441 (the usual hobby I²S microphones) | Both are end of life. TDK lists the ICS-43434 as EOL, with last-time-buy in June 2026 ([TDK](https://www.invensense.tdk.com/en-us/products/microphone/ics-43434), [Octopart](https://octopart.com/part/invensense/ICS-43434)). |
| TDK T5848 (I²S, current) | 1.8 V supply only, which would put a regulator and level shifting on the tab. |
| Accelerometer in the comb, as Ramsey used | Immune to propolis, and the best signal for piping. But research-grade sensors cost hundreds of dollars, MEMS parts are roughly a thousand times noisier, the public datasets and models are microphone-based, and it must be embedded in a frame. Worth an experiment (section 8). |
| Microphone in the wall, serviced from outside | Close second. It avoids the ribbon carrying audio and can be cleaned without opening the hive. I rejected it because it needs a hole in every brood box, it does not match the dataset placement, and the tab is needed for temperature anyway. It is the fallback if the tab microphone fails in testing. |
| Microphone outside at the entrance | Książek et al. found outside recordings far less informative for simple models. |
| Electret capsule with analogue cable | Noise pickup on a long analogue run, and no moisture rating. |

### 3.3 Weight

**Measurement.** One aluminium single-point load cell, 200 kg, OIML C3 class, mounted between two
H-shaped frames. The whole hive stands on the upper (live) frame. This is the arrangement the
[BEEP base](https://github.com/beepnl/measurement-system-v3) (one weight sensor in a stiff frame)
and the German beelogger and [Hiveeyes](https://community.hiveeyes.org/t/untersuchung-und-datensammlung-zur-temperaturabhangigkeit-des-gesamten-wagezellen-subsystems/245)
communities settled on after years of trying alternatives.

- **Cell:** Zemic L6G-C3-200kg: aluminium, IP65, 2.0 mV/V, rated for platforms up to about
  600 × 600 mm ([Zemic spec sheet](https://cdn.shopify.com/s/files/1/0489/6990/8374/files/L6G_Spec_sheet.pdf)).
  200 kg gives a 100 kg hive a twofold margin for a beekeeper leaning on it or dropping a super.
- **ADC:** Nuvoton NAU7802, 24-bit, I²C, with its own low-noise regulator supplying the bridge at
  2.7 V so the reading is ratiometric. ESPHome has a native component with gain, regulator voltage
  and calibration settings ([ESPHome NAU7802](https://esphome.io/components/sensor/nau7802/)).
- **Temperature:** a DS18B20 probe bolted to the cell body.

**Targets.**

| | Target | Basis |
|---|---|---|
| Resolution | 5 g | About 2 g RMS noise at 10 samples a second and gain 128 (my estimate from the datasheet, to confirm on the bench), then a median of 16 samples. |
| Day-to-day repeatability at the same hour | ±30 g | Compare 4 am readings, when all bees are home and temperature is steady. |
| Error across a 20 °C daily swing, after compensation | ±50 g | C3 class allows about 0.02% of capacity per 10 °C on zero, or 40 g per 10 °C raw for this cell. Linear compensation should recover half or more. |
| Seasonal absolute drift | ±300 g | Cannot be checked without unloading the scale. Stated, not hidden. |
| Sampling | Every 5 minutes, published every 10 | A swarm leaving is a step of 1.5 to 3 kg within 15 minutes. |

What those targets make visible: daily nectar gain (hundreds of grams to several kilograms),
overnight loss from respiration and drying nectar, the morning dip as foragers leave, a swarm,
robbing, and the beekeeper adding or removing boxes
([NASA HoneyBeeNet on scale hives](https://honeybeenet.gsfc.nasa.gov/About/ScaleHives.htm)).

**Temperature compensation.**

1. Before the hive goes on, load the scale with a fixed 30 to 40 kg (pavers or water drums) for
   five days.
2. A Home Assistant script fits weight against cell temperature and writes one number, grams per
   degree, to the device.
3. The device applies it. Raw and compensated weight are both published, so the fit can be redone.

Individual cells vary in sign and size of drift, and good cells beat cheap ones by a wide margin in
the Hiveeyes tests, which also found that shading the cell and its cable matters as much as
anything else. So: per-unit calibration, shade, and a certified cell.

Rain is a real source of error that no electronics removes: a wooden hive takes up water. The
dashboard should mark rain periods (Home Assistant already knows the weather) instead of
pretending the weight is honey.

**Rejected.**

| Alternative | Why not |
|---|---|
| Four 50 kg bathroom-scale half-bridge cells | The cheapest route, about A$10. Poor creep and temperature behaviour, four drift sources that cannot be separated, and fiddly mounting. The Hiveeyes verdict on cheap cells with an HX711 was that temperature compensation "does not work". |
| Four bar cells at the corners ([BeeMoS](https://github.com/Hackuarium/beemos) style) | Flatter, but four cells to match and four to drift, and not available as certified parts at this price. |
| Weighing one edge only, hive hinged on the other | Half the cost. But it assumes the centre of mass never moves, and honey is stored unevenly. |
| HX711 | Ubiquitous and native in ESPHome. Bit-banged timing, noisier, weaker temperature behaviour, and its analogue supply is awkward at 3.3 V. Fine for a budget build. |
| ADS1232 | Arguably the best ADC for the job, but no native ESPHome component. Second choice. |
| A cheap 300 kg postal platform scale, rewired | Tempting: about A$60 with platform and cell included. Unknown cell quality and painted steel that rusts. A reasonable budget variant, since it wires to the same board. |

### 3.4 ESPHome and Home Assistant

- **Native components:** `deep_sleep`, `wifi` (static IP, `fast_connect`, off at boot), `mqtt`,
  `i2c`, `sht4x`, `nau7802`, `dallas_temp`, `adc` for battery voltage.
- **Custom component `hive_audio`:** takes samples from ESPHome's `microphone`, runs the DSP in
  section 3.2, holds the piping counters and baseline in RTC memory and flash, and uploads clips by
  HTTP POST.
- **Wake pattern:** every 5 minutes, wake with WiFi off, weigh, read the tab, listen for
  30 seconds, compute, sleep. Every second wake, bring WiFi up, publish, upload if enabled, check
  a retained "stay awake" topic for firmware updates, sleep.
- **Urgent events** (weight step over 1 kg, piping detected) publish on the wake that sees them.
- **Host side:** Mosquitto, plus a small add-on that receives clips, runs models and publishes
  results back over MQTT. Home Assistant blueprints ship with the design for the alerts in
  section 6.

---

## 4. Power

### Supply

| Part | Choice | Why |
|---|---|---|
| Battery | One 32700 LiFePO4 cell, 6 Ah, about 19 Wh | Tolerates heat far better than lithium-ion and does not go into thermal runaway, which matters beside a wooden box of wax in an Australian summer. |
| Charger | TI BQ25185, set to 3.6 V | Accepts 3 to 18 V directly from a panel, tracks a weak source, and stops charging outside 0 to 45 °C using a thermistor on the cell ([TI BQ25185](https://www.ti.com/product/bq25185)). |
| Regulator | TI TPS63802 buck-boost to 3.3 V | A LiFePO4 cell sits at 3.2 to 3.3 V, too close to 3.3 V for a linear regulator during WiFi bursts. A buck-boost keeps the rail in specification from full to empty, and lets the same board take a lithium-ion cell. |
| Panel | 6 V, 3 W, on a stake | See the budget below. A linear charger wastes panel voltage, not current, and current is what is needed. |
| Switching | The tab and the load cell bridge are powered only while read | Sleep current is then the module, regulator and charger alone. |

Close call: connecting the LiFePO4 cell directly to the 3.3 V rail removes the regulator and is
widely done. I would not publish it, because a cell charged to 3.6 V sits at the ESP32-S3's
maximum rated supply.

### Budget

Currents are datasheet-based estimates at 3.3 V. They must be measured on the first board.

| Load | Assumption | mAh per day |
|---|---|---|
| Sleep | 40 µA, all day | 1 |
| Listening and DSP | 35 mA for 30 s, every 5 minutes | 84 |
| Weighing | 9 mA for 2 s, every 5 minutes | 1 |
| WiFi publish | 110 mA average for 6 s, every 10 minutes | 26 |
| Clip upload (optional) | 150 mA for 4 s, every 30 minutes | 8 |
| **Total at 3.3 V** | | **120** |
| **From the cell**, after 88% regulator efficiency | about 0.45 Wh | **about 140** |

| Scenario | Use per day | Harvest per day | Result |
|---|---|---|---|
| Typical winter day | 140 mAh | June mean exposure at Observatory Hill is 8.7 MJ/m², or 2.4 peak sun hours on the flat ([BOM station 066062](https://www.bom.gov.au/climate/averages/tables/cw_066062_All.shtml)), about 3.5 on a panel tilted 50° north (my estimate). A 3 W panel delivers about 450 mA: roughly 1,500 mAh. | Ten times the load. |
| Worst winter week | 140 mAh | Assume 0.5 peak sun hours every day for seven days: about 220 mAh. | Still positive. |
| No sun at all | 140 mAh | 0 | 4.8 Ah usable lasts about 34 days. |
| Swarm watch, spring | about 700 mAh | Spring harvest is well above winter. | Sustainable in spring. In a dull winter week it would draw the cell down, so it switches itself off below 30% charge. |

The system is deliberately oversized. A 1 W panel and an 18650 LiFePO4 cell (1.6 Ah, about 9 days
with no sun) would also work, and suit a builder who wants a smaller box.

---

## 5. Mechanical and environmental

### Brood tab

- **Board:** 45 × 28 mm, 1.0 mm FR4, black solder mask, hard gold or ENIG finish.
- **Underside:** bare and flat except for the mesh cap over the two sensors. No crevices between 1
  and 4 mm, which is where small hive beetle hide from bees.
- **Top side:** microphone and passives under a flat pour of epoxy, ribbon soldered to 2.54 mm
  pads and buried in the same pour. Finished height about 2 mm.
- **No connector inside the hive.** Connectors corrode and fill with propolis.
- **In use:** it lies across the two centre top bars with the cap in the gap. The ribbon runs
  along one top bar to the back rim and out between the brood box and whatever sits on it. At
  inspection, lift the tab with the hive tool and hang it outside the box by its ribbon.
- **Outside:** the ribbon runs down the back wall under a strip of aluminium tape, which protects
  the PVC from sun and from the hive tool.

### Scale

- **Frames:** two H-frames of 30 × 30 mm aluminium T-slot extrusion, each two 450 mm rails and one
  300 mm cross-member, joined with standard corner brackets. Cut with a hacksaw, assembled with a
  hex key. No welding.
- **Cell:** bolted between the two cross-members with spacer plates, so that only the cell
  connects the frames. The arrow on the cell points down.
- **Overload stops:** four bolts in the base frame with a 1 mm gap under the live frame, so a
  dropped super loads the stops and not the cell.
- **Height:** about 105 mm in total.
- **Fixing:** the bottom board sits on the live frame between two angle cleats. The hive strap goes
  around the hive and the live frame only, never the base.
- **Why aluminium and not timber:** timber takes up water and its weight would change with the
  weather, on the measured side of the scale.
- **Things that bridge the gap and spoil readings:** leaves, mud wasp nests, snails, grass. Keep
  the gap open and visible, and let Home Assistant flag a scale whose weight stops showing the
  normal daily rhythm.

### Node enclosure

- **Printed in ASA**, about 125 × 85 × 50 mm, which fits a 180 mm printer with room to spare. Not
  PLA or PETG, which soften or degrade in a Sydney summer.
- **Built to shed rain, not to be submerged.** Printed walls are not watertight, so: four
  perimeters, an overlapping lid with a printed TPU gasket, every cable entering from below with a
  drip loop, and a conformal coating on the board.
- **Breathing:** one adhesive ePTFE vent, so daily heating and cooling does not pump damp air past
  the gasket. A desiccant sachet inside.
- **Ants:** they nest in warm dry boxes. No opening wider than 0.5 mm, foam around the ribbon slot,
  and the usual ant barrier on the stand legs, which the hive needs anyway.
- **Heat:** the module is rated to 65 °C. Mounted in shade at the rear, light-coloured, it should
  stay under 55 °C on a 45 °C day. The charger stops charging above 45 °C at the cell.
- **Ribbon entry:** a slot in the base with a closed-cell foam seal. The IDC socket plugs onto a
  header inside.

### Boards

| Board | Layers and size | Assembly |
|---|---|---|
| Node | 2 layers, about 70 × 50 mm | JLCPCB, one side. Hand-fit: screw terminals and battery leads. |
| Brood tab | 2 layers, 45 × 28 mm, 1.0 mm | JLCPCB, two sides (SHT40 below, microphone above). Hand-fit: mesh cap, ribbon, epoxy. |

---

## 6. Home Assistant

### Entities per hive

| Group | Entity | Unit |
|---|---|---|
| Brood | Brood temperature | °C |
| | Brood humidity | % |
| | Brood temperature stability (24-hour standard deviation) | °C |
| | Humidity sensor blocked | on/off |
| Weight | Hive weight (compensated) | kg |
| | Hive weight (raw) | kg |
| | Load cell temperature | °C |
| | Daily weight change (4 am to 4 am) | kg |
| | Daytime gain and overnight loss | kg |
| | Morning departure dip (a proxy for forager numbers) | g |
| | Weight step event, with size | kg |
| Sound | Sound level | dB |
| | Band spectrum, 16 bands (attributes of one sensor) | dB |
| | Toots in the last hour, quacks in the last hour | count |
| | Piping detected | on/off |
| | Acoustic anomaly score | 0 to 1 |
| | Colony strength estimate (host) | frames of bees |
| | Microphone blocked | on/off |
| | Latest clip (media) | |
| Device | Battery voltage and charge estimate | V, % |
| | Charging | on/off |
| | WiFi signal, last seen, firmware version | |
| Controls | Swarm watch, clip upload, stay awake for update | switches |
| | Tare, set known weight, temperature coefficient | button, numbers |
| | Inspection mode (suppresses alerts for two hours) | switch |

### Alerts

| Alert | Trigger | What the beekeeper should think |
|---|---|---|
| Swarm has probably left | Weight falls 1 to 4 kg within 20 minutes between 9 am and 5 pm, with no inspection flagged | Look for the cluster now. Turn on swarm watch. |
| Virgin queens present | Piping in three or more listens within 24 hours | Afterswarm likely within days. Inspect for queen cells. |
| Possible queen problem | Anomaly score high for 12 hours, and brood temperature stability worsening over the following fortnight | Check for eggs. Low confidence until the temperature agrees. |
| Brood nest lost or moved | Brood temperature below 32 °C, or stability worse than 1 °C, for 48 hours in the brood season | Broodless, queenless, or the nest has shifted off-centre. |
| Robbing or dearth | Weight falling more than 0.5 kg a day for three days in the flow season, or a daytime fall with high sound level | Reduce the entrance. Check stores. |
| Flow on | Daily gain above 0.5 kg for three days | Think about adding a super. |
| Super nearly full | Weight gained since the last super was added exceeds a set amount | Add a super or extract. |
| Low stores | Weight below a threshold the beekeeper sets for autumn and winter | Feed. |
| Hive disturbed | Weight changes by more than 5 kg, or goes to zero, outside inspection mode | Lid off, hive knocked over, or theft. |
| Maintenance | Battery under 30%, node not seen for an hour, sensor blocked, scale rhythm missing | Fix the monitor, not the bees. |

A weight step of a few kilograms followed by its reverse within two hours is logged automatically
as an inspection, so the beekeeper rarely needs to press the inspection switch.

---

## 7. Risks

Ranked by how likely each is to disappoint, with the cheapest test that settles it.

| # | Risk | Why I worry | Prototype |
|---|---|---|---|
| 1 | Bees block the microphone and humidity sensor | No published standard exists for protecting a microphone in a hive. The best-documented method is a large 3.2 mm mesh cage built into a frame ([Książek et al. 2025](https://www.mdpi.com/1424-8220/25/14/4424)), which this design rejects for getting in the way. | Put three tabs in one hive for eight weeks: fine mesh cap, bare membranes, and a 3.2 mm mesh cap. Log the microphone health ratio and the humidity self-test. |
| 2 | PDM audio over 0.8 m of ribbon | A 1 to 2 MHz clock on unshielded cable, next to WiFi bursts. | Bench test with the real ribbon at 0.5, 1 and 1.5 m before ordering boards. If it fails, the fallback is the wall-mounted microphone on a 10 cm lead. |
| 3 | Weight drift hides the daily flow | Everything depends on one cell's behaviour through 20 °C swings and direct sun on the frame. | One scale with 40 kg of pavers, outdoors for two weeks. Target ±50 g after compensation. |
| 4 | The acoustic alerts mislead | Queenlessness and strength do not transfer between hives in the literature. | Run with clip upload on for a season, label inspections, and score the indicators before enabling those alerts for other builders. |
| 5 | The ribbon is cut where it crosses the rim | Boxes are twisted apart with a hive tool. | Field trial. Mitigation: route it at a back corner and mark the spot on the box. |
| 6 | WiFi from under a hive | A box of honey and wet timber absorbs 2.4 GHz, and the node sits beside an aluminium frame. | Measure signal with a bare module at the mounting point before building. The board takes the external-antenna module variant unchanged. |
| 7 | Sleep current and listening current higher than estimated | The budget is from datasheets. | Measure the first board with a current profiler. |
| 8 | Printed enclosure leaks, cooks or fills with ants | Layer lines, summer, and Sydney's ants. | One box outdoors over summer with a humidity logger inside. |
| 9 | Custom component breaks with ESPHome releases | ESPHome's audio internals change often. | Keep the component small, depend only on the `microphone` interface, and pin the ESPHome version in the published configuration. |
| 10 | Parts | See below. | |

**Prototype order:** risk 2 on the bench this week (it can change the architecture), then risks 1
and 3 outdoors in parallel, because both need weeks of elapsed time.

### Parts: status and fallbacks

**How I checked.** On 19 and 20 December 2026 I used manufacturer pages, distributor listings and
search-engine snapshots of LCSC and JLCPCB pages. LCSC's own pages did not show live quantities to
my tools, so the LCSC figures below are recent snapshots, not same-day counts. Only the ESP32-S3
module figure is a dated JLCPCB snapshot. Re-check every line on the day of ordering.

| Part | Status found | Stock found | Concern | Fallback |
|---|---|---|---|---|
| ESP32-S3-WROOM-1-N16R8 | In production | 21,556 at JLCPCB, snapshot dated 19 Dec 2026 ([pcbparts.dev](https://pcbparts.dev/parts/esp32-s3-wroom-1-n16r8/)) | Rated to 65 °C only | N8R2 variant (85 °C), or the -1U external antenna variant. Same footprint. Stock not checked. |
| Nuvoton NAU7802SGI | In production, JLCPCB extended part ([JLCPCB](https://jlcpcb.com/partdetail/C5180029)) | About 1,400 at LCSC ([C5180029](https://www.lcsc.com/product-detail/C5180029.html)); 129,000 at DigiKey | **Single source, thin at LCSC** | ADS1232 (needs a custom ESPHome component) or HX711 (native, lower performance). Different footprints. |
| Infineon IM72D128V01 | Active and preferred, per Infineon | 131,000 at DigiKey. **Not found at LCSC.** | **Not an LCSC stock part.** Order through JLCPCB's global sourcing, or consign. This is the one place I depart from "LCSC stocked", for the IP57 rating. Single source. | MEMSensing MSM261DGT003, PDM, about 6,200 at LCSC ([C48227730](https://www.lcsc.com/product-detail/mems-microphones_mems-msm261dgt003_C48227730.html)). No ingress rating, different footprint, so a second tab layout. |
| Sensirion SHT40-AD1F-R2 | In production (datasheet revised June 2026) | Thousands at RS and other distributors. **The LCSC listing I found under this name is a Tokmas-branded part, not Sensirion** ([C54823945](https://www.lcsc.com/product-detail/C54823945.html), 559 in stock). | **Clone risk.** Source the genuine part through global sourcing. | SHT41-AD1F (same footprint). Or SHT40-AD1B, which LCSC usually carries, with a separate membrane sticker. |
| TI BQ25185DLHR | In production (datasheet revised January 2026) | Between 440 and 5,500 at LCSC across snapshots ([C19725033](https://www.lcsc.com/product-detail/C19725033.html)) | Single source. LCSC figures disagree. | Consonance CN3058E ([C112011](https://www.lcsc.com/product-detail/C112011.html), about 4,400 at LCSC). Input limited to 6 V, so it needs a 5 V panel and a clamp. Also single source. |
| TI TPS63802DLAR | In production | About 21,600 at LCSC (C2845237, category page snapshot) | Single source | TPS63020, or omit and run the cell direct to the rail (see section 4). |
| Zemic L6G-C3-200kg | In production | Not checked at a specific Australian seller | Lead time and freight for one-off buyers. I could not read the specification table, so dimensions and drift figures above are C3 class limits, not this cell's datasheet. | Bosche H40A, or any OIML C3 aluminium single-point cell of 150 to 200 kg. The frame takes any of them with different spacer plates. |
| 32700 LiFePO4 cell, 6 V panel, DS18B20 probe | Commodity | Not checked individually | Counterfeit DS18B20s and overstated cell capacity are common | Buy from a seller that publishes test data. An 18650 LiFePO4 cell fits the same board. |

**Parts I rejected for lifecycle.** ICS-43434 (EOL, last-time-buy passed in June 2026), INMP441
(long obsolete, still sold on modules from old stock), TDK T3902 (TDK's own page says EOL, though
resellers show it active).

### Cost

Estimates per hive, building five, in Australian dollars at about US$0.65. Not quoted prices.

| Item | A$ |
|---|---|
| Node board, assembled | 35 to 45 |
| Brood tab, assembled, with ribbon and mesh | 15 to 20 |
| Load cell, C3, 200 kg | 70 to 110 |
| Aluminium extrusion, brackets, bolts | 40 to 55 |
| LiFePO4 cell and thermistor | 10 to 15 |
| Solar panel, stake, lead | 20 to 25 |
| Enclosure filament, gasket, vent, desiccant | 8 |
| DS18B20 probe, terminals, sundries | 12 |
| **Total** | **about 220 to 280** |

A budget build with a rewired postal scale and an HX711 comes to about A$130, with a worse scale.

---

## 8. What we have not thought of

Ranked by value against cost and effort. "v1" means I would put it in the first version.

| Rank | Addition | What it tells the beekeeper | Cost and effort | Verdict |
|---|---|---|---|---|
| 1 | **Derived weight metrics**: morning departure dip, overnight loss, flow start and end | Forager numbers, consumption, when the flow turns on and off | Software only | **v1** |
| 2 | **Automatic inspection log** from weight steps | A record of when the hive was opened and boxes added, with no typing | Software only | **v1** |
| 3 | **Battery, solar and sensor-health telemetry** | Whether to trust the data | Two resistors, software | **v1** |
| 4 | **Listen to the hive** from Home Assistant | Human confirmation of piping, and it is simply delightful | Comes with clip upload | **v1**, opt-in |
| 5 | **Expansion header** (I²C and 1-Wire) on the node | Makes everything below a plug-in | A$1 | **v1** |
| 6 | **Accelerometer on the node** | Hive knocked, tilted or lifted, even between wakes, by waking the processor | A$2, low effort | **v1** if the board has room. Otherwise v2, since weight already catches most of it. |
| 7 | **Temperature in the top super**, a DS18B20 on the header | Whether bees are working the super, and winter cluster position | A$4 | v2. Trivial through the header. |
| 8 | **Temperature array across all frames**, 5 to 8 sensors on a longer tab | Width of the brood nest, which is a direct measure of colony size, and whether the nest has moved | New tab layout, about A$10 | v2, and the one I would build next. It also fixes the off-centre weakness of a single sensor. |
| 9 | **Shade air temperature and humidity at the hive** | Context for brood regulation and nectar drying | A$4, but the enclosure biases it. Home Assistant usually has weather already. | v2 |
| 10 | **Shared labelled dataset** from builders who opt in | The only route to queen-state and strength models that work on Australian hives | Effort, consent and hosting | Plan for it in v1's clip format. Build later. |
| 11 | **Comb accelerometer**, as Ramsey used | Best piping signal, and the only tested route to primary swarm prediction | Embedded in a frame, cabled, noisy with affordable parts | Experiment on one hive |
| 12 | **Brood nest CO₂** | Ventilation and colony metabolism | A$40, power hungry, fouls quickly | Not yet |
| 13 | **Entrance traffic counter** (optical or camera) | Foraging and robbing directly | Hard mechanically, needs cleaning, high power for a camera | Not yet. The departure dip gives much of it for free. |
| 14 | **Varroa or small hive beetle sensing** | The thing beekeepers most want | No cheap sensor works | No |

So the first version adds, beyond the four must haves: the derived weight metrics, the automatic
inspection log, health telemetry, clip playback and the expansion header.

---

## Sources

**Bee acoustics**

- Kanelis et al. 2023, *Decoding the Behavior of a Queenless Colony Using Sound Signals*, Biology 12(11):1392. <https://pmc.ncbi.nlm.nih.gov/articles/PMC10669568/>
- Abdollahi et al. 2026, *Improved Monitoring of Honey bee Colony Strength via Audio IoT Sensors, Modulation Tensorgrams and Recurrent Neural Networks*. <https://arxiv.org/abs/2607.20386>
- Abdollahi et al., *UrBAN: Urban Beehive Acoustics and PheNotyping Dataset*. <https://arxiv.org/abs/2406.03657>
- Ramsey et al. 2020, *The prediction of swarming in honeybee colonies using vibrational spectra*, Scientific Reports 10:9798. <https://pmc.ncbi.nlm.nih.gov/articles/PMC7298004>
- Książek, Libal and Król-Nowak 2025, *Spectral Components of Honey Bee Sound Signals Recorded Inside and Outside the Beehive*, Sensors 25(14):4424. <https://www.mdpi.com/1424-8220/25/14/4424>
- Nolasco et al. 2019, *Audio-based identification of beehive states*. <https://www.arxiv.org/abs/1811.06330>
- *Acoustic Honeybee Queen-State Detection Under Unseen Conditions*, 2026 preprint (search summary only, not read in full). <https://arxiv.org/pdf/2609.37845>
- Michelsen, Kirchner, Andersen and Lindauer 1986, *The tooting and quacking vibration signals of honeybee queens*, J. Comp. Physiol. A 158:605–611. Cited from memory, not re-read.

**Prior art I learned from**

- BEEP base v3 (one load cell in a stiff frame, on-board audio FFT). <https://github.com/beepnl/measurement-system-v3>
- Hiveeyes community load cell temperature tests. <https://community.hiveeyes.org/t/untersuchung-und-datensammlung-zur-temperaturabhangigkeit-des-gesamten-wagezellen-subsystems/245>
- beelogger (single-point cell between H-frames), known from the Hiveeyes discussions.
- Hackuarium BeeMoS (four-cell scale). <https://github.com/Hackuarium/beemos>
- BroodMinder TH2 (sensor resting on brood top bars), from retailer descriptions. <https://foxhoundbeecompany.com/products/broodminder-th2-temperature-and-humidity-sensor>
- NASA HoneyBeeNet scale hives. <https://honeybeenet.gsfc.nasa.gov/About/ScaleHives.htm>

**ESPHome**

- NAU7802. <https://esphome.io/components/sensor/nau7802/>
- I²S and PDM microphone. <https://esphome.io/components/microphone/i2s_audio/>
- WiFi fast connect and static IP. <https://www.esphome.io/components/wifi/>

**Parts and climate**

- Sensirion SHT4x datasheet. <https://sensirion.com/resource/datasheet/sht4x>
- Infineon IM72D128. <https://www.infineon.com/part/IM72D128>
- TDK ICS-43434 status. <https://www.invensense.tdk.com/en-us/products/microphone/ics-43434>
- TI BQ25185. <https://www.ti.com/product/bq25185>
- Zemic L6G spec sheet. <https://cdn.shopify.com/s/files/1/0489/6990/8374/files/L6G_Spec_sheet.pdf>
- Bureau of Meteorology, Sydney Observatory Hill climate statistics. <https://www.bom.gov.au/climate/averages/tables/cw_066062_All.shtml>

**Not verified, and marked as such in the text:** the IM72D128's detailed electrical figures, the
L6G's dimensions and drift figures, the NAU7802 noise estimate, all current-draw figures, the
tilted-panel yield, and same-day LCSC quantities.

