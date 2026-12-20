# Ways to weigh the hive

Checked on 2026-12-20. Prices are in AUD, including GST, unless stated. Shipping is extra unless the source includes
it, and isn't confirmed for every seller (see the end). AliExpress prices are the "from" price on search results,
usually the cheapest capacity, so treat them as a floor.

## What the scale has to do

- **Show changes, not an exact weight.** Two kilograms of honey should read as roughly two kilograms.
- **Show a swarm within a reading or two.** A primary swarm takes 1.5-3 kg of bees over 10-20 minutes, and absconding
  3-6 kg. A strong colony is 40-60 thousand bees, at about 10,000 to the kilogram. The device reads every 5 minutes.
- **Carry about 135 kg:** a 600 × 600 × 40 mm paver of about 33 kg, and a 10-frame Langstroth with a Flow super at
  60-100 kg.
- **Fit under the paver** with the main box, on three besser blocks (390 × 190 × 190 mm).
- **Need no metalwork.** Timber, printed parts and bought parts only.

## Options compared

The heights are from throwaway models, between the top of the blocks and the underside of the paver.

| Option | New parts | Height | Notes |
|---|---|---|---|
| Four 50 kg half-bridge cells, joined by a junction board | about A$10 (cells already owned) | 51 mm on solid blocks | The cheapest by far. Cheap cells creep and drift with temperature |
| Two single-point cells, one under each side rail | A$95-125 | 102 mm | Widest base side to side. Two cells to line up |
| One single-point cell rated for a 500 × 600 mm platform or larger | A$100-130 | about 180 mm with an L6G | The route beehive projects such as Hiveeyes and HoneyPi take, with a Bosche H30A |
| A 300 kg platform scale with its display removed | A$68-160 | about 95 mm | Made for indoors, no IP rating, internals unconfirmed |
| A genuine Zemic L6G 200 kg C3 from an Australian stockist | A$707 | about 180 mm | The certified reference |

### Four 50 kg half-bridge cells

| Part | Source | Price |
|---|---|---|
| 50 kg half-bridge cell | [Core Electronics](https://core-electronics.com.au/load-sensor-50kg.html) | A$12.05 each |
| 50 kg cells, four | [AliExpress](https://www.aliexpress.com/item/1005013043757497.html) | A$17.59 for four |
| SparkFun Load Sensor Combinator v1.1 | [Core Electronics](https://core-electronics.com.au/sparkfun-load-sensor-combinator-ver-1-1.html) | A$4.75 |
| 4-core shielded cable | [Altronics W3040](https://www.altronics.com.au/product/w3040-4-core-shielded-audio-cable) | A$2.15 a metre |

The [SC902 datasheet](https://akizukidenshi.com/goodsaffix/SC902-50kg%20half%20bridge%20load%20cell.pdf) gives a
temperature effect on zero of 0.3% of full scale per 10 °C, and SparkFun's
[sheet](https://cdn.sparkfun.com/assets/1/9/7/7/b/loadsensor.pdf) for the same kind of cell 1%. On a 50 kg cell that is
0.15-0.5 kg per cell for each 10 °C. Four cells give 200 kg of capacity for about 135 kg of load, and 150% overload
before damage.

### Two cells

| Part | Source | Price each |
|---|---|---|
| Single-point HY-1B C3, 100-300 kg, rated for a 400 × 500 mm platform | [AliExpress](https://www.aliexpress.com/item/1005012648005506.html) | from A$36.19 |
| Shear beam, 200 kg | [AliExpress](https://www.aliexpress.com/item/1005011980745038.html) | from A$24.41 |
| Junction box, 4 inputs | [AliExpress](https://www.aliexpress.com/item/1005011526494104.html) | A$20.51 |

### One single-point cell

| Cell | Source | Price | Platform rating |
|---|---|---|---|
| Bosche H30A-C3-0200, IP65, 1.8 m lead | [bosche.eu](https://www.bosche.eu/en/p/single-point-load-cell-h30a/100-300-10-49) | €56 ex VAT, plus shipping; sold to businesses only | 500 × 600 mm |
| Zemic L6G, 50-600 kg, genuineness not verified | [AliExpress](https://www.aliexpress.com/item/1005005979403765.html) | from A$125.69 | 600 × 600 mm |
| Mavin NA2, 60-500 kg, IP66 | [AliExpress](https://www.aliexpress.com/item/33002594406.html) | from A$35.39 | 350 × 450 to 400 × 500 mm |

A single-point cell reads the same wherever the load sits on its rated platform, so it resists tipping by stiffness.
Timber stops a few millimetres under the paver's corners would catch a hard sideways shove.

### Platform scales

| Scale | Source | Price | Platform |
|---|---|---|---|
| i.Precision TCS-B 300 kg | [eBay AU](https://ebay.com.au/p/5039982235) | A$67.69 | 400 × 500 mm |
| Emajin TCS-B 300 kg | [Myer](https://www.myer.com.au/p/emajin-digital-platform-scale-electronic-scales-300kg-scale-tcs-b-300kg) | A$91.85 | 400 × 500 mm |
| 300 kg × 50 g | [JC Instruments](https://www.jcinstruments.com.au/products/electronic-computing-digital-platform-floor-scales-weighing-300kg-x-50g-lcd) | A$159.99 | 400 × 500 mm |

None says whether it uses one centre cell or four corner cells, and all are rated for -10 to 40 °C indoors.

### Zemic L6G

[Scale Components](https://www.scalecomponents.com.au/zemic-l6g-loadcell) lists the L6G at A$707 (A$643 ex GST) on one
page for every capacity, so the 200 kg price is not confirmed. [Load Cell
Express](https://loadcellexpress.com/shop/single-points-load-cells/l6g-zemic/l6g-c3-200-3b6-zemic/) has the 200 kg C3 at
US$287 plus shipping. No other Australian stockist was found.

## Reliability reports

HoneyPi users report creep and temperature drift with cheap cells, and four-cell frames jumping when one corner stops
bearing, which one user fixed with a single central H30A. One Bosche user saw about 100 g/°C before compensation.
Nobody gave long-term data on water getting into cells or leads outdoors, so every option needs its leads and joints
kept dry.

## Not confirmed

- Shipping to Australia for Core Electronics, AliExpress and Bosche.
- Bunnings and Kogan prices: their pages refused automated reads.
- Whether TCS-B platform scales use one cell or four.
