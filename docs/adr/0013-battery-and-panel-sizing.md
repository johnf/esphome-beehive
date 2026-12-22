# Battery and panel sizing

## Context

The device's use is measured on the stripboard unit, and its harvest on a 1 W panel in late spring
([ADR 0003](0003-power-architecture.md) has both). Winter has to be estimated from those until
there is winter data, and these figures will change when there is.

## Decision

One design for every builder: only the battery's capacity and the panel's area change, never the
charger, its current setting or the voltages. The design is sized for Sydney and similar Australian
climates, not for places with weeks without sun.

- **Target:** run 7 days with no sun, starting full, on an aged battery. An east-coast low brings
  about a week of rain. Anything longer happens once or twice a year, and the battery is charged by
  hand then. On an average winter day, the panel must harvest at least twice the day's use at a
  partly shaded site.
- **Battery:** 2300 mAh LiFePO4 or more; a 26650 battery, typically 3000-3400 mAh, is the common
  size above that. The 180 mAh a day was measured from a 3.7 V lithium-ion battery; through the
  buck-boost, a 3.2 V LiFePO4 battery supplies about 210 mAh a day for the same energy. Only 65% of
  the rating counts as usable, because an aged battery keeps about 80% and the device stops
  reporting at about 15% (ADR 0003). A 3000 mAh battery runs about 9 days with no sun. Generally,
  capacity ≥ days × 210 mAh ÷ 0.65.
- **Panel:** 6 V 3 W for Sydney. It harvests 1.7-2.3 times the day's use on an average winter day, a
  little short of the target at the low end because a LiFePO4 battery needs more mAh for the same
  energy. In full sun it gives about 345 mA, below the charger's 590 mA setting. The battery isn't
  the limit; the panel is.

| Panel | Average winter day | Dull winter day |
|---|---|---|
| 1 W | 120-160 mAh, less than the 210 mAh used | about 25 mAh |
| 2 W | 240-320 mAh, 1.1-1.5× | about 50 mAh |
| 3 W | 360-480 mAh, 1.7-2.3× | about 75 mAh |

With 3 W, a dull winter week costs about 135 mAh a day net, 945 mAh over the week. A week with no
sun at all costs 1470 mAh, which is all of a 2300 mAh battery's usable 65%.

These are estimates, until there is winter data. They assume:

- **Late-spring harvest:** 600-800 mAh a day gross on the 1 W panel, measured when the battery had
  room to charge (20 November: 76.7% to 99.7% in one day; 18-21 October: about 4% to 99.5% in three
  days).
- **Winter sun:** Sydney's mean daily exposure in June is about 0.4 of October
  and November's ([BOM, Observatory Hill](https://www.bom.gov.au/climate/averages/tables/cw_066062_All.shtml)).
- **Dull days:** in dull summer weeks the battery lost 2.5-3.5% a day net, so a dull summer day
  harvests about two thirds of the day's use, about 120 mAh. A dull winter day harvests 0.4 of that.
- **Siting:** a typical hive site gets half the measured sun, from shade and a
  panel that isn't aimed. This applies to average and dull days alike.
- **Scaling:** a 3 W panel gives three times the 1 W panel's current through
  a linear charger, as the 1 W panel did through the CN3065.
- **Use:** the PCB build uses what the stripboard unit does. Its Wake Charge
  sensor will confirm it. Running the modulation capture less often
  ([#20](https://github.com/johnf/esphome-beehive/issues/20)) would add margin.

Rejected:

- 5 days with no sun: it needs about 1600 mAh, an 18650 LiFePO4 battery, but an east-coast low
  brings about a week of rain.
- 1 W panel: at a partly shaded winter site it harvests less than the device uses, and drains the
  battery over a winter.
- 2 W panel: 1.1-1.5 times the use misses the twice-the-use target, and costs
  only a few dollars less than 3 W.

## Consequences

- The main box must leave room for a cylindrical battery of 2300 mAh or more, so builders can scale
  up without a new case ([#31](https://github.com/johnf/esphome-beehive/issues/31)).
