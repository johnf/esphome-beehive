# Main box temperature

How hot the main box and its battery get through a Sydney summer, by siting and colour. [ADR 0003](../adr/0003-power-architecture.md)
uses these figures to choose the battery chemistry and the box's siting.

These temperatures are estimates, not measurements. They assume 43 °C air in
the shade, the high end of a western Sydney heatwave (Penrith reached 48.9 °C
in January 2020), the PLA main box (0.054 m² of surface), and 10 W/m²K of
combined convection and radiation, which is still air; a breeze lowers every
figure. Under the paver, its underside reaches about 55 °C in full sun and
radiates onto the lid at about 6 W/m²K. The charger's heat (ADR 0003's Consequences)
raises the box by under 1 °C.

| Siting | Sun on the box | Dark box | Light box |
| --- | --- | --- | --- |
| Under the load cell paver | none; the paver above is hot | about 45 °C | about 45 °C |
| Shade under the hive | none | about 44 °C | about 44 °C |
| Under the hive, low sun on a long wall | 700 W/m² on 0.007 m² | about 53 °C | about 47 °C |
| In the open at noon | 1000 W/m² on the lid | over 70 °C | about 55 °C |

Absorptance is taken as 0.9 for a dark box and 0.3 for a light one. The cell
lags the air by an hour or so, but a heatwave afternoon lasts longer than that.
In shade the cell sits at about the 45 °C charging limit on the worst days; in
sun it goes past it.
