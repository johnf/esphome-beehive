# Hive sensor placement

Where the hive board's SHT40 and microphone should sit, and how the board gets there and survives
inspections. Research only: nothing here is adopted until an ADR says so. The evidence, with
sources, is in [hive-sensor-placement-evidence.md](hive-sensor-placement-evidence.md). The models
are in [`case/explore/sensor-placement.scad`](../../case/explore/sensor-placement.scad).

## Where the sensors should be

On the centre of the brood box, at the top bars over the central frames, under the queen
excluder.

- **Temperature.** In the only study that compared positions (Cook et al. 2022, 42 hives in
  Queensland), only the two sensors over the centre of the top bars tracked colony strength. The
  ones towards the wall did not. No study supports the floor.
- **Sound.** The modulation method `bee_audio` follows was built on UrBAN recordings made "atop the
  central frame of the bottom brood box". Fixed bands and thresholds may not carry over to another
  position.
- **Propolis.** Exposed openings are sealed within weeks. The microphone port and the SHT40 need
  mesh or a membrane wherever they go.

The hard part is mechanical. Australian boxes have top bee space, so a flat excluder leaves about
6.4 mm (5 to 9 mm across makers) above the top bars. With ten frames pushed together, the gap
between top bars is 8 to 10 mm. The hive board today is 39 × 36 mm with a 13 mm RJ45 jack, so it
fits neither.

## The models

An Australian 10-frame full-depth box: 22 mm walls, 362 × 465 mm inside, 243 mm deep, 6.4 mm top
bee space, 482 × 25 × 16 mm top bars on 35 mm Hoffman spacing, and a 2 mm flat excluder. Each
option has an exploded overview, a section across the frames at the centre of the box, and a
section along the cable at the back wall.

```bash
openscad -D 'option="blade"' -D 'view="section"' -o blade-section.png case/explore/sensor-placement.scad
```

### Today: housing on the floor

The board sits loose on the mesh floor, about 200 mm below the top bars.

![Floor housing, section](../../case/explore/images/floor-section.png)

### A. Brood tab on the top bars

From the [potential future design](../potential-future-design.md#brood-tab): a 45 × 28 × 1 mm
tab across the two centre top bars, sensors under a mesh cap over the gap. A flat cable runs
along a top bar, up the inside of the back wall, over the rim under the excluder and down to a
junction board with the RJ45 jack.

![Tab, overview](../../case/explore/images/tab-overview.png)
![Tab, section](../../case/explore/images/tab-section.png)
![Tab, at the back wall](../../case/explore/images/tab-wall.png)

- Fits 6.4 mm with about 4 mm to spare, which bees will fill with propolis.
- The cable crosses the joint between the brood box and the excluder, which the hive tool prises
  open at every inspection, and holds a rigid excluder 0.8 mm off the rim.
- Two boards joined by a hand-soldered ribbon under epoxy.

### B. Seam blade through a slot in the back wall

One long, narrow PCB stands on edge in the gap between the two centre top bars, its top edge just
under the top of the bars. Its outer end rests on the rebate floor and passes through a 3 mm saw
slot in the outer lip of the back wall. Outside, the board turns down into a head that hooks over
the wall and carries the RJ45 jack under a printed cover. The SHT40 and microphone are at the tip,
at the centre of the box, in a printed guard with mesh sides. A printed plug fills the slot above
the board so the rim stays flat.

![Blade, overview](../../case/explore/images/blade-overview.png)
![Blade, section](../../case/explore/images/blade-section.png)
![Blade, at the back wall](../../case/explore/images/blade-wall.png)

- Nothing sits above the top bars, so it works with any excluder and any top bee space.
- No cable crosses a joint between boxes. The patch lead plugs in outside.
- One board, all parts placed by the fab. About 280 mm long and 9 mm tall, with a 36 × 70 mm head.
- At inspection, lift the blade out by its head, as you would a frame, and lay it over the back.
  Then the frames are free. It does not pin the frames, which a probe through a hole would.
- Every brood box needs a slot: two saw cuts and a chisel, about 3 × 17 mm.
- The slot is at the centre of the wall. Ten frames pushed together leave a gap there, but nine
  spaced evenly put a top bar there, and the blade has to bend about 20 mm sideways to reach a
  gap.

### C. Pod under a framed excluder

A 40 × 60 × 7 mm pod hangs under the grid of a wood-framed excluder, bee-space side down, about
1.5 mm above the centre gap. Its cable runs under the grid and out through a hole in the
excluder's rim to a jack box on the rim.

![Excluder pod, overview](../../case/explore/images/excluder_pod-overview.png)
![Excluder pod, section](../../case/explore/images/excluder_pod-section.png)
![Excluder pod, at the back wall](../../case/explore/images/excluder_pod-wall.png)

- No change to the brood box, and nothing to handle at inspection: it comes off with the
  excluder.
- Needs a framed excluder per hive, which is less common in Australia than flat plastic or
  metal-bound wire, and its extra space over the top bars invites burr comb.
- It reads above the top bars rather than in the gap, and bees will propolise the 1.5 mm under it,
  so lifting the excluder pulls on the pod.

## Comparison

| | Today | A. Tab | B. Blade | C. Excluder pod |
|---|---|---|---|---|
| Sensors | Floor | Top of the centre gap | In the centre gap | 1.5 mm above the gap |
| Needs | Nothing | 5 mm or more of top bee space | A slot in each brood box | A framed excluder per hive |
| Cable crosses a box joint | No | Yes, at the hive tool's seam | No | No |
| At inspection | Nothing | Lift the tab off | Lift the blade out | Nothing |
| Boards | 1 | 2, hand-assembled | 1 | 1, plus a cable |

## Recommendation

**B, the seam blade.** It puts the sensors where the evidence says, closer to the brood than a
tab, in the same place as the UrBAN microphone. It fits every excluder and bee space, keeps the
cable out of the joint the hive tool prises open, and stays one board built by the fab. The cost
is a saw slot in each brood box and one more thing to lift at an inspection.

Before building it:

- Measure the top bee space and the gap between top bars in John's boxes, and decide how many
  frames the brood box runs. That sets the slot position.
- Prove the blade with a printed dummy in a live hive for a few weeks: does it lift out cleanly,
  and how much propolis lands on the guard?
- It changes ADR 0005: the microphone and SHT40 would be protected by a mesh guard on the board,
  not a vented case.
