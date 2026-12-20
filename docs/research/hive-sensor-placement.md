# Hive sensor placement

Where the hive board's SHT40 and microphone should sit, how the board gets there, and how it gets
out of the way at an inspection. Research for
[#14](https://github.com/johnf/esphome-beehive/issues/14), December 2026. Nothing here is adopted
until an ADR says so. The evidence, with sources, is in
[hive-sensor-placement-evidence.md](hive-sensor-placement-evidence.md). The models and printable
mock-ups are in [`case/explore/`](../../case/explore/sensor-placement.scad).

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
option has an exploded overview, a section across the frames at the centre of the box, a section
along the cable at the back wall, and the steps of an inspection.

```bash
openscad -D 'option="blade_hole"' -D 'view="inspect1"' -o x.png case/explore/sensor-placement.scad
```

Options are `floor`, `tab`, `blade_slot`, `blade_hole` and `excluder_pod`. Views are `overview`,
`section`, `wall` and `inspect1` to `inspect3`.

### Today: housing on the floor

The board sits loose on the mesh floor, about 200 mm below the top bars, with its cable through a
half hole at the bottom of the box. Nothing to move at an inspection.

![Floor housing, section](../../case/explore/images/floor-section.png)

### A. Brood tab on the top bars

From the [potential future design](../potential-future-design.md#brood-tab): a 45 × 28 × 1 mm
tab across the two centre top bars, sensors under a mesh cap over the gap. A flat cable runs
along a top bar, up the inside of the back wall, over the rim under the excluder and down to a
junction box with the RJ45 jack.

![Tab, overview](../../case/explore/images/tab-overview.png)
![Tab, section](../../case/explore/images/tab-section.png)
![Tab, at the back wall](../../case/explore/images/tab-wall.png)
![Tab, inspection](../../case/explore/images/tab-inspection.png)

- At inspection, take the excluder off, peel the tab off the top bars and hang it on the back by
  its cable. It will be propolised down, and the cable is in the way of the excluder.
- Fits 6.4 mm with about 4 mm to spare, which bees will fill with propolis.
- The cable crosses the joint between the brood box and the excluder, which the hive tool prises
  open at every inspection, and holds a rigid excluder 0.8 mm off the rim.
- Two boards joined by a hand-soldered ribbon under epoxy.

### B. Seam blade

One long, narrow PCB, 1.6 mm thick and 9 mm tall, stands on edge in the gap between the two centre
top bars, its top edge just under the top of the bars. Its outer end rests on the rebate floor and
passes through the back wall. Outside, the board turns down into a 40 × 34 mm head carrying the
RJ45 jack under a printed cover. The SHT40 and microphone are at the tip, at the centre of the box,
under a printed guard with mesh sides. The board is about 325 mm long overall.

Nothing sits above the top bars, so it works with any excluder and any top bee space, and no cable
crosses a joint between boxes. It is one board, with every part placed by the fab.

At an inspection it parks in two clips screwed to the back wall, still plugged in. There are two
ways through the wall.

#### B1. Through a slot, lifted out

A 3 mm saw slot in the outer lip of the back wall, 17 mm deep from the rim. A tongue on the cover
fills the slot above the board, so the rim stays flat.

![Blade through a slot, overview](../../case/explore/images/blade_slot-overview.png)
![Blade, section](../../case/explore/images/blade_slot-section.png)
![Blade through a slot, at the back wall](../../case/explore/images/blade_slot-wall.png)
![Blade through a slot, inspection](../../case/explore/images/blade_slot-inspection.png)

- At inspection, take the excluder off, lift the blade straight up by its head and drop it into
  the clips. Then every frame is free.
- Needs nothing behind the hive, but the excluder has to come off first.

#### B2. Through a hole, pulled out the back (rejected)

A 14 mm hole through the back wall, centred 11.4 mm below the rim on the gap between the two
centre top bars, with a printed grommet. The grommet's opening passes the tip guard and leaves
gaps too narrow for bees while the blade is in.

![Blade through a hole, overview](../../case/explore/images/blade_hole-overview.png)
![Blade through a hole, at the back wall](../../case/explore/images/blade_hole-wall.png)
![Blade through a hole, inspection](../../case/explore/images/blade_hole-inspection.png)

- At inspection, pull the blade straight out the back by its head before opening the hive, and
  drop it into the clips. You never reach into the box for it.
- To put it back, feed it in through the grommet. With the excluder off you can watch the tip
  into the gap; with it on, the gap between the top bars guides it.
- Needs about 330 mm clear behind the hive, and leaves only 4.4 mm of wood above the hole.
- **Rejected** because the pull is blind. The grommet would scrape off and crush any bees on the
  blade, the queen among them, and the tip can catch on burr comb you can't see. Putting it back
  with the excluder on pushes the tip through bees you can't see either. The hive is open at an
  inspection anyway, so not reaching in saves nothing.

Both: the hole or slot is at the centre of the wall. Ten frames pushed together leave a gap there,
but nine spaced evenly put a top bar there, and the blade has to bend about 20 mm sideways to reach
a gap.

### C. Pod under a framed excluder

A 40 × 60 × 7 mm pod hangs under the grid of a wood-framed excluder, bee-space side down, about
1.5 mm above the centre gap. Its cable runs under the grid and out through a hole in the
excluder's rim to a jack box on the rim.

![Excluder pod, overview](../../case/explore/images/excluder_pod-overview.png)
![Excluder pod, section](../../case/explore/images/excluder_pod-section.png)
![Excluder pod, at the back wall](../../case/explore/images/excluder_pod-wall.png)
![Excluder pod, inspection](../../case/explore/images/excluder_pod-inspection.png)

- At inspection it comes off with the excluder, and nothing else moves. But the cable ties the
  excluder to the hive, so it can only be set down within reach of the cable.
- Needs a framed excluder per hive, which is less common in Australia than flat plastic or
  metal-bound wire, and its extra space over the top bars invites burr comb.
- It reads above the top bars rather than in the gap, and bees will propolise the 1.5 mm under it,
  so lifting the excluder pulls on the pod.

## Comparison

| | Today | A. Tab | B1. Blade, slot | B2. Blade, hole (rejected) | C. Excluder pod |
|---|---|---|---|---|---|
| Sensors | Floor | Top of the centre gap | In the centre gap | In the centre gap | 1.5 mm above the gap |
| Change to the box | Half hole | None | 3 mm slot | 14 mm hole | None, but a framed excluder |
| Cable crosses a box joint | No | Yes, at the hive tool's seam | No | No | No |
| At inspection | Nothing | Peel off, hang on the back | Lift out, clip on the back | Pull out the back, clip on | Comes off with the excluder |
| Hands inside the box | No | Yes | Yes | No | No |
| Boards | 1 | 2, hand-assembled | 1 | 1 | 1, plus a cable |

## Mock-ups to print

To try B1 in a real box before designing the board. The dummy blade is 2 mm PLA rather than
1.6 mm FR4, so it is floppier than the real board but the same shape. The model also has B2's
cover and grommet (`cover_hole`, `grommet`), not exported.

![Mock-up parts](../../case/explore/images/mockup-parts.png)

| Part | STL | For | Notes |
|---|---|---|---|
| Blade, tip half | `blade_tip.stl` | B1 | Glue to the head half at the lap with cyanoacrylate |
| Blade, head half | `blade_head.stl` | B1 | 174.5 mm long, so check it on the bed |
| Tip guard | `tip_guard.stl` | B1 | Print with a 4 mm brim. Glue mesh over the windows to see how propolis lands |
| Cover with slot tongue | `cover_slot.stl` | B1 | Drops over the head from above; tape it on |
| Park clip | `park_clip.stl` | B1 | Two, screwed to the back wall about 160 mm apart, 93 mm below the rim |
| Tab | `tab_dummy.stl` | A | 2 mm thick, to check it under your excluder |

They print in PLA with the enclosure's settings in [Building](../building.md#printing). Every part
slices for the A1 mini without warnings, the tip guard with its brim. To re-export:

```bash
cd case/explore
for p in blade_tip blade_head tip_guard cover_slot park_clip tab_dummy; do
  openscad -D "part=\"$p\"" -o stl/$p.stl sensor-placement.scad
done
```

## Recommendation

**B1, the blade through a slot.** It puts the sensors where the evidence says, in the gap over the
brood, where the UrBAN microphone sat. It fits any excluder and bee space, keeps the cable out of
the joint the hive tool prises open, and stays one board built by the fab. At an inspection you
see it before you move it: excluder off, wait for the bees to clear, lift it out by its head and
drop it in the clips on the back wall. Afterwards it drops straight back into the gap.

Before designing the board:

- Print the mock-ups and try B1 in a live hive for a few weeks. Does it lift out cleanly once it
  is propolised, and how much propolis lands on the guard's mesh?
- Measure the top bee space and the gap between top bars in John's boxes, and decide how many
  frames the brood box runs. That sets where the slot goes.
- It changes ADR 0005: the microphone and SHT40 would be protected by a mesh guard on the board,
  not a vented case.
