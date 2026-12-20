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
openscad -D 'option="carrier"' -D 'view="inspect2"' -o x.png case/explore/sensor-placement.scad
```

Options are `floor`, `tab`, `blade_slot`, `blade_hole`, `excluder_pod` and `carrier`. Views are `overview`,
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

### B. Seam blade (rejected)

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
- **Rejected** for D. A 325 mm board costs several times a small one, a 9 mm strip can crack if
  it is twisted or stepped on, and it is an awkward thing to lift out and park.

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

### D. Printed carrier with a cable

A printed carrier rests across the two centre top bars at the centre of the box. A 45 × 40 × 1.2 mm
flange sits on the bars, and a boat 7.6 mm wide and 12 mm deep hangs from it into the gap. A small
board, 5 × 30 mm, slides into the boat on two rails, with the SHT40 and microphone looking down
through the open bottom under glued mesh.

Cat5e is soldered to the board and potted in the back of the boat. It lies in the gap between the
two top bars, just below their tops, to the back wall, held up halfway by a ring clip on a strip
across the bars. It leaves through a U notch cut down from the rim, 7 mm wide and 14 mm deep, under
a printed keeper that drops in on top of it so the rim stays flat. A printed blank fills the notch
when there is no cable. Outside, the cable runs to the main box with an RJ45 plug crimped on, as
the hive cable does today.

![Carrier, overview](../../case/explore/images/carrier-overview.png)
![Carrier, section](../../case/explore/images/carrier-section.png)
![Carrier, at the back wall](../../case/explore/images/carrier-wall.png)
![Carrier, inspection](../../case/explore/images/carrier-inspection.png)

- At inspection, take the excluder off and lift out the keeper. Then lift the carrier and cable out
  of the gap and the notch together and hang them over the back wall. You see everything you move.
- Only the 1.2 mm flange and the clip's strip sit above the top bars, well within the top bee
  space. If a box has less, the flange can sit in shallow rebates cut into the two top bars, at the
  cost of tying the carrier to those frames.
- A small, cheap board, and a broken carrier is a reprint.
- One joint inside the hive: the cable soldered to the board, which needs potting against moisture
  and propolis.
- The boat is 7.6 mm wide, so it needs a gap of at least 8 mm. Cat5e is about 6 mm; a slim patch
  lead would leave more room.
- The cable lies in the open gap, so bees will propolise it to the top bars and may build comb
  along it.
- A 5 mm board is tight for the microphone, the SHT40 and two ESD arrays.

## Comparison

| | Today | A. Tab | B1. Blade, slot | B2. Blade, hole | C. Excluder pod | D. Carrier and cable |
|---|---|---|---|---|---|---|
| Status | Current | Not chosen | Rejected | Rejected | Not chosen | Recommended |
| Sensors | Floor | Top of the centre gap | In the centre gap | In the centre gap | 1.5 mm above the gap | In the centre gap |
| Change to the box | Half hole | None | 3 mm slot | 14 mm hole | None, but a framed excluder | 7 mm U notch |
| Cable crosses a box joint | No | Yes, at the hive tool's seam | No | No | No | No |
| At inspection | Nothing | Peel off, hang on the back | Lift out, clip on the back | Pull out the back, clip on | Comes off with the excluder | Lift out, hang on the back |
| Board | Today's | 2, hand-assembled | One, 325 mm long | One, 325 mm long | 1, plus a cable | Small, plus a cable |

## Mock-ups to print

To try D in a real box before designing the board. Cut the notch 7 mm wide and 14 mm deep from the
rim of the back wall, centred on the gap between the two middle top bars.

![Mock-up parts](../../case/explore/images/mockup-parts.png)

| Part | STL | Notes |
|---|---|---|
| Carrier | `carrier.stl` | Glue mesh across the open bottom of the boat |
| Board | `board_dummy.stl` | Stands in for the 5 × 30 mm board; slides in from the back of the boat |
| Cable clip | `cable_bridge.stl` | Thread onto the cable before crimping the plug; sits across the top bars halfway to the wall |
| Notch keeper | `notch_keeper.stl` | Drops into the notch over the cable |
| Notch blank | `notch_blank.stl` | Fills the notch when there is no cable |

They print in PLA with the enclosure's settings in [Building](../building.md#printing), and every
part slices for the A1 mini without warnings. The rejected options' parts are still in the model
(`tab_dummy`, `blade_tip`, `blade_head`, `tip_guard`, `cover_slot`, `cover_hole`, `grommet`,
`park_clip`) but not exported. To re-export:

```bash
cd case/explore
for p in carrier board_dummy cable_bridge notch_keeper notch_blank; do
  openscad -D "part=\"$p\"" -o stl/$p.stl sensor-placement.scad
done
```

## Recommendation

**D, the printed carrier with a cable.** It puts the sensors in the centre gap over the brood,
where the evidence says and where the UrBAN microphone sat. At an inspection you lift it out, with
its cable, where you can see it, and hang it on the back. The board is small and cheap, a broken
carrier is a reprint, and the cable drops into a notch rather than being threaded through a hole,
so it never crosses the joint the hive tool prises open.

Before designing the board:

- Print the mock-ups and try them in a live hive for a few weeks. Does the cable stay up in the
  gap, do bees build comb along it, and how much propolis lands on the mesh?
- Check that the microphone, the SHT40 and the ESD protection fit on a 5 mm board, or widen the
  boat if the gaps in John's boxes allow.
- It changes ADR 0005: mesh on the carrier would protect the sensors instead of a vented case, and
  the RJ45 jack moves off the hive board to a plug on the end of the cable.
