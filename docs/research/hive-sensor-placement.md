# Hive sensor placement

Where the hive board's SHT40 and microphone should sit, how the board gets there, and how it gets
out of the way at an inspection. Research for
[#14](https://github.com/johnf/esphome-beehive/issues/14), December 2026. Nothing here is adopted
until an ADR says so. The evidence, with sources, is in
[hive-sensor-placement-evidence.md](hive-sensor-placement-evidence.md). The model is in
[`case/explore/`](../../case/explore/sensor-placement.scad).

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

### A. Brood tab on the top bars (rejected)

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
- **Rejected** because its ribbon crosses the joint the hive tool prises open.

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

### C. Pod under a framed excluder (rejected)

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
- **Rejected** because it needs a framed excluder on every hive.

### D. Flat board under a cap, with a cable

A 40 × 30 mm board of 1.0 mm FR4 lies flat across the two centre top bars at the centre of the
box, under a printed cap with a 1 mm top. Only the sensors need to be over the gap, so the board
rests on the bars and nothing hangs into the gap but the SHT40 and the cable.

- **Top side:** parts at most 1.5 mm tall and no connectors: the microphone, two SRV05-4 ESD
  arrays and passives. The IM73D122 is 1.2 mm tall and the ICS-43434 1.0 mm, so either fits.
- **Underside:** only the SHT40, inside a 6 mm strip down the middle that sits over the gap. Mesh
  across the strip keeps bees off it.
- **Microphone:** on top, listening through a sound hole in the board inside that strip.
- **Height:** 1.0 mm board, 1.5 mm of parts and the 1 mm cap make 3.5 mm above the top bars,
  which leaves about 2.9 mm under a flat excluder in a 6.4 mm top bee space.

Cat5e is soldered to pads at the board's back edge and potted, with no RJ45 jack at the hive end.
It drops into the gap between the two top bars and lies there, just below their tops, to the back
wall, held up halfway by a ring clip on a strip across the bars. It leaves through a U notch cut
down from the rim, 7 mm wide and 14 mm deep, under a printed keeper that drops in on top of it so
the rim stays flat. A printed blank fills the notch when there is no cable. Outside, the cable runs
to the main box with an RJ45 plug crimped on, as the hive cable does today.

![Flat board, overview](../../case/explore/images/carrier-overview.png)
![Flat board, section](../../case/explore/images/carrier-section.png)
![Flat board, at the back wall](../../case/explore/images/carrier-wall.png)
![Flat board, inspection](../../case/explore/images/carrier-inspection.png)

- At inspection, take the excluder off and lift out the keeper. Then lift the board and cable out
  of the gap and the notch together and hang them over the back wall. You see everything you move.
- Nothing sits in the gap but the SHT40, the potted joint and the cable, so the gap only has to
  take the 6 mm cable. Ten frames pushed together leave 8 to 10 mm.
- A small, cheap board with every part placed by the fab, and a broken cap is a reprint.
- One joint inside the hive: the cable soldered to the board, which needs potting against moisture
  and propolis.
- The cap leaves little room under the excluder, so bees will propolise it to the excluder and the
  top bars, as they would anything there. If a box has less top bee space, the board can sit in
  shallow rebates cut into the two top bars, at the cost of tying it to those frames.
- The cable lies in the open gap, so bees will propolise it to the top bars and may build comb
  along it.

## Comparison

| | Today | A. Tab | B1. Blade, slot | B2. Blade, hole | C. Excluder pod | D. Flat board and cable |
|---|---|---|---|---|---|---|
| Status | Current | Rejected | Rejected | Rejected | Rejected | Recommended |
| Sensors | Floor | Top of the centre gap | In the centre gap | In the centre gap | 1.5 mm above the gap | Top of the centre gap |
| Change to the box | Half hole | None | 3 mm slot | 14 mm hole | None, but a framed excluder | 7 mm U notch |
| Cable crosses a box joint | No | Yes, at the hive tool's seam | No | No | No | No |
| At inspection | Nothing | Peel off, hang on the back | Lift out, clip on the back | Pull out the back, clip on | Comes off with the excluder | Lift out, hang on the back |
| Board | Today's | 2, hand-assembled | One, 325 mm long | One, 325 mm long | 1, plus a cable | 40 × 30 mm, plus a cable |

The rejected options are still in the model so their renders can be remade. The model is for
comparing options, not printing: the cap, keeper, blank and cable clip are designed in the
enclosure model.

## Recommendation

**D, the flat board under a cap, with a cable.** It puts the sensors at the top of the centre gap
over the brood, where the evidence says and where the UrBAN microphone sat. At an inspection you
lift it out, with its cable, where you can see it, and hang it on the back. The board is small and
cheap, a broken cap is a reprint, and the cable drops into a notch rather than being threaded
through a hole, so it never crosses the joint the hive tool prises open.

It goes ahead without a trial in a hive. The fit rests on standard Australian dimensions (ten
frames pushed together, 35 mm Hoffman spacing, 25 to 27 mm top bars), which John's brood boxes
match. It changes ADR 0005, with mesh on the cap instead of a vented case, and ADR 0004, with the
hive board's RJ45 jack replaced by a cable soldered to the board.
