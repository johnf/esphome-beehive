# Ordering the boards

JLCPCB makes and assembles both boards. Each is its own order, but put both in the cart and pay
together, so you pay for shipping once. Nobody has built these boards yet, so expect a second revision.

## 1. Get the files

Once a revision is published, take its files from the
[releases](https://github.com/johnf/esphome-beehive/releases). The release's notes list the settings
to order with.

Before that, make them from an up-to-date `main`, which needs Python and KiCad 10:

```bash
for b in main hive; do
  python3 script/order_files.py $b order-files/$b --notes order-files/$b-notes.md
done
```

## 2. Get a quote

Do this for each board. Always start a new quote: an old one keeps its settings when you upload new
files.

1. Upload the `gerbers.zip` file at [jlcpcb.com](https://jlcpcb.com). Check that JLCPCB reads the
   size as 92 × 65 mm for the main board, or 40 × 30 mm for the hive board.
2. Choose the settings in the notes. Leave everything else as JLCPCB has it, including conformal
   coating, which would ruin the hive board's sensors if JLCPCB applied it.
3. Turn on assembly. The smallest order is 5 boards with 2 assembled, which suits an untested design.
4. Upload the `bom.csv` and `positions.csv` files.
5. Check that every part is in stock, and tick them all. JLCPCB warns that the microphone (MK1) is
   difficult to process. Tick it anyway: JLCPCB reviews it after you order, and may charge extra.

On 27 December 2026 this came to A$287 for the main board and A$78 for the hive board, before
shipping. Removing the main board's rails is quoted separately, at about A$4.

## 3. Check the placement preview

JLCPCB's part library can differ from KiCad's, so check that every part sits on its pads, with pin 1
in the corner given here. That is seen from above, with the main board's antenna, or the hive board's
humidity sensor, at the top.

**Main board**

| Pin 1 | Parts |
|---|---|
| Top left | U2, U5, U6, U7, U9, U14, Q4 |
| Bottom left | U4, U8, U11, U12, U13 |
| Top right | U10, Q3 |
| Bottom right | U1, U3, Q1, Q2 |
| Left | J1, J4, J5, D2 (its cathode, the banded end) |
| Top | J2, J3 |

The USB socket (J6) opens to the left. D1 works either way round.

**Hive board**

| Pin 1 | Parts |
|---|---|
| Top left | U2 |
| Top right | U1, MK1 |
| Bottom left | U4 |

If a part is turned or shifted, don't move it in the preview. Correct it in the script's
[`LIBRARY_DIFFERENCES`](development.md#order-files), make the files again and start a new quote, so
the next order is right too.

## 4. Publish the revision

Only the project's maintainer does this, and only after the preview passes, because a published
revision never changes. Each board has its own revisions, named after the "REV" text printed on it:

```bash
git fetch
git tag main-rev1 origin/main  # or hive-rev1
git push origin main-rev1
```

CI checks the board and publishes its order files as a pre-release. It refuses if ERC or DRC fails,
the commit isn't on `main`, the revision is already published, or the tag doesn't match the revision
in the schematic, in the PCB file and in the printed text. Clear the pre-release mark by hand once a
board made from the files works.

Before changing a published board, even one that was never ordered, raise the revision in all three
places.

## 5. Pay, then check the production files

Compare the shipping options before paying, as JLCPCB picks an express courier first.

JLCPCB then sends its production files and parts placement to confirm. Before you approve them:

- **Main board:** the edge rails run along the top and bottom edges only, and will be removed before
  delivery.
- **Both boards:** any tooling holes JLCPCB added are in the rails, or miss all copper and parts.
- **Both boards:** every part is still placed as in the preview.
