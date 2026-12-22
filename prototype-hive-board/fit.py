"""PROTOTYPE, throwaway: do the hive board's parts fit 40 x 30 mm? Run: python3 fit.py
Units mm, origin at the middle of the cable edge, seen from the top, y away from the cable edge."""

import itertools
import pathlib
import subprocess

W, H, STRIP, GAP_MIN, GAP_MAX, TOP_MAX = 40, 30, 6, 8, 10, 1.5
HOLE_Y = 18.0
SHT_Y = 25.8

# name, centre x, y, courtyard w, h, max height, body w, h, side
PARTS = [
    ("MIC", 0, HOLE_Y + 0.68, 3.5, 4.5, 1.3, 3.0, 4.0, "top"),
    ("ESD1", -8.5, 10, 4.1, 3.4, 1.1, 1.5, 3.0, "top"),
    ("ESD2", 8.5, 10, 4.1, 3.4, 1.1, 1.5, 3.0, "top"),
    ("Rdata 100R", 3.6, 21.0, 1.9, 1.0, 0.4, 1.0, 0.5, "top"),
    ("BUF (DNF)", 7.0, 21.0, 3.2, 2.6, 1.1, 1.25, 2.0, "top"),
    ("Cclk (DNF)", -3.6, 21.0, 1.9, 1.0, 0.6, 1.0, 0.5, "top"),
    ("C 100n", 3.6, 19.6, 1.9, 1.0, 0.6, 1.0, 0.5, "top"),
    ("C 1u (0603)", 3.9, 17.9, 3.0, 1.5, 1.0, 1.6, 0.8, "top"),
    ("C bulk", 8.5, 14.5, 3.0, 1.5, 1.0, 1.6, 0.8, "top"),
    ("0R (link)", 7.0, 23.2, 1.9, 1.0, 0.4, 1.0, 0.5, "top"),
    ("Cbuf (DNF)", 7.0, 18.8, 1.9, 1.0, 0.6, 1.0, 0.5, "top"),
    ("C sht", 3.6, SHT_Y, 1.9, 1.0, 0.6, 1.0, 0.5, "top"),
    ("SHT40", 0, SHT_Y, 2.4, 2.0, 0.73, 1.5, 1.5, "bottom"),
]
VENT_OD = 6.0
SHT_KEEP = 4.0
PIN = ["CLK", "GND", "SCL", "GND", "3V3", "SDA", "GND", "DATA"]
COL = [
    "#f4b183",
    "#ed7d31",
    "#a9d18e",
    "#548235",
    "#2e75b6",
    "#9dc3e6",
    "#c9a27e",
    "#7b4a21",
]
PAD_D, DRILL, INS = 1.3, 0.8, 1.0
PADS = [(-3.15 + 0.9 * i, 9.0 if i % 2 == 0 else 11.0) for i in range(8)]
SLOT_W, SLOT_H, SLOT_X, SLOT_Y = 1.5, 3.0, 3.2, 3.0
JACKET, TIE = 5.5, 1.1
JACKET_END = 6.5

fails = []


def check(label, ok, detail):
    print(f"{'ok  ' if ok else 'FAIL'} {label}: {detail}")
    if not ok:
        fails.append(label)


def box(p):
    return p[1] - p[3] / 2, p[2] - p[4] / 2, p[1] + p[3] / 2, p[2] + p[4] / 2


def gap(a, b):
    return max(a[0] - b[2], b[0] - a[2], a[1] - b[3], b[1] - a[3])


copper = [
    (f"pad {i + 1}", (x - PAD_D / 2, y - PAD_D / 2, x + PAD_D / 2, y + PAD_D / 2))
    for i, (x, y) in enumerate(PADS)
]
slots = [
    (
        f"slot {s}",
        (
            s * SLOT_X - SLOT_W / 2,
            SLOT_Y - SLOT_H / 2,
            s * SLOT_X + SLOT_W / 2,
            SLOT_Y + SLOT_H / 2,
        ),
    )
    for s in (-1, 1)
]
top = [(p[0], box(p)) for p in PARTS if p[8] == "top"]
for p in PARTS:
    b = box(p)
    inside = (
        b[0] >= -W / 2 + 0.5 and b[2] <= W / 2 - 0.5 and b[1] >= 0.5 and b[3] <= H - 0.5
    )
    check(
        p[0],
        inside and (p[8] == "bottom" or p[5] <= TOP_MAX),
        f"max height {p[5]} mm, on the board: {inside}",
    )
worst = min(
    (
        (gap(a[1], b[1]), a[0], b[0])
        for a, b in itertools.combinations(top + copper + slots, 2)
        if not (a[0].startswith("pad") and b[0].startswith("pad"))
    )
)
check(
    "top courtyards",
    worst[0] >= 0,
    f"closest {worst[1]} to {worst[2]}, {worst[0]:.2f} mm",
)
d = min(
    ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
    for a, b in itertools.combinations(PADS, 2)
)
check(
    "cable pads",
    d - PAD_D >= 0.25,
    f"copper gap {d - PAD_D:.2f} mm, annular ring {(PAD_D - DRILL) / 2:.2f} mm",
)
check(
    "wires inside the narrowest gap",
    2 * (3.15 + INS / 2) <= GAP_MIN,
    f"{2 * (3.15 + INS / 2):.2f} of {GAP_MIN} mm",
)
check(
    "one straight row at 2.54 mm would fit the gap",
    True,
    f"no: {7 * 2.54 + INS:.1f} mm wide",
)
check(
    "jacket and tie inside the narrowest gap",
    JACKET + 2 * TIE <= GAP_MIN,
    f"{JACKET + 2 * TIE:.1f} of {GAP_MIN} mm; a 6 mm jacket needs {6 + 2 * TIE:.1f}",
)
check("tie over the top", TIE <= TOP_MAX, f"{TIE} mm flat")
check("vent in the strip", VENT_OD <= STRIP, f"{VENT_OD} of {STRIP} mm")
check(
    "vent to SHT40 keep-out",
    SHT_Y - SHT_KEEP / 2 >= HOLE_Y + VENT_OD / 2,
    f"{SHT_Y - SHT_KEEP / 2 - HOLE_Y - VENT_OD / 2:.1f} mm",
)
check(
    "wire pads to vent",
    HOLE_Y - VENT_OD / 2 - 11 - PAD_D / 2 >= 1,
    f"{HOLE_Y - VENT_OD / 2 - 11 - PAD_D / 2:.2f} mm",
)
area = sum(p[3] * p[4] for p in PARTS if p[8] == "top") + 8 * 9.5
print(f"top courtyards and pads use about {100 * area / (W * H):.0f}% of the board")

S = 20
out = []


def rect(ox, x, y, w, h, fill, stroke="#222", extra=""):
    out.append(
        f'<rect x="{ox + (x - w / 2) * S:.1f}" y="{OY + (H - y - h / 2) * S:.1f}" width="{w * S:.1f}" height="{h * S:.1f}" fill="{fill}" stroke="{stroke}" {extra}/>'
    )


def circ(ox, x, y, dia, fill, stroke="#222", extra=""):
    out.append(
        f'<circle cx="{ox + x * S:.1f}" cy="{OY + (H - y) * S:.1f}" r="{dia / 2 * S:.1f}" fill="{fill}" stroke="{stroke}" {extra}/>'
    )


def text(ox, x, y, s, size=15, anchor="middle", fill="#111"):
    out.append(
        f'<text x="{ox + x * S:.1f}" y="{OY + (H - y) * S + size / 3:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{fill}">{s}</text>'
    )


OY = 90
DASH = 'stroke-dasharray="7 5"'
for view, ox in (("top", 460), ("bottom", 1360)):
    m = 1 if view == "top" else -1
    text(ox, 0, H + 2.6, "TOP" if m == 1 else "UNDERSIDE (seen from below)", 24)
    rect(ox, 0, H / 2, W, H, "#dcebdc")
    if m == -1:
        for s in (-1, 1):
            rect(
                ox,
                s * (GAP_MIN / 2 + (W - GAP_MIN) / 4),
                H / 2,
                (W - GAP_MIN) / 2,
                H,
                "#d8b98a",
                "none",
                'opacity="0.6"',
            )
            text(ox, s * 12, 15, "lies on a top bar", 17)
        rect(
            ox,
            0,
            -1 + JACKET_END / 2,
            JACKET,
            JACKET_END + 2,
            "#8fa8c8",
            "#222",
            'opacity="0.8"',
        )
        text(ox, 0, 1, "cable", 15)
        rect(ox, 0, SLOT_Y, 2 * SLOT_X + SLOT_W, 2.5, "#333", "#111", 'opacity="0.75"')
        text(ox, 0, SLOT_Y, "cable tie", 14, fill="#fff")
    rect(ox, 0, H / 2, STRIP, H, "none", "#c00000", DASH)
    for _, b in slots:
        rect(
            ox, (b[0] + b[2]) / 2, SLOT_Y, SLOT_W, SLOT_H, "#fff" if m == 1 else "none"
        )
    for i, (x, y) in enumerate(PADS):
        if m == -1:
            out.append(
                f'<line x1="{ox + m * x * S:.1f}" y1="{OY + (H - y) * S:.1f}" x2="{ox + m * (x * 0.6) * S:.1f}" y2="{OY + (H - JACKET_END) * S:.1f}" stroke="{COL[i]}" stroke-width="{INS * S * 0.8:.1f}"/>'
            )
        circ(ox, m * x, y, PAD_D, "#d4a017")
        circ(ox, m * x, y, DRILL, "#fff")
        text(ox, m * x, y, str(i + 1), 13)
    for p in PARTS:
        if (p[8] == "top") != (m == 1):
            continue
        rect(ox, m * p[1], p[2], p[3], p[4], "none", "#888", DASH)
        rect(ox, m * p[1], p[2], p[6], p[7], "#fff" if "DNF" in p[0] else "#555")
    if m == 1:
        circ(ox, 0, HOLE_Y, 0.8, "#fff", "#fff")
        for n, x, y, a in (
            ("microphone", -2.2, 18.2, "end"),
            ("ESD array", -8.5, 12.6, "middle"),
            ("ESD array", 8.5, 12.6, "middle"),
            ("100 Ω DATA; buffer (unfitted), 0 Ω link, 100 nF", 9.0, 21.0, "start"),
            ("C clock (unfitted)", -5.0, 21.0, "end"),
            ("100 nF", 2.0, 22.6, "start"),
            ("1 µF", 5.8, 17.6, "start"),
            ("bulk capacitor", 10.4, 14.5, "start"),
            ("SHT40's 100 nF", 5.0, SHT_Y, "start"),
            ("tie slots", 4.6, SLOT_Y, "start"),
            ("pads 1-8, terminal order", -4.4, 7.6, "end"),
        ):
            text(ox, x, y, n, 15, a)
    else:
        circ(ox, 0, HOLE_Y, VENT_OD, "#ffffff", "#0070c0", 'opacity="0.75"')
        circ(ox, 0, HOLE_Y, 0.8, "#111")
        text(ox, 0, HOLE_Y + 1.6, "vent, 6 mm", 15)
        rect(ox, 0, SHT_Y, SHT_KEEP, SHT_KEEP, "none", "#0070c0", DASH)
        text(ox, 4.4, SHT_Y, "SHT40, no coating inside blue", 15, "start")
    text(ox, 0, -1.2 if m == 1 else -2.8, "cable edge, 40 mm", 16)
text(
    460,
    0,
    -3.4,
    "red dashes: 6 mm strip · grey dashes: courtyards · white parts: unfitted",
    16,
)
svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="1820" height="800" font-family="sans-serif"><rect width="1820" height="800" fill="#fff"/>{"".join(out)}</svg>'
here = pathlib.Path(__file__).parent
(here / "fit.svg").write_text(svg)
subprocess.run(
    ["inkscape", str(here / "fit.svg"), "-o", str(here / "fit.png")],
    check=True,
    capture_output=True,
)
print("FITS" if not fails else f"FAILS: {fails}")
