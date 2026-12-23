"""Check the main box model against the main board's KiCad layout, and that nothing in the box overlaps.

Compares the outline, thickness, mounting holes, module and terminal pins, then has OpenSCAD
intersect everything in the box, using the outer size of each part in KiCad's 3D export of the board.
"""

import json
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent.parent
PCB = ROOT / "kicad" / "main" / "beehive-main.kicad_pcb"
MODEL = ROOT / "case" / "beehive-case.scad"
TOLERANCE = 0.05


def parse(text):
    stack = [[]]
    for token in re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', text):
        if token == "(":
            stack.append([])
        elif token == ")":
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(token.strip('"'))
    return stack[0][0]


def children(node, name):
    return [c for c in node if isinstance(c, list) and c[0] == name]


def numbers(node, name):
    return [float(v) for v in children(node, name)[0][1:]]


def read_layout():
    pcb = parse(PCB.read_text(encoding="utf-8"))
    edges = [
        numbers(line, end)
        for line in children(pcb, "gr_line")
        if children(line, "layer")[0][1] == "Edge.Cuts"
        for end in ("start", "end")
    ]
    left, right = min(x for x, _ in edges), max(x for x, _ in edges)
    top, bottom = min(y for _, y in edges), max(y for _, y in edges)
    layout = {
        "outline": [right - left, bottom - top],
        "thickness": numbers(children(pcb, "general")[0], "thickness")[0],
        "holes": [],
    }
    for footprint in children(pcb, "footprint"):
        reference = next(
            p[2] for p in children(footprint, "property") if p[1] == "Reference"
        )
        x, y, *rotation = numbers(footprint, "at")
        angle = math.radians(rotation[0] if rotation else 0)
        pads = []
        for pad in children(footprint, "pad"):
            dx, dy = numbers(pad, "at")[:2]
            pads.append(
                [
                    x + dx * math.cos(angle) + dy * math.sin(angle) - left,
                    bottom - (y - dx * math.sin(angle) + dy * math.cos(angle)),
                ]
            )
        if re.fullmatch(r"H\d+", reference):
            layout["holes"] += pads
        elif reference == "U7":
            layout["module"] = [x - left, bottom - y]
        elif re.fullmatch(r"J[1-5]", reference):
            layout[reference] = pads
    return layout, (left, bottom)


def flatten(value):
    return (
        [n for v in value for n in flatten(v)]
        if isinstance(value, list)
        else [round(value, 3)]
    )


def matches(name, model, layout):
    if name == "holes":
        model, layout = sorted(model), sorted(layout)
    model, layout = flatten(model), flatten(layout)
    return len(model) == len(layout) and all(
        abs(a - b) <= TOLERANCE for a, b in zip(model, layout, strict=True)
    )


def read_parts(stl):
    """Bounding box of every separate solid in the export, apart from the bare board."""
    vertices = [
        tuple(round(float(v), 3) for v in line.split()[1:])
        for line in stl.read_text(encoding="utf-8").splitlines()
        if line.lstrip().startswith("vertex")
    ]
    parent = {v: v for v in vertices}

    def find(v):
        while parent[v] != v:
            parent[v] = parent[parent[v]]
            v = parent[v]
        return v

    for a, b, c in zip(*[iter(vertices)] * 3, strict=True):
        parent[find(b)] = find(a)
        parent[find(c)] = find(a)
    solids = {}
    for v in parent:
        solids.setdefault(find(v), []).append(v)
    boxes = [
        [[f(axis) for axis in zip(*s, strict=True)] for f in (min, max)]
        for s in solids.values()
    ]
    return [b for b in boxes if b[1][0] - b[0][0] < 90]


def openscad(output, *defines):
    args = [arg for define in defines for arg in ("-D", define)]
    return subprocess.run(
        ["openscad", *args, "-o", output, MODEL],
        capture_output=True,
        text=True,
        check=False,
    ).stderr


def main():
    layout, (left, bottom) = read_layout()
    with tempfile.TemporaryDirectory() as folder:
        stl = Path(folder) / "board.stl"
        subprocess.run(
            ["kicad-cli", "pcb", "export", "stl", "--subst-models"]
            + ["--user-origin", f"{left}x{bottom}mm", "-o", stl, PCB],
            capture_output=True,
            check=True,
        )
        parts = read_parts(stl)
        overlaps = Path(folder) / "overlaps.stl"
        log = openscad(overlaps, 'part="fit"', f"kicad_parts={json.dumps(parts)}")

    failures = [line for line in log.splitlines() if re.match(r"WARNING|ERROR", line)]
    found = re.search(r"^ECHO: kicad = (.*)$", log, re.MULTILINE)
    if not found:
        sys.exit("\n".join(failures) or "OpenSCAD didn't run the check")
    model = dict(json.loads(found[1]))
    failures += [
        f"{name}: {flatten(model.get(name, []))} in the model, {flatten(layout.get(name, []))} in KiCad"
        for name in sorted(model.keys() | layout.keys())
        if name not in model
        or name not in layout
        or not matches(name, model[name], layout[name])
    ]
    if "Current top level object is empty" not in log:
        failures.append("Parts overlap: export part fit from the model to see where")
    if failures:
        sys.exit("\n".join(failures))
    print(
        f"The board matches KiCad, and nothing overlaps, including {len(parts)} parts from its 3D export"
    )


if __name__ == "__main__":
    main()
