"""Compares an OpenSCAD model with a KiCad board layout, for the check-*.py scripts.

The model's `fit` part echoes its own idea of the layout as `kicad`, and renders only what overlaps.
"""

import json
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent.parent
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


def read_board(pcb_file):
    """Outline, thickness and footprints, measured from the board's bottom left corner."""
    pcb = parse(pcb_file.read_text(encoding="utf-8"))
    cuts = [
        item
        for item in pcb
        if isinstance(item, list)
        and item[0].startswith("gr_")
        and children(item, "layer")
        and children(item, "layer")[0][1] == "Edge.Cuts"
    ]
    if len(cuts) != 4 or any(cut[0] != "gr_line" for cut in cuts):
        sys.exit(f"{pcb_file.name}'s outline isn't the plain rectangle the models use")
    edges = [numbers(cut, end) for cut in cuts for end in ("start", "end")]
    left, right = min(x for x, _ in edges), max(x for x, _ in edges)
    top, bottom = min(y for _, y in edges), max(y for _, y in edges)
    footprints = {}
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
                {
                    "name": pad[1],
                    "at": [
                        x + dx * math.cos(angle) + dy * math.sin(angle) - left,
                        bottom - (y - dx * math.sin(angle) + dy * math.cos(angle)),
                    ],
                    "size": numbers(pad, "size"),
                }
            )
        footprints[reference] = {"at": [x - left, bottom - y], "pads": pads}
    return {
        "outline": [right - left, bottom - top],
        "thickness": numbers(children(pcb, "general")[0], "thickness")[0],
        "footprints": footprints,
        "origin": (left, bottom),
    }


def flatten(value):
    return (
        [n for v in value for n in flatten(v)]
        if isinstance(value, list)
        else [round(value, 3)]
    )


def matches(name, model, layout):
    if name == "holes" and len(model) == len(layout):
        layout = [min(layout, key=lambda hole: math.dist(hole, m)) for m in model]
    model, layout = flatten(model), flatten(layout)
    return len(model) == len(layout) and all(
        abs(a - b) <= TOLERANCE for a, b in zip(model, layout, strict=True)
    )


def read_parts(stl, board_width):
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
    return [b for b in boxes if b[1][0] - b[0][0] < 0.95 * board_width]


def openscad(model, output, *defines):
    args = [arg for define in defines for arg in ("-D", define)]
    return subprocess.run(
        ["openscad", *args, "-o", output, model],
        capture_output=True,
        text=True,
        check=False,
    )


def export_board(pcb_file, stl, origin):
    export = subprocess.run(
        ["kicad-cli", "pcb", "export", "stl", "--subst-models"]
        + ["--user-origin", f"{origin[0]}x{origin[1]}mm", "-o", stl, pcb_file],
        capture_output=True,
        text=True,
        check=False,
    )
    output = export.stdout + export.stderr
    if export.returncode or "Could not add 3D model" in output:
        sys.exit(f"KiCad couldn't export every part's 3D model:\n{output}")


def check(model_file, pcb_file, board, layout):
    """Exit with what's wrong, or say that nothing is."""
    with tempfile.TemporaryDirectory() as folder:
        stl = Path(folder) / "board.stl"
        export_board(pcb_file, stl, board["origin"])
        parts = read_parts(stl, board["outline"][0])
        overlaps = Path(folder) / "overlaps.stl"
        run = openscad(
            model_file, overlaps, 'part="fit"', f"kicad_parts={json.dumps(parts)}"
        )

    log = run.stderr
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
        failures.append(
            f"OpenSCAD failed:\n{log}"
            if run.returncode
            else "Parts overlap: export part fit from the model to see where"
        )
    if failures:
        sys.exit("\n".join(failures))
    print(
        f"The board matches KiCad, and nothing overlaps, including {len(parts)} parts from its 3D export"
    )
