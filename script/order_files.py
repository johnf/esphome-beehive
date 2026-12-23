"""Make the files JLCPCB needs to build one board, and the notes for its release."""

import argparse
import csv
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent.parent

SETTINGS = {
    "main": {
        "Colour": "green",
        "Assembly": "Economic, top side",
    },
    "hive": {
        "Colour": "any",
        "Assembly": "Standard, both sides, in a panel of at least 70 × 70 mm",
    },
}

POSITION_COLUMNS = {
    "Ref": "Designator",
    "PosX": "Mid X",
    "PosY": "Mid Y",
    "Rot": "Rotation",
    "Side": "Layer",
}


def board_files(board):
    project = ROOT / "kicad" / board / f"beehive-{board}"
    return project.with_suffix(".kicad_sch"), project.with_suffix(".kicad_pcb")


def find_all(pattern, path):
    return re.findall(pattern, path.read_text(encoding="utf-8"))


def printed_revisions(pcb):
    texts = find_all(
        r'\(gr_text "((?:[^"\\]|\\.)*)"[^"]*?\(layer "([^"]+)"',
        pcb,
    )
    return [
        revision
        for text, layer in texts
        if layer in {"F.SilkS", "B.SilkS"}
        for revision in re.findall(r"\bREV (\S+)", text.replace("\\n", "\n"))
    ]


def board_revision(board, schematic, pcb, tag=None):
    """Return the board's revision, or exit if the places that state it disagree."""
    title_block = r'\(rev "([^"]*)"\)'
    found = {
        "schematic": find_all(title_block, schematic),
        "PCB file": find_all(title_block, pcb),
        "text printed on the board": printed_revisions(pcb),
    }
    stated = {revision for revisions in found.values() for revision in revisions}
    if len(stated) != 1 or not all(found.values()):
        places = "\n".join(
            f"  {place}: {', '.join(revisions) or 'none'}"
            for place, revisions in found.items()
        )
        sys.exit(f"The {board} board's revisions don't match:\n{places}")
    revision = stated.pop()
    if not re.fullmatch(r"[1-9]\d*", revision):
        sys.exit(f"The {board} board's revision must be a whole number, not {revision}")
    if tag is not None and tag != f"{board}-rev{revision}":
        sys.exit(f"{tag} doesn't match the {board} board's revision, {revision}")
    return revision


def kicad(*args):
    if subprocess.run(["kicad-cli", *args], check=False).returncode != 0:
        sys.exit(f"kicad-cli {' '.join(args[:3])} failed")


def copper_layers(pcb):
    return find_all(r'\(\d+ "((?:F|B|In\d+)\.Cu)"', pcb)


def export_gerbers(pcb, output):
    layers = [
        *copper_layers(pcb),
        *(f"{side}.{kind}" for kind in ("Paste", "SilkS", "Mask") for side in "FB"),
        "Edge.Cuts",
    ]
    with tempfile.TemporaryDirectory() as directory:
        kicad(
            *("pcb", "export", "gerbers", "--check-zones", "--subtract-soldermask"),
            *("--layers", ",".join(layers), "-o", f"{directory}/", pcb),
        )
        kicad(
            *("pcb", "export", "drill", "--excellon-separate-th"),
            *("-o", f"{directory}/", pcb),
        )
        with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as archive:
            for path in sorted(Path(directory).iterdir()):
                archive.write(path, path.name)


def export_parts_list(schematic, output):
    kicad(
        *("sch", "export", "bom", "--exclude-dnp"),
        *("--fields", "Value,Reference,Footprint,LCSC"),
        *("--labels", "Comment,Designator,Footprint,LCSC Part #"),
        *("--group-by", "LCSC", "--ref-range-delimiter", ""),
        *("-o", output, schematic),
    )
    with output.open(encoding="utf-8", newline="") as file:
        unnumbered = [
            row["Designator"] for row in csv.DictReader(file) if not row["LCSC Part #"]
        ]
    if unnumbered:
        sys.exit(f"These parts have no LCSC number: {', '.join(unnumbered)}")


def export_positions(pcb, output):
    kicad(
        *("pcb", "export", "pos", "--exclude-dnp", "--format", "csv", "--units", "mm"),
        *("-o", output, pcb),
    )
    with output.open(encoding="utf-8", newline="") as file:
        header, *rows = csv.reader(file)
    with output.open("w", encoding="utf-8", newline="") as file:
        csv.writer(file).writerows(
            [[POSITION_COLUMNS.get(column, column) for column in header], *rows]
        )


def release_notes(board, revision, pcb):
    thickness = find_all(r"\(general\s+\(thickness ([\d.]+)\)", pcb)[0]
    holes = find_all(r"\(drill (?:oval )?([\d.]+)", pcb)
    settings = {
        "Layers": len(copper_layers(pcb)),
        "Thickness": f"{float(thickness)} mm",
        "Finish": find_all(r'\(copper_finish "([^"]+)"\)', pcb)[0],
        "Smallest via hole": f"{min(map(float, holes))} mm",
        **SETTINGS[board],
    }
    table = "\n".join(f"| {name} | {value} |" for name, value in settings.items())
    return f"""\
The files to order the {board} board, revision {revision}, from JLCPCB.

While this is marked as a pre-release, nobody has confirmed that a board made from it works.

| Setting | Order with |
|---|---|
{table}

**Before paying, check every part's position and rotation in JLCPCB's preview.** Its library can \
place a part differently from KiCad's. Look at the screw terminals first: their positions here are \
pin 1's, not the middle of the part.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("board", choices=SETTINGS)
    parser.add_argument("output", type=Path, help="directory to write to")
    parser.add_argument("--tag", help="fail unless this tag matches the revision")
    parser.add_argument("--notes", type=Path, help="write the release notes here")
    args = parser.parse_args()

    schematic, pcb = board_files(args.board)
    revision = board_revision(args.board, schematic, pcb, args.tag)

    args.output.mkdir(parents=True, exist_ok=True)
    for old in args.output.glob(f"beehive-{args.board}-rev*"):
        old.unlink()
    name = f"beehive-{args.board}-rev{revision}"
    export_gerbers(pcb, args.output / f"{name}-gerbers.zip")
    export_parts_list(schematic, args.output / f"{name}-bom.csv")
    export_positions(pcb, args.output / f"{name}-positions.csv")
    kicad(
        *("sch", "export", "pdf", "-o", args.output / f"{name}-schematic.pdf"),
        schematic,
    )
    if args.notes:
        args.notes.write_text(
            release_notes(args.board, revision, pcb), encoding="utf-8"
        )


if __name__ == "__main__":
    main()
