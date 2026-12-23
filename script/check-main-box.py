"""Check the main box model against the main board's KiCad layout, and that nothing in the box overlaps.

Compares the outline, thickness, mounting holes, module and terminal pins, then has OpenSCAD
intersect everything in the box, using the outer size of each part in KiCad's 3D export of the board.
"""

import re

from board_model import ROOT, check, read_board

PCB = ROOT / "kicad" / "main" / "beehive-main.kicad_pcb"
MODEL = ROOT / "case" / "beehive-case.scad"


def main():
    board = read_board(PCB)
    footprints = board["footprints"]
    layout = {
        "outline": board["outline"],
        "thickness": board["thickness"],
        "holes": [
            pad["at"]
            for reference, footprint in footprints.items()
            if re.fullmatch(r"H\d+", reference)
            for pad in footprint["pads"]
        ],
        "module": footprints["U7"]["at"],
    }
    for reference in ("J1", "J2", "J3", "J4", "J5"):
        layout[reference] = [pad["at"] for pad in footprints[reference]["pads"]]
    parts = check(MODEL, PCB, board, layout)
    print(
        f"The board matches KiCad, and nothing overlaps, including {parts} parts from its 3D export"
    )


if __name__ == "__main__":
    main()
