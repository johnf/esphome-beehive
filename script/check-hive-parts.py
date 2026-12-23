"""Check the hive parts model against the hive board's KiCad layout, and that nothing overlaps.

Compares the outline, thickness, cable pads and slots, sound hole and tall parts, then has OpenSCAD
intersect the parts with the board, cable and hive, using the outer size of each part in KiCad's 3D
export of the board.
"""

from board_model import ROOT, check, read_board

PCB = ROOT / "kicad" / "hive" / "beehive-hive.kicad_pcb"
MODEL = ROOT / "case" / "hive-parts.scad"


def main():
    board = read_board(PCB)
    footprints = board["footprints"]
    cable = footprints["J1"]["pads"]
    layout = {
        "outline": board["outline"],
        "thickness": board["thickness"],
        "cable pads": [pad["at"] for pad in cable if pad["name"]],
        "tie slots": [pad["at"] + pad["size"] for pad in cable if not pad["name"]],
        "sound hole": [
            pad["at"] for pad in footprints["MK1"]["pads"] if not pad["name"]
        ],
        "ESD arrays": [footprints["U1"]["at"], footprints["U2"]["at"]],
        "microphone": footprints["MK1"]["at"],
        "SHT40": footprints["U4"]["at"],
    }
    parts = check(MODEL, PCB, board, layout)
    print(
        f"The board matches KiCad, and nothing overlaps, including {parts} parts from its 3D export"
    )


if __name__ == "__main__":
    main()
