import csv
from pathlib import Path
import tempfile
import unittest
from unittest import mock
import zipfile

import order_files


class RevisionTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.schematic = Path(directory.name) / "board.kicad_sch"
        self.pcb = Path(directory.name) / "board.kicad_pcb"
        self.write()

    def write(self, schematic="2", pcb="2", printed="REV 2", layer="F.SilkS"):
        self.schematic.write_text(
            f'(title_block (title "Board") (rev "{schematic}"))', encoding="utf-8"
        )
        self.pcb.write_text(
            f'(title_block (title "Board") (rev "{pcb}"))\n'
            '(gr_text "BATTERY" (at 1 2 0) (layer "F.SilkS"))\n'
            f'(gr_text "HIVE BOARD\\n{printed}" (at 1 2 0) (layer "{layer}"))',
            encoding="utf-8",
        )

    def revision(self, tag="main-rev2"):
        return order_files.board_revision("main", self.schematic, self.pcb, tag)

    def assert_refused(self, message, **kwargs):
        with self.assertRaisesRegex(SystemExit, message):
            self.revision(**kwargs)

    def test_matching_revisions(self):
        self.assertEqual(self.revision(), "2")
        self.assertEqual(self.revision(tag=None), "2")

    def test_tag_differs(self):
        self.assert_refused("main-rev3 doesn't match .* revision, 2", tag="main-rev3")

    def test_schematic_differs(self):
        self.write(schematic="1")
        self.assert_refused("schematic: 1")

    def test_pcb_file_differs(self):
        self.write(pcb="1")
        self.assert_refused("PCB file: 1")

    def test_printed_text_differs(self):
        self.write(printed="REV 1")
        self.assert_refused("printed on the board: 1")

    def test_mismatch_without_a_tag(self):
        self.write(printed="REV 1")
        self.assert_refused("printed on the board: 1", tag=None)

    def test_revision_not_printed(self):
        self.write(layer="F.Fab")
        self.assert_refused("printed on the board: none")

    def test_tags_that_are_not_a_revision_of_this_board(self):
        for tag in ("hive-rev2", "main-rev02", "main-rev2-test", "main-rev"):
            with self.subTest(tag):
                self.assert_refused("doesn't match", tag=tag)


class ExportTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.output = Path(directory.name) / "output"

    def test_gerbers_have_every_copper_layer_and_the_holes(self):
        for board, copper in (
            ("main", {"F_Cu.gtl", "In1_Cu.g1", "In2_Cu.g2", "B_Cu.gbl"}),
            ("hive", {"F_Cu.gtl", "B_Cu.gbl"}),
        ):
            with self.subTest(board):
                order_files.export_gerbers(
                    order_files.board_files(board)[1], self.output
                )
                with zipfile.ZipFile(self.output) as archive:
                    names = {
                        name.removeprefix(f"beehive-{board}-")
                        for name in archive.namelist()
                    }
                self.assertEqual({name for name in names if "_Cu." in name}, copper)
                self.assertLessEqual({"Edge_Cuts.gm1", "PTH.drl", "NPTH.drl"}, names)

    def test_positions_use_jlcpcb_columns_and_leave_out_unfitted_parts(self):
        order_files.export_positions(order_files.board_files("hive")[1], self.output)
        with self.output.open(encoding="utf-8", newline="") as file:
            rows = list(csv.DictReader(file))
        self.assertLessEqual(
            {"Designator", "Mid X", "Mid Y", "Rotation", "Layer"}, rows[0].keys()
        )
        designators = {row["Designator"] for row in rows}
        self.assertIn("U4", designators)
        self.assertNotIn("U3", designators)

    def test_positions_match_jlcpcb_library(self):
        order_files.export_positions(order_files.board_files("main")[1], self.output)
        with self.output.open(encoding="utf-8", newline="") as file:
            placed = {
                row["Designator"]: tuple(
                    round(float(row[column]), 2)
                    for column in ("Mid X", "Mid Y", "Rotation")
                )
                for row in csv.DictReader(file)
            }
        for designator, expected in {
            "J1": (115.71, -105.2, 0),
            "J2": (109.9, -93.74, 270),
            "J6": (104.91, -62.9, 270),
            "U5": (118.6, -88.4, 270),
            "U7": (152, -60.52, 0),
            "U8": (169.3, -89, 0),
            "R1": (135.5, -99.4, 0),
        }.items():
            with self.subTest(designator):
                self.assertEqual(placed[designator], expected)

    def test_microphone_matches_jlcpcb_library(self):
        order_files.export_positions(order_files.board_files("hive")[1], self.output)
        with self.output.open(encoding="utf-8", newline="") as file:
            rows = {row["Designator"]: row for row in csv.DictReader(file)}
        microphone = rows["MK1"]
        self.assertAlmostEqual(float(microphone["Mid X"]), 120)
        self.assertAlmostEqual(float(microphone["Mid Y"]), -110.9)
        self.assertAlmostEqual(float(microphone["Rotation"]), 0)

    def test_parts_list_leaves_out_unfitted_parts(self):
        order_files.export_parts_list(order_files.board_files("hive")[0], self.output)
        with self.output.open(encoding="utf-8", newline="") as file:
            designators = {
                designator
                for row in csv.DictReader(file)
                for designator in row["Designator"].split(",")
            }
        self.assertIn("U4", designators)
        self.assertNotIn("U3", designators)

    def test_parts_list_refuses_a_part_without_a_number(self):
        def export(*_):
            self.output.write_text(
                'Designator,LCSC Part #\nC1,C14663\n"R9,R10",\n', encoding="utf-8"
            )

        with (
            mock.patch.object(order_files, "kicad", export),
            self.assertRaisesRegex(SystemExit, "no LCSC number: R9,R10"),
        ):
            order_files.export_parts_list("board.kicad_sch", self.output)


class NotesTest(unittest.TestCase):
    def test_settings_follow_the_board(self):
        main = order_files.release_notes(
            "main", "2", order_files.board_files("main")[1]
        )
        self.assertIn("main board, revision 2", main)
        self.assertIn("| Layers | 4 |", main)
        self.assertIn("| Thickness | 1.6 mm |", main)
        self.assertIn("| Finish | ENIG |", main)
        self.assertIn("| Smallest via hole | 0.3 mm |", main)
        self.assertIn("| Confirm production file | yes |", main)
        hive = order_files.release_notes(
            "hive", "1", order_files.board_files("hive")[1]
        )
        self.assertIn("| Layers | 2 |", hive)
        self.assertIn("| Thickness | 1.6 mm |", hive)
