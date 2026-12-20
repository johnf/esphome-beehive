// Single load cell hive scale, under the paver. Nothing in it is printed.
// Seen from the back of the hive: x runs left to right, y from the back (-) to
// the entrance (+), z up from the ground. The origin is under the paver's centre.
// Views: assembly, exploded, plan, section

use <beehive-case.scad>

part = "assembly";

$fn = 32;

/* ---------- Site ---------- */

block = [390, 190, 190];        // besser block, long x short x high
front_block_gap = 0;            // between the two front blocks; 0 = touching
block_inset = 10;               // paver edge to the back and front faces of the blocks
paver = [600, 600, 40];

/* ---------- Timber ---------- */

timber = [90, 35];              // 2x4, laid flat: width x thickness
rail_x = 140;                   // rail centre lines, both frames, so the stops sit under the top rails
base_rail_len = paver[1] - 2 * block_inset - 20;
top_rail_len = paver[1];

/* ---------- Load cell: Zemic L6G, 200 kg ---------- */

cell = [60, 174, 65];           // width x length x height; length runs front to back
cell_pad = 43;                  // mounting pad at each end
cell_holes_y = [7, 26];         // M8 holes, from each end
cell_holes_x = 30;              // across the cell
cell_lead_d = 5.9;
cell_lead_stub = 15;
cell_lead_z = cell[2] - 33;     // above the cell's underside
cell_lead_x = 20;

/* ---------- Steel spacer plates ---------- */

plate = [140, 75, 10];          // top plate: across x along y x thick
base_plate_w = 2 * (rail_x + timber[0] / 2);  // spans both base rails, screwed into their tops
plate_screw_x = 55;             // top plate's coach screws into the cross-member, outside the cell
plate_screw_d = 10;
bolt_d = 8;
bolt_len = 25;

/* ---------- Overload stops ---------- */

stop_gap = 1;
stop_screw_d = 10;
stop_head = [17, 7];            // M10 hex coach screw head: across flats, height
stop_head_proud = 10;           // head height above the post, adjusted to set the gap
stop_y = base_rail_len / 2 - timber[1] / 2;

/* ---------- Main box and cables ---------- */

box_y = -220;                   // centre of the rear cross-member it stands on
cable_d = 6;
cable_clear = 10;

/* ---------- Hive: 10-frame Langstroth with a Flow super ---------- */

hive_fp = [405, 505];
bottom_board_h = 20;
brood_h = 245;
super_h = 215;
roof_h = 80;
entrance = [300, 15];
window = [300, 120];

/* ---------- Heights ---------- */

z_base = block[2];                              // base frame underside
z_base_plate = z_base + timber[1];
z_cell = z_base_plate + plate[2];
z_top_plate = z_cell + cell[2];
z_top_cross = z_top_plate + plate[2];
z_top_rail = z_top_cross + timber[1];
z_paver = z_top_rail + timber[1];
z_hive = z_paver + paver[2];
stop_post_h = z_top_rail - stop_gap - stop_head_proud - z_base_plate;


/* ---------- Plan positions ---------- */

cell_fixed_y = -cell[1] / 2;                      // cable end, at the back, bolted down
cell_load_y = cell[1] / 2;                        // load end, at the front, bolted up
base_plate_y = [cell_fixed_y - (plate[1] - cell_pad), cell_fixed_y + cell_pad];
top_plate_y = [cell_load_y - cell_pad, cell_load_y + (plate[1] - cell_pad)];
base_plate_yc = (base_plate_y[0] + base_plate_y[1]) / 2;
top_plate_yc = (top_plate_y[0] + top_plate_y[1]) / 2;
// The cell levers each plate up at its end away from the cell, so the screws go there.
plate_overhang = plate[1] - cell_pad;
base_screws_y = [base_plate_y[0] + plate_overhang / 2, base_plate_y[1] - 12];
top_screw_y = top_plate_y[1] - plate_overhang / 2;
cross_inner = 2 * (rail_x - timber[0] / 2);
cross_outer = 2 * (rail_x + timber[0] / 2);

box_size = main_box_size();
box_front = box_y + box_size[0] / 2;
// main_box_fitted() turned -90° so its gland wall faces the back.
box_place = [[0, 1, 0, -box_size[1] / 2], [-1, 0, 0, box_front], [0, 0, 1, z_base_plate]];
glands = [for (g = main_box_glands()) box_place * concat(g, 1)];

echo(str("Height added between blocks and paver: ", z_paver - z_base, " mm"));
echo(str("Paver top above ground: ", z_hive, " mm"));
echo(str("Cut list, 2x4: base rails 2 x ", base_rail_len, ", base cross-members 2 x ", cross_inner,
         ", top cross-member ", cross_outer, ", top rails 2 x ", top_rail_len, ", stop posts 4 x ",
         stop_post_h, " mm"));
echo(str("Base cross-members centred ", -base_plate_yc, " and ", -box_y, " mm behind the paver's centre"));
echo(str("Steel plates: ", base_plate_w, " and ", plate[0], " mm of ", plate[1], " x ", plate[2], " flat bar"));

/* ---------- Colours ---------- */

c_block = "silver";
c_dead = "burlywood";
c_live = "peru";
c_steel = "slategray";
c_cell = "gainsboro";
c_paver = "darkgray";
c_hive = "wheat";
c_box = "royalblue";
c_cable = "firebrick";

/* ---------- Helpers ---------- */

$explode = 0;
$section = false;
section_x = cell_holes_x / 2 + 0.5;   // through one row of cell bolts, off their facets

module piece(c, dz = 0, alpha = 1) {
  if ($section)
    color(c, alpha) projection(cut = true)
      multmatrix([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, -section_x]]) children();
  else
    color(c, alpha) translate([0, 0, dz * $explode]) children();
}

module slab(w, y0, y1, z0, h) {
  translate([-w / 2, y0, z0]) cube([w, y1 - y0, h]);
}

module rail(x, len, z0) {
  translate([x - timber[0] / 2, -len / 2, z0]) cube([timber[0], len, timber[1]]);
}

module cross(len, yc, z0) {
  slab(len, yc - timber[0] / 2, yc + timber[0] / 2, z0, timber[1]);
}

module chain(points, d) {
  for (i = [0 : len(points) - 2])
    hull() {
      translate(points[i]) sphere(d = d);
      translate(points[i + 1]) sphere(d = d);
    }
}

/* ---------- Parts ---------- */

module blocks() {
  translate([-block[0] / 2, -paver[1] / 2 + block_inset, 0]) cube(block);
  for (m = [0, 1]) mirror([m, 0, 0])
    translate([front_block_gap / 2, -paver[1] / 2 + block_inset + block[1], 0])
      cube([block[1], block[0], block[2]]);
}

module base_frame() {
  for (s = [-1, 1]) rail(s * rail_x, base_rail_len, z_base);
  cross(cross_inner, base_plate_yc, z_base);
  cross(cross_inner, box_y, z_base);
}

module stops() {
  shank = stop_head_proud - stop_head[1];
  for (sx = [-1, 1], sy = [-1, 1]) {
    translate([sx * rail_x, sy * stop_y, z_base_plate]) {
      translate([-timber[0] / 2, -timber[1] / 2, 0]) cube([timber[0], timber[1], stop_post_h]);
      translate([0, 0, stop_post_h]) cylinder(d = stop_screw_d, h = shank);
      translate([0, 0, stop_post_h + shank])
        cylinder(d = stop_head[0] / cos(30), h = stop_head[1], $fn = 6);
    }
  }
}

module cell_holes(y_end, sign) {
  for (x = [-1, 1], y = cell_holes_y)
    translate([x * cell_holes_x / 2, y_end + sign * y, 0]) children();
}

module base_plate() {
  difference() {
    slab(base_plate_w, base_plate_y[0], base_plate_y[1], z_base_plate, plate[2]);
    for (x = [-1, 1], y = base_screws_y) translate([x * rail_x, y, z_base_plate - 1])
      cylinder(d = plate_screw_d, h = plate[2] + 2);
  }
  cell_holes(cell_fixed_y, 1) translate([0, 0, z_base_plate]) cylinder(d = bolt_d, h = bolt_len);
}

module top_plate() {
  difference() {
    slab(plate[0], top_plate_y[0], top_plate_y[1], z_top_plate, plate[2]);
    for (x = [-1, 1]) translate([x * plate_screw_x, top_screw_y, z_top_plate - 1])
      cylinder(d = plate_screw_d, h = plate[2] + 2);
  }
  cell_holes(cell_load_y, -1) translate([0, 0, z_top_plate + plate[2] - bolt_len]) cylinder(d = bolt_d, h = bolt_len);
}

module load_cell() {
  difference() {
    slab(cell[0], cell_fixed_y, cell_load_y, z_cell, cell[2]);
    translate([0, 0, z_cell + cell[2] / 2]) rotate([0, 90, 0]) {
      for (a = [0 : 90 : 270]) rotate([0, 0, a]) translate([12, 0, 0]) cylinder(d = 14, h = cell[0] + 2, center = true);
      cube([24, 24, cell[0] + 2], center = true);
    }
  }
}

module top_frame() {
  cross(cross_outer, top_plate_yc, z_top_cross);
  for (s = [-1, 1]) rail(s * rail_x, top_rail_len, z_top_rail);
}

module paver_slab() {
  translate([-paver[0] / 2, -paver[1] / 2, z_paver]) cube(paver);
}

module hive() {
  translate([-hive_fp[0] / 2, -hive_fp[1] / 2, z_hive]) {
    difference() {
      cube([hive_fp[0], hive_fp[1], bottom_board_h + brood_h + super_h + roof_h]);
      translate([(hive_fp[0] - entrance[0]) / 2, hive_fp[1] - 20, bottom_board_h - entrance[1] / 2])
        cube([entrance[0], 21, entrance[1]]);
    }
  }
}

module hive_window() {
  translate([-window[0] / 2, -hive_fp[1] / 2 - 1, z_hive + bottom_board_h + brood_h + (super_h - window[1]) / 2])
    cube([window[0], 2, window[1]]);
}

module main_box_placed() {
  multmatrix(box_place) main_box_fitted();
}

module cables() {
  g = glands;
  cell_exit = [cell_lead_x, cell_fixed_y - cell_lead_stub, z_cell + cell_lead_z];
  over = z_base_plate + box_size[2] + cable_clear;
  behind = g[0][1] - 2 * cable_clear;
  chain([[cell_lead_x, cell_fixed_y, cell_exit[2]], cell_exit,
         [cell_lead_x, box_front + cable_clear, over],
         [g[0][0], behind, over],
         [g[0][0], behind, g[0][2]], g[0]], cell_lead_d);
  chain([g[1], g[1] + [0, -35, 0], g[1] + [0, -60, -40], g[1] + [0, -80, 20],
         g[1] + [0, -65, 120], [g[1][0], -paver[1] / 2 - 20, z_hive + 40],
         [g[1][0], -hive_fp[1] / 2, z_hive + 60]], cable_d);
  chain([g[2], g[2] + [0, -70, 0], [g[2][0], g[2][1] - 70, 0]], cable_d);
}

/* ---------- Sides of the weighing gap ---------- */

module dead_side() {
  blocks();
  base_frame();
  stops();
  base_plate();
  main_box_placed();
}

module live_side() {
  top_plate();
  top_frame();
  paver_slab();
  hive();
}

/* ---------- Views ---------- */

module scene(show_top = true, top_alpha = 1) {
  piece(c_block) blocks();
  piece(c_dead) base_frame();
  if (!$section) piece(c_dead) stops();
  piece(c_steel) base_plate();
  piece(c_box) main_box_placed();
  piece(c_cell, 1) load_cell();
  piece(c_steel, 2) top_plate();
  piece(c_live, 2, top_alpha) top_frame();
  if (show_top) {
    piece(c_paver, 3) paver_slab();
    piece(c_hive, 4) hive();
    piece("lightblue", 4) hive_window();
  }
  if ($explode == 0 && !$section) piece(c_cable) cables();
  if ($section) section_tags();
}

module section_tags() {
  module at(p, t, h = "left") translate(p) color("black") text(t, size = 11, halign = h, valign = "center");
  at([0, z_hive + (bottom_board_h + brood_h + super_h + roof_h) / 2], "hive", "center");
  at([0, z_paver + paver[2] / 2], "concrete paver (weighed)", "center");
  at([top_plate_y[1] + 15, z_top_cross + timber[1] / 2], "top frame, 2x4 (weighed)");
  at([top_plate_y[1] + 15, z_top_plate + plate[2] / 2 - 4], "steel plate, bolts into the load end");
  at([-55, z_cell + cell[2] / 2], "load cell", "center");
  at([cell_load_y + 15, z_base_plate + plate[2] / 2 + 6], "base plate: fixed end, screwed to the rails");
  at([cell_load_y + 15, z_base + timber[1] / 2 - 6], "base rail, 2x4 (not weighed), off this cut");
  at([box_y, z_base_plate + box_size[2] / 2], "main box", "center");
  at([0, block[2] / 2], "besser blocks", "center");
  at([-paver[1] / 2, -25], "BACK", "center");
  at([paver[1] / 2, -25], "FRONT", "center");
}

module ground_tags() {
  translate([0, -paver[1] / 2 - 120, 0]) label("BACK (Flow window)", 24);
  translate([0, paver[1] / 2 + 60, 0]) label("FRONT (entrance)", 24);
}

module gap_tag() {
  translate([0, -paver[1] / 2 - 240, 0]) label("Red: leads. The load cell and solar leads stay below the gap;", 20);
  translate([0, -paver[1] / 2 - 280, 0]) label("only the hive cable crosses it, in a slack loop.", 20);
}

if (part == "assembly") {
  scene();
  ground_tags();
  gap_tag();
} else if (part == "exploded") {
  scene($explode = 110);
  ground_tags();
} else if (part == "plan") {
  scene(show_top = false, top_alpha = 0.45);
  color("black") translate([0, 0, z_paver]) linear_extrude(1) difference() {
    square([paver[0], paver[1]], center = true);
    square([paver[0] - 4, paver[1] - 4], center = true);
  }
  ground_tags();
} else if (part == "section") {
  scene($section = true);
}
