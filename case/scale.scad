// Hive scale: four 50 kg half-bridge load cells on the besser blocks under the paver,
// joined by a junction board. Export one part at a time, e.g.
//   openscad -D 'part="cell_cup"' -o stl/cell_cup.stl scale.scad
// Parts: cell_cup, cell_pad, junction_box
// Views: assembly, plan, cell_section

use <beehive-case.scad>

part = "assembly";

$fa = 4;
$fs = 0.4;
eps = 0.01;

/* ---------- Site ---------- */

block = [390, 190, 190];
block_top = block[2];
// Hollow blocks need a 2x4 laid flat under each pair of cups to bridge the cores.
sleepers = true;
// Seen from the back of the hive (-y): one block across the back, two side by side in front of it.
back_block_y = -290;
paver = [600, 600, 40];
timber = [90, 35];
hive_footprint = [405, 510];
hive_h = 700;

/* ---------- Load cell (SC902-style 50 kg half-bridge) ---------- */

cell_w = 34;
cell_r = 10;
cell_h = 7.8;           // frame underside to the top of the dome
cell_frame_t = 2.5;
cell_window = 28;
cell_dome_r = 2.5;
cell_lead_len = 380;

/* ---------- Mount ---------- */

cup_d = 56;
flange_d = 76;
flange_t = 4;
flange_screw_r = 33.5;
flange_screw_d = 4.5;
cup_clr = 0.3;
pocket_depth = 2;
recess_depth = 1.5;     // under the window, so the centre can flex
recess_r = 4;
bore_d = 43;
lead_slot_w = 8;
stop_gap = 1;           // pad to cup: closes only if a cell is overloaded
probe_d = 6.2;
probe_y = cell_w / 2;
probe_tip = 12;

skirt_gap = 1.5;       // less than the socket's radius, so the pad can't leave the dome
skirt_t = 2.4;
skirt_h = 5;
pad_d = cup_d + 2 * (skirt_gap + skirt_t);
pad_t = 5;
boss_d = 16;
boss_h = 6;
socket_d = 6;
socket_depth = 0.8;
pad_screw_r = 14;
pad_screw_d = 4.5;
pad_csk_d = 9;

clearance = 5;
gland_reach = 25;

/* ---------- Junction box (SparkFun Load Sensor Combinator v1.1) ---------- */

jb_board = [27.94, 30.48, 1.6];
jb_holes = [[2.54, 2.54], [25.4, 2.54], [2.54, 27.94], [25.4, 27.94]];
jb_hole_d = 3.302;
jb_peg_d = jb_hole_d - 0.2;
jb_room = 10;
jb_wall = 2;
jb_floor = 2;
jb_standoff = 4;        // lets potting flow under the board
jb_cover = 8;
jb_inner = [jb_board[0] + 2 * jb_room, jb_board[1] + 2 * jb_room, jb_standoff + jb_board[2] + jb_cover];
jb_outer = [jb_inner[0] + 2 * jb_wall, jb_inner[1] + 2 * jb_wall, jb_inner[2] + jb_floor];

/* ---------- Layout ---------- */

cell_x = 150;
cell_y = 250;
cells = [[-cell_x, -cell_y], [cell_x, -cell_y], [cell_x, cell_y], [-cell_x, cell_y]];
jb_pos = [0, 0];

main_box = main_box_size();
main_box_back = back_block_y + 20;

block_front = back_block_y + block[1] + block[0];
sleeper_t = sleepers ? timber[1] : 0;

// seat_z, pad_z and cup_h are above the cup's base; the rest above the block top.
pad_stack = boss_h + pad_t;
paver_min = main_box[2] + clearance;
seat_z = max(recess_depth + 2, paver_min - sleeper_t - (cell_h - socket_depth + pad_stack + timber[1]));
pad_z = seat_z + cell_h - socket_depth;
probe_z = seat_z + cell_frame_t / 2 - probe_d / 2;
cup_h = pad_z + boss_h - stop_gap;
rail_z = sleeper_t + pad_z + pad_stack;
paver_z = rail_z + timber[1];

assert(paver_z - main_box[2] >= clearance, "main box doesn't clear the paver");
assert(-cell_y - flange_d / 2 >= back_block_y && cell_y + flange_d / 2 <= block_front, "a cup overhangs an end");
if (sleepers) assert(cell_x + timber[0] / 4 <= block[1] && flange_d <= timber[0], "a sleeper or cup overhangs");
else assert(cell_x + flange_d / 2 <= block[1], "a cup overhangs a block's side");
assert(skirt_gap < socket_d / 2, "the pad could slide off the dome");
assert(pad_z + boss_h - skirt_h - stop_gap > probe_z + probe_d, "an overloaded pad's skirt would press on the probe");
assert(probe_z >= 1, "the probe slot breaks through the cup's base");
assert(probe_y + probe_d < flange_screw_r - flange_screw_d / 2, "the probe slot cuts a flange screw hole");
echo(str("Added height above the blocks: ", paver_z, " mm; paver underside to main box: ", paver_z - main_box[2], " mm"));
echo(str("Cups ", 2 * cell_x, " mm apart side to side and ", 2 * cell_y, " mm front to back; pads ", paver[1] / 2 - cell_y, " mm in from the rail ends"));
if (sleepers) echo(str("Sleepers ", block_front - back_block_y, " mm long, cups ", block_front - cell_y, " mm in from their ends"));

/* ---------- Helpers ---------- */

module rsquare(w, r) {
  rrect([-w / 2, -w / 2], [w / 2, w / 2], r);
}

/* ---------- Parts ---------- */

// Lead slot along +x.
module cell_cup() {
  difference() {
    union() {
      cylinder(d = cup_d, h = cup_h);
      cylinder(d = flange_d, h = flange_t);
    }
    for (a = [90, 270]) rotate(a) translate([flange_screw_r, 0, -eps]) cylinder(d = flange_screw_d, h = flange_t + 2 * eps);
    translate([0, 0, seat_z - recess_depth]) linear_extrude(recess_depth + eps) rsquare(cell_window, recess_r);
    translate([0, 0, seat_z]) linear_extrude(pocket_depth + eps) rsquare(cell_w + 2 * cup_clr, cell_r + cup_clr);
    translate([0, 0, seat_z + pocket_depth]) cylinder(d = bore_d, h = cup_h);
    translate([0, -lead_slot_w / 2, seat_z]) cube([cup_d, lead_slot_w, cup_h]);
    translate([-probe_tip, probe_y, probe_z]) cube([flange_d, probe_d, cup_h]);
  }
}

// Modelled as fitted, boss underside at z = 0; print it upside down.
module cell_pad() {
  difference() {
    union() {
      cylinder(d = boss_d, h = boss_h + eps);
      translate([0, 0, boss_h]) cylinder(d = pad_d, h = pad_t);
      translate([0, 0, boss_h - skirt_h]) difference() {
        cylinder(d = pad_d, h = skirt_h + eps);
        translate([0, 0, -eps]) cylinder(d = pad_d - 2 * skirt_t, h = skirt_h + 3 * eps);
      }
    }
    translate([0, 0, -eps]) cylinder(d1 = socket_d, d2 = socket_d - 2 * socket_depth, h = socket_depth + eps);
    for (a = [0, 180]) rotate(a) translate([pad_screw_r, 0, boss_h - eps]) {
      cylinder(d = pad_screw_d, h = pad_t + 1);
      cylinder(d1 = pad_csk_d, d2 = pad_screw_d, h = (pad_csk_d - pad_screw_d) / 2);
    }
  }
}

module junction_box() {
  difference() {
    translate([-jb_outer[0] / 2, -jb_outer[1] / 2, 0]) cube(jb_outer);
    translate([-jb_inner[0] / 2, -jb_inner[1] / 2, jb_floor]) cube([jb_inner[0], jb_inner[1], jb_outer[2]]);
  }
  for (h = jb_holes) translate([h[0] - jb_board[0] / 2, h[1] - jb_board[1] / 2, jb_floor - eps]) {
    cylinder(d = 6, h = jb_standoff + eps);
    cylinder(d = jb_peg_d, h = jb_standoff + jb_board[2]);
  }
}

/* ---------- Assembly ---------- */

module blocks() {
  color("silver") translate([-block[0] / 2, back_block_y, 0]) cube(block);
  for (m = [0, 1]) color(m ? "darkgray" : "gray") mirror([m, 0, 0])
    translate([0, back_block_y + block[1], 0]) cube([block[1], block[0], block[2]]);
}

function lead_angle(c) = atan2(jb_pos[1] - c[1], jb_pos[0] - c[0]);

module cell_dummy() {
  color("gainsboro") union() {
    linear_extrude(cell_frame_t) difference() {
      rsquare(cell_w, cell_r);
      rsquare(cell_window, recess_r);
    }
    translate([-cell_window / 2, -5, 0]) cube([cell_window, 10, cell_h - cell_dome_r]);
    translate([0, 0, cell_h - cell_dome_r]) sphere(r = cell_dome_r);
  }
}

module at_cells(z) {
  for (c = cells) translate([c[0], c[1], block_top + z]) rotate(lead_angle(c)) children();
}

module cups() at_cells(sleeper_t) cell_cup();
module cell_dummies() at_cells(sleeper_t + seat_z) cell_dummy();
module pads() at_cells(sleeper_t + pad_z) cell_pad();

module sleeper_pair() {
  if (sleepers) for (s = [-1, 1])
    translate([s * cell_x - timber[0] / 2, back_block_y, block_top]) cube([timber[0], block_front - back_block_y, timber[1]]);
}

module rails() {
  for (s = [-1, 1]) translate([s * cell_x - timber[0] / 2, -paver[1] / 2, block_top + rail_z]) cube([timber[0], paver[1], timber[1]]);
}

module paver_slab() {
  translate([-paver[0] / 2, -paver[1] / 2, block_top + paver_z]) cube(paver);
}

module hive() {
  translate([-hive_footprint[0] / 2, -hive_footprint[1] / 2, block_top + paver_z + paver[2]]) cube([hive_footprint[0], hive_footprint[1], hive_h]);
}

// Turned so the glands face the back of the hive.
main_box_origin = [-main_box[1] / 2, main_box_back + main_box[0], block_top];
function main_box_to_world(p) = main_box_origin + [p[1], -p[0], p[2]];

module main_box_placed() {
  translate(main_box_origin) rotate(-90) main_box_fitted();
}

// Lid, lugs and glands, grown by clearance
module main_box_clearance() {
  b = main_box_bounds();
  lo = b[0] - [clearance, clearance, 0];
  hi = b[1] + [gland_reach + clearance, clearance, clearance];
  translate(main_box_origin + [lo[1] + eps, -hi[0] + eps, 0]) cube([hi[1] - lo[1] - 2 * eps, hi[0] - lo[0] - 2 * eps, hi[2] - eps]);
}

module junction_box_placed() {
  translate([jb_pos[0], jb_pos[1], block_top]) rotate(90) junction_box();
}

module wire(pts, d) {
  for (i = [0 : len(pts) - 2]) hull() {
    translate(pts[i]) sphere(d = d, $fn = 8);
    translate(pts[i + 1]) sphere(d = d, $fn = 8);
  }
}

lead_z = block_top + sleeper_t + seat_z + 1.5;
lead_top = block_top + jb_outer[2] + 2;

function along(p, a, r, z) = [p[0] + cos(a) * r, p[1] + sin(a) * r, z];

function lead_path(c) = let(
  a = lead_angle(c),
  near = along(jb_pos, a, -(jb_outer[0] / 2 + 5), lead_z)
) [[c[0], c[1], lead_z], along(c, a, cup_d / 2 + 5, lead_z), near, [near[0], near[1], lead_top],
   along(jb_pos, a, -(jb_outer[0] / 2 - 4), lead_top)];

function path_len(p, i = 1) = i >= len(p) ? 0 : norm(p[i] - p[i - 1]) + path_len(p, i + 1);

lead_need = max([for (c = cells) path_len(lead_path(c))]) + 30;
assert(lead_need <= cell_lead_len, "a cell lead won't reach the junction box");
echo(str("Cell leads need at least ", ceil(lead_need / 10) * 10, " mm"));

cable_x = -main_box[1] / 2 - 25;
cell_gland = main_box_to_world(main_box_glands()[0]);
cable_path = [
  [jb_pos[0] - jb_outer[1] / 2 + 4, jb_pos[1], lead_top],
  [cable_x, jb_pos[1] - 40, block_top + 6],
  [cable_x, back_block_y + 6, block_top + 6],
  [cell_gland[0], back_block_y + 6, cell_gland[2]],
  [cell_gland[0], cell_gland[1], cell_gland[2]]
];

module leads() {
  color("crimson") for (c = cells) wire(lead_path(c), 3);
  color("black") wire(cable_path, 6);
}

module weighed() {
  pads();
  rails();
  paver_slab();
}

// The fit check leaves out the main box, which main_box_clearance() covers more cheaply.
module unweighed(main_box = true) {
  blocks();
  sleeper_pair();
  cups();
  if (main_box) main_box_placed();
  junction_box_placed();
  leads();
}

module assembly(plan = false) {
  color("steelblue") cups();
  cell_dummies();
  color("darkorange") pads();
  color("burlywood", plan ? 0.3 : 1) rails();
  if (plan) {
    translate([0, back_block_y - 30, block_top]) label("BACK OF HIVE", 18);
    translate([0, back_block_y + block[1] + block[0] + 30, block_top]) label("FRONT", 18);
  } else {
    color("dimgray") paver_slab();
    color("wheat", 0.35) hive();
  }
  blocks();
  color("tan") sleeper_pair();
  color("steelblue") main_box_placed();
  color("seagreen") junction_box_placed();
  leads();
}

// Section through the lead slot, laid flat for a top view.
module cell_section() {
  module cut(c) color(c) linear_extrude(1) projection(cut = true) rotate([-90, 0, 0]) children();
  cut("steelblue") cell_cup();
  cut("gainsboro") translate([0, 0, seat_z]) cell_dummy();
  cut("darkorange") translate([0, 0, pad_z]) cell_pad();
  cut("burlywood") translate([-timber[0] / 2, -30, rail_z - sleeper_t]) cube([timber[0], 60, timber[1]]);
  if (sleepers) cut("tan") translate([-timber[0] / 2, -30, -timber[1]]) cube([timber[0], 60, timber[1]]);
}

if (part == "cell_cup") cell_cup();
else if (part == "cell_pad") translate([0, 0, boss_h + pad_t]) mirror([0, 0, 1]) cell_pad();
else if (part == "junction_box") junction_box();
else if (part == "assembly") assembly();
else if (part == "plan") assembly(true);
else if (part == "cell_section") cell_section();
