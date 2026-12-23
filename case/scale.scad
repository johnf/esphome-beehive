// Hive scale: four 50 kg half-bridge load cells on the besser blocks under the paver,
// joined by a junction board. Export one part at a time, e.g.
//   openscad -D 'part="cell_cup"' -o stl/cell_cup.stl scale.scad
// Parts: cell_cup, cell_pad, junction_box, junction_lid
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
cell_lead_min = 360;    // the shortest the parts list allows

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
jb_standoff = 4;

pg7_nut = 22;           // locknuts, across corners
pg9_nut = 26;
gland_out_r = 13;       // PG9 body outside the wall
jb_gland_gap = 2;
jb_back_pitch = (pg7_nut + pg9_nut) / 2 + jb_gland_gap;
jb_inner_y = 60;
jb_inner_x = 2 * (jb_back_pitch + pg7_nut / 2 + case_inner_r() + 1);
jb_wall = case_wall();
jb_floor = case_floor();
// Tall enough that the lid's lugs clear the glands outside.
jb_outer = [
  jb_inner_x + 2 * jb_wall,
  jb_inner_y + 2 * jb_wall,
  jb_floor + case_gland_h() + gland_out_r + jb_gland_gap + lug_drop()
];
jb_gland_h = jb_floor + case_gland_h();
jb_lugs = lug_places(jb_outer, [10, jb_outer[1] - 10], [jb_outer[0] / 2]);
jb_height = jb_outer[2] + lid_thickness();
echo(str("Junction box ", jb_outer[0], " x ", jb_outer[1], " x ", jb_height, " mm with its lid; O-ring cord length ", round(groove_length(jb_outer)), " mm"));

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
paver_min = max(main_box[2], jb_height) + clearance;
seat_z = max(recess_depth + 2, paver_min - sleeper_t - (cell_h - socket_depth + pad_stack + timber[1]));
pad_z = seat_z + cell_h - socket_depth;
probe_z = seat_z + cell_frame_t / 2 - probe_d / 2;
cup_h = pad_z + boss_h - stop_gap;
rail_z = sleeper_t + pad_z + pad_stack;
paver_z = rail_z + timber[1];

assert(paver_z - main_box[2] >= clearance, "main box doesn't clear the paver");
assert(main_box_bounds()[1][0] - main_box[0] / 2 + clearance <= cell_x - timber[0] / 2, "the main box doesn't fit between the sleepers");
assert(paver_z - jb_height >= clearance, "junction box doesn't clear the paver");
assert(-cell_y - flange_d / 2 >= back_block_y && cell_y + flange_d / 2 <= block_front, "a cup overhangs an end");
if (sleepers) assert(cell_x + timber[0] / 4 <= block[1] && flange_d <= timber[0], "a sleeper or cup overhangs");
else assert(cell_x + flange_d / 2 <= block[1], "a cup overhangs a block's side");
assert(skirt_gap < socket_d / 2, "the pad could slide off the dome");
assert(pad_z + boss_h - skirt_h - stop_gap > probe_z + probe_d, "an overloaded pad's skirt would press on the probe");
assert(probe_z >= 1, "the probe slot breaks through the cup's base");
assert(probe_y + probe_d < flange_screw_r - flange_screw_d / 2, "the probe slot cuts a flange screw hole");
echo(str("Added height above the blocks: ", paver_z, " mm; paver underside to main box: ", paver_z - main_box[2], " mm, to junction box: ", paver_z - jb_height, " mm"));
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

// Centred on the origin; -y is the back wall, facing the main box.
module junction_box() {
  translate([-jb_outer[0] / 2, -jb_outer[1] / 2, 0]) difference() {
    sealed_shell(jb_outer, jb_lugs);
    wall_port([0, jb_outer[1] / 2, jb_gland_h], 180, pg7_hole_d());
    wall_port([jb_outer[0], jb_outer[1] / 2, jb_gland_h], 0, pg7_hole_d());
    for (i = [-1 : 1]) wall_port([jb_outer[0] / 2 + i * jb_back_pitch, 0, jb_gland_h], -90, i == 0 ? pg9_hole_d() : pg7_hole_d());
    wall_port([jb_outer[0] / 2, jb_outer[1], jb_gland_h], 90, case_vent_d());
  }
  for (h = jb_holes) translate([h[0] - jb_board[0] / 2, h[1] - jb_board[1] / 2, jb_floor - eps]) {
    cylinder(d = 6, h = jb_standoff + eps);
    cylinder(d = jb_peg_d, h = jb_standoff + jb_board[2]);
  }
}

module junction_lid() {
  translate([-jb_outer[0] / 2, -jb_outer[1] / 2, 0]) sealed_lid(jb_outer, jb_lugs);
}

module junction_box_fitted() {
  junction_box();
  translate([0, 0, jb_outer[2]]) junction_lid();
}

/* ---------- Assembly ---------- */

module blocks() {
  color("silver") translate([-block[0] / 2, back_block_y, 0]) cube(block);
  for (m = [0, 1]) color(m ? "darkgray" : "gray") mirror([m, 0, 0])
    translate([0, back_block_y + block[1], 0]) cube([block[1], block[0], block[2]]);
}

jb_gland_wz = block_top + jb_gland_h;
function side_gland(c) = [jb_pos[0] + sign(c[0]) * jb_outer[0] / 2, jb_pos[1], jb_gland_wz];
// Where a side's two cells' leads meet, just outside its gland.
function gland_mouth(c) = side_gland(c) + [sign(c[0]) * gland_reach, 0, 0];
function lead_angle(c) = let(m = gland_mouth(c)) atan2(m[1] - c[1], m[0] - c[0]);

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

// The glands, on the box's -y wall, face the back of the hive.
main_box_origin = [-main_box[0] / 2, main_box_back, block_top];

module main_box_placed() {
  translate(main_box_origin) main_box_fitted();
}

// Lid, lugs and glands, grown by clearance
module main_box_clearance() {
  b = main_box_bounds();
  lo = b[0] - [clearance, gland_reach + clearance, 0];
  hi = b[1] + [clearance, clearance, clearance];
  translate(main_box_origin + lo + [eps, eps, 0]) cube(hi - lo - [2 * eps, 2 * eps, eps]);
}

module junction_box_placed() {
  translate([jb_pos[0], jb_pos[1], block_top]) junction_box_fitted();
}

module wire(pts, d) {
  for (i = [0 : len(pts) - 2]) hull() {
    translate(pts[i]) sphere(d = d, $fn = 8);
    translate(pts[i + 1]) sphere(d = d, $fn = 8);
  }
}

lead_z = block_top + sleeper_t + seat_z + 1.5;
jb_board_z = block_top + jb_floor + jb_standoff + jb_board[2];

function along(p, a, r, z) = [p[0] + cos(a) * r, p[1] + sin(a) * r, z];

function lead_path(c) = let(
  s = sign(c[0]),
  e = along(c, lead_angle(c), cup_d / 2 + 5, lead_z),
  m = gland_mouth(c),
  edge_x = s * (cell_x - timber[0] / 2),
  t = (edge_x - e[0]) / (m[0] - e[0]),
  over = [[edge_x, e[1] + t * (m[1] - e[1]), block_top + sleeper_t + 1.5]]
) concat([[c[0], c[1], lead_z], e], sleepers ? over : [], [m, side_gland(c),
   [jb_pos[0] + s * jb_board[0] / 2, jb_pos[1], jb_board_z]]);

function path_len(p, i = 1) = i >= len(p) ? 0 : norm(p[i] - p[i - 1]) + path_len(p, i + 1);

lead_need = max([for (c = cells) path_len(lead_path(c))]) + 30;
assert(lead_need <= cell_lead_min, "a cell lead won't reach the junction box");
echo(str("Cell leads need at least ", ceil(lead_need / 10) * 10, " mm"));

cable_x = main_box[0] / 2 + 25;
cell_gland = main_box_origin + main_box_load_cell_gland();
assert(cell_gland[1] <= main_box_back, "the main box's glands don't face the back of the hive");
cable_path = [
  [jb_pos[0], jb_pos[1] - jb_board[1] / 2, jb_board_z],
  [jb_pos[0], jb_pos[1] - jb_outer[1] / 2, jb_gland_wz],
  [jb_pos[0], jb_pos[1] - jb_outer[1] / 2 - gland_reach, jb_gland_wz],
  [cable_x, jb_pos[1] - jb_outer[1] / 2 - 40, block_top + 6],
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
else if (part == "junction_lid") translate([0, 0, lid_thickness()]) mirror([0, 0, 1]) junction_lid();
else if (part == "assembly") assembly();
else if (part == "plan") assembly(true);
else if (part == "cell_section") cell_section();
