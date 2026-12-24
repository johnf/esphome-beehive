// Beehive monitor main box. Export one part at a time, e.g.
//   openscad -D 'part="box"' -o stl/box.stl beehive-case.scad
// Parts: box, lid, foot
// Views: assembly, layout, seal_section
// Check: fit, run by script/check-main-box.py

part = "assembly";
kicad_parts = [];           // [low corner, high corner] of each part on the board, from the check's KiCad export

$fn = 48;
eps = 0.01;
layer_h = 0.2;

/* ---------- Main box ---------- */

wall = 2.4;
floor_t = 2.4;
corner_r = 8;               // keeps the O-ring bend radius above 3x its diameter

// Main board, measured from its bottom left corner with the antenna at the top.
// script/check-main-box.py compares these with kicad/main.
board = [92, 65];
layout_t = 1.6;
board_t = layout_t;         // the real board's, once measured
board_holes = [[3.7, 3.7], [88.3, 3.7], [3.7, 61.3], [88.3, 61.3]];
// Reference, first pin, rotation, ways, pitch
terminals = [
  ["J1", [11.9, 9.8], 0, 2, 7.62],      // solar
  ["J4", [26.95, 7.8], 0, 8, 3.5],      // hive cable
  ["J5", [57.2, 7.8], 0, 8, 3.5],       // load cell cable
  ["J3", [7.9, 42.6], -90, 4, 3.5],     // battery thermistors
  ["J2", [9.9, 23.8], -90, 2, 5.08]     // battery
];
bottom_terminals = [for (t = terminals) if (t[2] == 0) t];
module_centre = [52, 58.25];
module_size = [18, 25.5, 3.1];
antenna = [18, 6, 0.8];
// Other tall parts, for the views: corner, size
board_parts = [
  [[0, 47.6], [7.3, 9, 3.2]],           // USB-C
  [[63.65, 43.25], [5.1, 11.2, 1.5]],   // buttons
  [[64.35, 23], [9.9, 6, 1.8]]          // NAU7802
];
ground_loops = [["TP9", [41.2, 33]], ["TP10", [79, 26]]];
tail = 2.3;                 // longest header pin or ground loop below the board

// DB2ERC headers and DB2EK plugs, by pitch: pins to front face, pins to back, end pin to side,
// header height, plug width, depth outside the header, depth inside it, plug underside and top
// above the board
function connector(pitch, ways) =
  pitch == 3.5 ? [8, 1.2, 2.25, 7.3, ways * 3.5 + 1, 9.5, 6.7, -3.4, 7.8] :
  pitch == 5.08 ? [10, 2, 3.24, 8.65, ways * 5.08, 9.9, 8.3, 0, 15.2] :
  [10, 2, 3.91, 8.65, ways * 7.62 - 2, 9.9, 8.3, 0, 15.2];

connector_clearance = 30;   // left and bottom (terminal) edges
board_gap = 3;              // right edge
antenna_gap = 4;            // antenna to the wall behind it
antenna_overhang = module_centre[1] + module_size[1] / 2 - board[1];
battery = [72, 27];         // 26650 with tabs
battery_gap = 2.5;          // to the longest pin or ground loop
tie_channel = [6, 2.6];
tie_web = 1.6;              // between the tie and the battery
battery_z = tie_channel[1] + tie_web;
board_z = battery_z + battery[1] + battery_gap + tail;  // board underside above the floor
plug_h = max([for (t = terminals) connector(t[4], t[3])[8]]);
headroom = 2.2;

inner = [
  connector_clearance + board[0] + board_gap,
  connector_clearance + board[1] + antenna_overhang + antenna_gap,
  board_z + board_t + plug_h + headroom
];
outer = [inner[0] + 2 * wall, inner[1] + 2 * wall, inner[2] + floor_t];
board_pos = [connector_clearance, connector_clearance];

post_d = 8;
post_base_d = 12;
screw_head = [5.5, 3];      // M3 x 10 socket head
screw_d = 3;
screw_len = 10;
insert_d = 4;               // M3 x 5.7 heat-set insert
insert_depth = 9;           // room for M3 x 10 screws past the insert
insert_chamfer = 0.5;       // catches plastic displaced when pressing

// The battery lies along the board, in a cradle with a channel for a cable tie
battery_pos = [board_pos[0] + 14, board_pos[1] + 25.5];  // end, axis
battery_clr = 0.25;
cradle_w = 28;
cradle_h = 10;
cradle_stop = 2;
bead_d = 3;                 // thermistor bead under its tape
bead_x = 15;                // either side of the tie
tie = [4.8, 1.3];
tie_head = [5.5, 5.5, 7];

silica_pos = [2, 58];
silica = [14, 30, 6];
sachet_h = 12;
guide_t = 1.2;

// Glands on the -y wall, left to right as the board's terminals: solar, hive cable, load cell cable
pg7 = [12.9, 22];           // hole, locknut across corners
pg9 = [15.5, 26];
function terminal_x(t) = wall + board_pos[0] + t[1][0] + (t[3] - 1) * t[4] / 2;
gland_wall_y = 0;
// Label, centre, size; solar's is shifted to leave room for the locknuts
glands = [
  ["SOLAR", terminal_x(bottom_terminals[0]) - 8.1, pg7],
  ["HIVE", terminal_x(bottom_terminals[1]), pg9],
  ["LOAD", terminal_x(bottom_terminals[2]), pg9]
];
gland_in = [5, 8];          // locknut and thread inside the wall
gland_out = 25;
gland_z = floor_t + 15;

// M12 ePTFE vent on the -x wall
vent_d = 12.2;
vent_nut = 21;
vent_y = 30;
vent_z = floor_t + 13;
hole_cap = 0.6;             // flat top above the gland and vent holes, kept under their seals

// Lid lugs with heat-set inserts
lug_depth = 14;
lug_w = 12;
lug_h = 10;
lug_side_y = outer[1] / 2;                    // one on each short side
lug_end_x = [10, 52, outer[0] - 10];          // long sides; middle off-centre to clear the antenna
screw_offset = 9;
screw_clear_d = 3.4;

// Face-seal O-ring cord in a groove in the rim, 25% squeeze with the lid flush
oring_d = 2.4;
groove_depth = 1.8;         // multiple of layer_h
groove_w = 3.1;
groove_land = 1.6;          // inner wall face to groove
groove_outer_land = 2;
rim_ext = groove_land + groove_w + groove_outer_land - wall;
rim_t = groove_depth + 1.2;

lid_t = 4;
lid_r = 6;
lid_chamfer = 1;
skirt_t = 1.6;
skirt_h = 3;
skirt_clr = 0.4;
lip_h = 8;                  // downturned edge: stiffens the lid and sheds rain off the rim
lip_t = 2;
lip_clr = 1;                // gap beside each lug

groove_offset = groove_land + groove_w / 2;
groove_r = corner_r - wall + groove_offset;
function groove_length(o) = 2 * (o[0] + o[1] - 4 * wall + 4 * groove_offset) - 8 * groove_r + 2 * PI * groove_r;
groove_len = groove_length(outer);
echo(str("O-ring cord length: ", round(groove_len), " mm"));

// Glued-in feet
foot_d = 14;
foot_h = 6;
foot_peg_d = 5;
foot_peg_h = 4;
foot_hole_d = 5.3;
foot_inset = 10;
foot_boss_d = 10;
foot_boss_h = 3;
foot_pos = [
  [foot_inset, foot_inset],
  [outer[0] - foot_inset, foot_inset],
  [foot_inset, outer[1] - foot_inset],
  [outer[0] - foot_inset, outer[1] - foot_inset]
];

/* ---------- Helpers ---------- */

module rrect(p0, p1, r) {
  translate(p0) translate([r, r]) offset(r = r) square([p1[0] - p0[0] - 2 * r, p1[1] - p0[1] - 2 * r]);
}

// Side-wall hole, point up: a 45° teardrop cut flat just above the circle prints without support
module wall_hole(d) {
  intersection() {
    hull() {
      circle(d = d);
      translate([0, d / 2 * sqrt(2)]) square(eps, center = true);
    }
    translate([-d, -d]) square([2 * d, 1.5 * d + hole_cap]);
  }
}

module wall_port(p, a, d) {
  translate(p) rotate(a) translate([-wall - 1, 0, 0]) rotate([90, 0, 90]) linear_extrude(wall + 2) wall_hole(d);
}

// Top of the hole at the origin
module insert_hole(depth = insert_depth) {
  translate([0, 0, -depth]) cylinder(d = insert_d, h = depth + eps);
  translate([0, 0, -insert_chamfer]) cylinder(d1 = insert_d, d2 = insert_d + 2 * insert_chamfer, h = insert_chamfer + eps);
}

module to_inner() {
  translate([wall, wall, floor_t]) children();
}

module wire(points, d, fn = 8) {
  for (i = [0 : len(points) - 2]) hull() for (p = [points[i], points[i + 1]])
    translate(p) sphere(d = d, $fn = fn);
}

/* ---------- Main box parts ---------- */

module shell(o) {
  difference() {
    linear_extrude(o[2]) rrect([0, 0], [o[0], o[1]], corner_r);
    translate([0, 0, floor_t]) linear_extrude(o[2]) inner_outline(o);
  }
}

module lug() {
  back = wall - 0.4;  // into the wall, so corner lugs meet its curve
  difference() {
    hull() {
      translate([-back, 0, lug_depth]) cube([lug_depth + back, lug_w, lug_h]);
      translate([-back, 0, 0]) cube([eps, lug_w, eps]);
    }
    translate([screw_offset, lug_w / 2, lug_depth + lug_h]) insert_hole();
  }
}

function lug_places(o, side_y, end_x) = concat(
  [for (y = side_y) [o[0], y, 0]],
  [for (y = side_y) [0, y, 180]],
  [for (x = end_x) [x, 0, -90]],
  [for (x = end_x) [x, o[1], 90]]
);

function lid_screws(lugs) = [for (l = lugs) [l[0] + cos(l[2]) * screw_offset, l[1] + sin(l[2]) * screw_offset]];

module lugs(o, lugs) {
  for (l = lugs) translate([l[0], l[1], o[2] - lug_h - lug_depth]) rotate(l[2]) translate([0, -lug_w / 2, 0]) lug();
}

module inner_outline(o) {
  rrect([wall, wall], [o[0] - wall, o[1] - wall], corner_r - wall);
}

module rim(o) {
  z0 = o[2] - rim_t;
  difference() {
    hull() {
      translate([0, 0, z0 - rim_ext]) linear_extrude(eps) rrect([0, 0], [o[0], o[1]], corner_r);
      translate([0, 0, z0]) linear_extrude(rim_t) offset(r = rim_ext) rrect([0, 0], [o[0], o[1]], corner_r);
    }
    translate([0, 0, z0 - rim_ext - 1]) linear_extrude(rim_t + rim_ext + 2) inner_outline(o);
  }
}

module oring_groove(o) {
  translate([0, 0, o[2] - groove_depth]) linear_extrude(groove_depth + 1) difference() {
    offset(r = groove_land + groove_w) inner_outline(o);
    offset(r = groove_land) inner_outline(o);
  }
}

module sealed_shell(o, lugs) {
  difference() {
    union() {
      shell(o);
      rim(o);
      lugs(o, lugs);
    }
    oring_groove(o);
  }
}

// Modelled as fitted, underside at z = 0; print it flipped (see export).
module sealed_lid(o, lugs) {
  outline = [[-lug_depth, -lug_depth], [o[0] + lug_depth, o[1] + lug_depth]];
  screws = lid_screws(lugs);
  difference() {
    union() {
      hull() {
        linear_extrude(lid_t - lid_chamfer) rrect(outline[0], outline[1], lid_r);
        linear_extrude(lid_t) offset(delta = -lid_chamfer) rrect(outline[0], outline[1], lid_r);
      }
      translate([0, 0, -skirt_h]) linear_extrude(skirt_h + eps) difference() {
        offset(r = -skirt_clr) inner_outline(o);
        offset(r = -skirt_clr - skirt_t) inner_outline(o);
      }
      translate([0, 0, -lip_h]) linear_extrude(lip_h + eps) difference() {
        rrect(outline[0], outline[1], lid_r);
        offset(r = -lip_t) rrect(outline[0], outline[1], lid_r);
        for (s = screws) translate(s) square(lug_w + 2 * lip_clr, center = true);
      }
    }
    for (s = screws) translate([s[0], s[1], -1]) cylinder(d = screw_clear_d, h = lid_t + 2);
  }
}

main_lugs = lug_places(outer, [lug_side_y], lug_end_x);

module at_board_holes(z) {
  for (h = board_holes) translate([board_pos[0] + h[0], board_pos[1] + h[1], z]) children();
}

module battery_body(clr = 0) {
  translate([battery_pos[0] - clr, battery_pos[1], battery_z + battery[1] / 2])
    rotate([0, 90, 0]) cylinder(d = battery[1] + 2 * clr, h = battery[0] + 2 * clr);
}

module cradle() {
  len = battery[0] + 2 * battery_clr + 2 * cradle_stop;
  translate([0, 0, -eps]) difference() {
    translate([battery_pos[0] - battery_clr - cradle_stop, battery_pos[1] - cradle_w / 2, 0])
      cube([len, cradle_w, cradle_h]);
    battery_body(battery_clr);
    translate([battery_pos[0] + (battery[0] - tie_channel[0]) / 2, battery_pos[1] - cradle_w, 0])
      cube([tie_channel[0], 2 * cradle_w, tie_channel[1]]);
  }
}

module silica_tray() {
  translate(silica_pos) difference() {
    cube(silica);
    translate([guide_t, guide_t, -eps]) cube([silica[0] - 2 * guide_t, silica[1] - 2 * guide_t, silica[2] + 1]);
  }
}

module box() {
  difference() {
    union() {
      sealed_shell(outer, main_lugs);
      to_inner() translate([0, 0, -eps]) {
        at_board_holes(0) cylinder(d1 = post_base_d, d2 = post_d, h = board_z + eps);
        cradle();
        silica_tray();
      }
      for (p = foot_pos) translate([p[0], p[1], floor_t - eps]) cylinder(d = foot_boss_d, h = foot_boss_h);
    }
    to_inner() at_board_holes(board_z) insert_hole();
    for (g = glands) wall_port([g[1], gland_wall_y, gland_z], -90, g[2][0]);
    wall_port([0, vent_y, vent_z], 180, vent_d);
    for (p = foot_pos)
      translate([p[0], p[1], -eps]) cylinder(d = foot_hole_d, h = floor_t + foot_boss_h - 1);
  }
}

module lid() sealed_lid(outer, main_lugs);

module foot() {
  cylinder(d = foot_d, h = foot_h);
  cylinder(d = foot_peg_d, h = foot_h + foot_peg_h);
}

/* ---------- For other models ---------- */

// Box with lid and feet fitted, standing on z = 0.
module main_box_fitted() {
  translate([0, 0, foot_h]) {
    box();
    translate([0, 0, outer[2]]) lid();
    for (p = foot_pos) translate([p[0], p[1], -foot_h]) foot();
  }
}

function main_box_size() = [outer[0], outer[1], foot_h + outer[2] + lid_t];
// Corners of the box with the lid's lip and lugs, in main_box_fitted() coordinates.
function main_box_bounds() = [[-lug_depth, -lug_depth, 0], [outer[0] + lug_depth, outer[1] + lug_depth, main_box_size()[2]]];
// Centre of the load cell cable's gland, in main_box_fitted() coordinates
function main_box_load_cell_gland() = [glands[2][1], gland_wall_y, foot_h + gland_z];

function case_wall() = wall;
function case_inner_r() = corner_r - wall;
function case_floor() = floor_t;
// Hole, locknut across corners
function pg7_gland() = pg7;
function pg9_gland() = pg9;
function gland_reach() = gland_out;
function case_vent_d() = vent_d;
function lid_thickness() = lid_t;
function lug_drop() = lug_depth + lug_h;

/* ---------- What goes in the box ---------- */

module at_board() {
  to_inner() translate([board_pos[0], board_pos[1], board_z]) children();
}

module at_terminal(t) {
  translate([t[1][0], t[1][1], board_t]) rotate(t[2]) children();
}

module board_model() {
  color("seagreen") difference() {
    cube([board[0], board[1], board_t]);
    for (h = board_holes) translate([h[0], h[1], -1]) cylinder(d = 3.2, h = board_t + 2);
  }
  color("dimgray") translate([module_centre[0] - module_size[0] / 2, module_centre[1] - module_size[1] / 2, board_t]) {
    cube([module_size[0], module_size[1], antenna[2]]);
    cube([module_size[0], module_size[1] - antenna[1], module_size[2]]);
  }
  color("silver") {
    for (p = board_parts) translate([p[0][0], p[0][1], board_t]) cube(p[1]);
    for (g = ground_loops) translate([g[1][0], g[1][1], -tail]) cylinder(d = 1.2, h = tail + board_t + 5);
  }
  for (t = terminals) at_terminal(t) {
    c = connector(t[4], t[3]);
    span = (t[3] - 1) * t[4];
    color("green") translate([-c[2], -c[0], 0]) cube([span + 2 * c[2], c[0] + c[1], c[3]]);
    color("silver") for (i = [0 : t[3] - 1]) translate([i * t[4], 0, -board_t - tail]) cylinder(d = 1, h = tail + 1);
  }
}

// KiCad's parts, with anything on top of the board moved to its real thickness
module kicad_boxes(parts, layout_t, real_t) {
  function shift(p) = [p[0], p[1], p[2] + (p[2] > layout_t / 2 ? real_t - layout_t : 0)];
  for (p = parts) translate(shift(p[0])) cube(shift(p[1]) - shift(p[0]));
}

module board_in_box() {
  at_board() {
    board_model();
    kicad_boxes(kicad_parts, layout_t, board_t);
  }
}

// Space in front of a header, from its face out to depth
module header_front(t, depth, z0, z1) {
  c = connector(t[4], t[3]);
  at_board() at_terminal(t) translate([((t[3] - 1) * t[4] - c[4]) / 2, -c[0] - eps - depth, z0]) cube([c[4], depth, z1 - z0]);
}

module plug(t) {
  c = connector(t[4], t[3]);
  color("limegreen") header_front(t, c[5], c[7], c[8]);
}

// Everything a plug passes through as it's pulled straight out of its header, then up out of the box
module plug_path(t) {
  c = connector(t[4], t[3]);
  header_front(t, c[5] + c[6] + 1, c[7], outer[2]);
}

module battery_in_box() {
  to_inner() battery_body();
}

// Taped halfway up the battery's side, where the cradle and the board leave room
module thermistor_beads() {
  to_inner() for (s = [-1, 1])
    translate([battery_pos[0] + battery[0] / 2 + s * bead_x, battery_pos[1] - battery[1] / 2 - bead_d / 2 - eps, battery_z + battery[1] / 2])
      sphere(d = bead_d);
}

module cable_tie() {
  x = battery_pos[0] + (battery[0] - tie[0]) / 2;
  module loop() hull() {
    translate([battery_pos[1], battery_z + battery[1] / 2]) circle(d = battery[1] + eps);
    translate([battery_pos[1] - cradle_w / 2 - eps, 0.5 + tie[1]]) square([cradle_w + 2 * eps, cradle_h - tie[1]]);
  }
  to_inner() {
    translate([x, 0, 0]) rotate([90, 0, 90]) linear_extrude(tie[0]) difference() {
      offset(delta = tie[1]) loop();
      loop();
    }
    translate([x - (tie_head[0] - tie[0]) / 2, battery_pos[1] + cradle_w / 2 + tie[1], cradle_h]) cube(tie_head);
  }
}

module silica_sachet() {
  to_inner() translate([silica_pos[0] + guide_t + 0.5, silica_pos[1] + guide_t + 0.5, eps])
    cube([silica[0] - 2 * guide_t - 1, silica[1] - 2 * guide_t - 1, sachet_h]);
}

module fitting(p, a, d, nut, inside, outside) {
  translate(p) rotate(a) rotate([0, 90, 0]) {
    translate([0, 0, eps]) cylinder(d = nut, h = outside);
    translate([0, 0, -wall - inside[1]]) cylinder(d = d - 0.3, h = wall + inside[1] + 2 * eps);
    translate([0, 0, -wall - inside[0] - eps]) cylinder(d = nut, h = inside[0]);
  }
}

module gland(g) fitting([g[1], gland_wall_y, gland_z], -90, g[2][0], g[2][1], gland_in, gland_out);
module vent() fitting([0, vent_y, vent_z], 180, vent_d, vent_nut, [4, 8], 8);

// Underside of the head at the origin
module screw() {
  translate([0, 0, eps]) cylinder(d = screw_head[0], h = screw_head[1]);
  translate([0, 0, -screw_len]) cylinder(d = screw_d, h = screw_len + 2 * eps);
}

module board_screws() {
  to_inner() at_board_holes(board_z + board_t) screw();
}

module fitted_lid() {
  translate([0, 0, outer[2] + eps]) lid();
}

/* ---------- Checks ---------- */

// Distance between two boxes given as [low corner, high corner]
function gap(a, b) = norm([for (i = [0 : 2]) max(0, a[0][i] - b[1][i], b[0][i] - a[1][i])]);
function screw_box(p) = let(r = screw_head[0] / 2) [p - [r, r, screw_len], p + [r, r, screw_head[1]]];
function above_floor(p) = p + [wall, wall, floor_t];

antenna_clear = 15;
antenna_min = above_floor([
  board_pos[0] + module_centre[0] - antenna[0] / 2,
  board_pos[1] + module_centre[1] + module_size[1] / 2 - antenna[1],
  board_z + board_t
]);
antenna_box = [antenna_min, antenna_min + antenna];
battery_box = [
  above_floor([battery_pos[0], battery_pos[1] - battery[1] / 2, battery_z]),
  above_floor([battery_pos[0] + battery[0], battery_pos[1] + battery[1] / 2, battery_z + battery[1]])
];
screw_boxes = concat(
  [for (h = board_holes) screw_box(above_floor([board_pos[0] + h[0], board_pos[1] + h[1], board_z + board_t]))],
  [for (s = lid_screws(main_lugs)) screw_box([s[0], s[1], outer[2] + lid_t])]
);
screw_gap = min([for (s = screw_boxes) gap(antenna_box, s)]);
echo(str("Antenna to battery: ", gap(antenna_box, battery_box), " mm, to the nearest screw: ", screw_gap, " mm"));
assert(gap(antenna_box, battery_box) >= antenna_clear, "the battery is too close to the antenna");
assert(screw_gap >= antenna_clear, "a screw is too close to the antenna");

assert(min(board_pos) >= 30, "a terminal edge is too close to its wall");
assert(outer[0] > outer[1], "the glands aren't in a long wall");
for (i = [0 : len(glands) - 1]) {
  t = bottom_terminals[i];
  assert(abs(glands[i][1] - terminal_x(t)) <= 10, str("a gland isn't beside its terminal, ", t[0]));
  if (i > 0) assert(glands[i][1] - glands[i - 1][1] >= (glands[i][2][1] + glands[i - 1][2][1]) / 2 + 2, "two glands are too close");
}

module clashes() {
  for (i = [0 : 1 : $children - 2], j = [i + 1 : 1 : $children - 1]) intersection() {
    children(i);
    children(j);
  }
}

module fit() {
  echo(kicad = [
    ["outline", board],
    ["thickness", layout_t],
    ["holes", board_holes],
    ["module", module_centre],
    each ground_loops,
    for (t = terminals) [t[0], [for (i = [0 : t[3] - 1]) t[1] + i * t[4] * [cos(t[2]), sin(t[2])]]]
  ]);
  clashes() {
    box();
    fitted_lid();
    board_in_box();
    for (t = terminals) plug(t);
    battery_in_box();
    thermistor_beads();
    cable_tie();
    silica_sachet();
    for (g = glands) gland(g);
    vent();
    board_screws();
    for (s = lid_screws(main_lugs)) translate([s[0], s[1], outer[2] + lid_t + eps]) screw();
  }
  for (i = [0 : len(terminals) - 1]) intersection() {
    plug_path(terminals[i]);
    for (j = [0 : len(terminals) - 1]) if (j != i) plug(terminals[j]);
  }
  intersection() {
    for (t = terminals) plug_path(t);
    union() {
      box();
      board_in_box();
      board_screws();
      battery_in_box();
      thermistor_beads();
      silica_sachet();
      for (g = glands) gland(g);
      vent();
    }
  }
}

/* ---------- Output ---------- */

module label(t, size = 5) {
  color("black") linear_extrude(0.2) text(t, size = size, halign = "center", valign = "center");
}

// Colour only shows in preview (F5 / PNG export without --render).
module contents(lift = 0) {
  color("royalblue") battery_in_box();
  color("firebrick") thermistor_beads();
  color("black") cable_tie();
  color("white") silica_sachet();
  color("dimgray") {
    for (g = glands) gland(g);
    vent();
  }
  translate([0, 0, lift]) {
    board_in_box();
    for (t = terminals) plug(t);
    color("silver") translate([0, 0, lift / 3]) board_screws();
  }
}

module gland_labels() {
  for (g = glands) translate([g[1], -gland_out - 6, gland_z]) label(g[0]);
}

module layout() {
  box();
  contents();
  gland_labels();
}

// Cross-section through a wall, rim at y = 0: uncompressed O-ring overlapping the flush lid shows the squeeze.
module seal_section() {
  y = outer[1] / 2 + 20;
  module cut() projection(cut = true) translate([0, 0, -y]) rotate([-90, 0, 0]) mirror([0, 1, 0]) children();
  color("steelblue") cut() translate([0, 0, -outer[2]]) box();
  color("orange") cut() lid();
  color("black", 0.7) translate([wall - groove_offset, -groove_depth + oring_d / 2]) circle(d = oring_d);
}

if (part == "box") box();
else if (part == "lid") translate([0, 0, lid_t]) mirror([0, 0, 1]) lid();
else if (part == "foot") foot();
else if (part == "layout") layout();
else if (part == "seal_section") seal_section();
else if (part == "fit") fit();
else if (part == "assembly") {
  box();
  contents(55);
  translate([0, 0, outer[2] + 120]) lid();
  for (p = foot_pos) translate([p[0], p[1], -foot_h - 10]) foot();
}
