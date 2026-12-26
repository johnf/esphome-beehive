// Parts that hold the hive board on the centre top bars. Export one part at a time, e.g.
//   openscad -D 'part="cap"' -o stl/cap.stl hive-parts.scad
// Parts: cap, mesh_frame, cable_clip, notch_keeper, notch_blank
// Views: assembly, underside, section, hive
// Check: fit, run by script/check-hive-parts.py

use <beehive-case.scad>

part = "assembly";
kicad_parts = [];           // [low corner, high corner] of each part on the board, from the check's KiCad export

$fn = 48;
eps = 0.01;

/* ---------- Hive ---------- */

// z = 0 is the tops of the top bars, which the board lies on
hive_wall = 22;
hive_inner = [362, 465];
rebate_w = 10;
top_space = 6.4;            // rim above the tops of the top bars
top_space_min = 5;          // the smallest expected, so the most the cap may stand up
bar = [25, 482, 16];
lug = [19, 10];             // length, height
bar_pitch = 35;
rebate_h = lug[1] + top_space;
gap = bar_pitch - bar[0];
gap_min = 8;                // between 27 mm top bars
excluder_t = 2;

/* ---------- Hive board ---------- */

// Measured from the bottom left corner, seen from above with the cable leaving at the bottom.
// script/check-hive-parts.py compares these with kicad/hive.
board = [40, 30];
layout_t = 1.6;
board_t = layout_t;         // the real board's, once measured
real_len = board[1];        // the real board's, once measured, from the cable edge to the far edge
sound_hole = [20, 18];
cable_pads = [for (i = [0 : 7]) [16.85 + 0.9 * i, i % 2 == 0 ? 9 : 11]];
tie_slots = [[16.8, 3], [23.2, 3]];
tie_slot = [1.5, 3];
// Centre, then outer size with the datasheet's tallest height
esd_arrays = [[[12.5, 10], [2.9, 2.8, 1.45]], [[27.5, 11], [2.8, 2.9, 1.45]]];
microphone = [[20, 18.68], [3, 4, 1.3]];
sht40 = [[20, 25.8], [1.6, 1.6, 0.73]];
air_slots = [[18.1, 25.8], [21.9, 25.8]];
air_slot = [1.2, 4];
air_path = 0.5;             // clear width wanted straight up through the mesh and each slot

solder_t = 0.1;             // lifts a part off the board
vent = [6, 0.5];            // the acoustic vent, with room for the 6 mm size and an off-centre one
joint_h = 1.4;              // longest wire end above the board
jacket_d = 5.5;
wire_d = 1;
tie = [2.5, 1.1];
tie_head = [4.6, 4.6, 3.5];

/* ---------- Cap ---------- */

parts_h = 1.6;              // allowed for the parts and their solder
cap_top = 1;
cap_h = board_t + parts_h + cap_top;
cap_wall = 1.6;
cap_clr = 0.3;
cap_r = 1.5;
cavity = cap_h - cap_top;
under_w = 7.5;              // everything that hangs in the gap is narrower than gap_min

// 45° hooks under the board's edges, in the gap: a wide one at the closed end, and one each side of the cable
hook_h = 1.2;
far_hook = 1;
near_hold = 0.15;           // reach under a board pushed to the far end; the near edge snaps past it
near_hook = near_hold + 2 * cap_clr + board[1] - real_len;
near_hook_w = 0.85;

// Dovetail slot past the closed end of the cap, for the mesh frame
slot_y = board[1] + cap_clr + cap_wall;
slot_len = 10;
socket_w = 15;
frame_clr = 0.2;

/* ---------- Mesh frame ---------- */

frame_w = 7.4;
frame_wall = 1.2;
frame_y = 13;               // clears the cable's wires
frame_top = -1.4;           // clear of the vent, and too narrow a gap for a bee
frame_bottom = -4;
mesh_t = 0.8;
mesh_rib = 0.6;
mesh_pitch = 2.6;           // a third of the distance from the microphone to the SHT40, so there are openings below the sound hole and the slots
chamber_end = 31;
tongue_land = 0.4;
tongue_flare = 1;
tongue_h = 1.8;
arm_slit = [1.8, 0.6];      // from the centre line, width; thinner arms stick poorly to the bed
arm_y = slot_y + 0.8;
catch = 0.4;                // each arm's bump, less frame_clr when it passes the slot's side
catch_y = slot_y + 8.5;
grip = 2.4;                 // arms sticking out past the cap, to squeeze

/* ---------- Cable clip ---------- */

clip_strip = [30, 8, 1.2];
cable_drop = 4;             // the cable's centre below the tops of the top bars
clip_bore = jacket_d + 0.4;
clip_ring_wall = 0.9;
clip_opening = jacket_d - 1.1;

/* ---------- Notch parts ---------- */

notch = [7, 14];            // width, depth to the bottom of the U
notch_clr = 0.3;
notch_gap = 0.1;            // blank to the bottom of the notch, so it's never proud of the rim
keeper_gap = 0.2;           // keeper to the cable, for the same reason
keeper_leg = 0.84;
flange = [16, 17, 2];

/* ---------- Derived ---------- */

centre_x = board[0] / 2;
back_inside = (board[1] - hive_inner[1]) / 2;
notch_inside = back_inside - rebate_w;
back_outside = back_inside - hive_wall;
clip_y = back_inside / 2;
notch_cable = -notch[1] + jacket_d / 2;               // cable's centre below the rim
notch_plug = [notch[0] - notch_clr, hive_wall - rebate_w];
top_parts = concat(esd_arrays, [microphone, sht40]);

/* ---------- Helpers ---------- */

module box_at(p, s, z) {
  translate([p[0] - s[0] / 2, p[1] - s[1] / 2, z]) cube(s);
}

// Extrudes a profile drawn in x and z along +y
module along_y(y, len) {
  translate([0, y + len, 0]) rotate([90, 0, 0]) linear_extrude(len) children();
}

/* ---------- Parts ---------- */

module tongue_profile(clr = 0, bump = 0) {
  w = frame_w / 2 + clr + bump;
  top = tongue_h + clr;
  translate([centre_x, 0]) polygon([
    [-w, -eps], [w, -eps], [w, tongue_land], [w + tongue_flare, tongue_land + tongue_flare], [w + tongue_flare, top],
    [-w - tongue_flare, top], [-w - tongue_flare, tongue_land + tongue_flare], [-w, tongue_land]
  ]);
}

module catches(clr = 0) {
  for (s = [-1, 1]) hull() {
    along_y(catch_y, eps) tongue_profile(clr, catch);
    along_y(catch_y + s * catch, eps) tongue_profile(clr);
  }
}

module hook(reach) {
  polygon([[eps - cap_wall, eps], [0, eps], [reach, -reach], [reach, -hook_h], [-cap_wall / 2, -hook_h], [eps - cap_wall, -hook_h / 2]]);
}

module hook_at(x, w, reach, end) {
  translate([x, end ? board[1] + cap_clr : -cap_clr, 0]) mirror([0, end ? 1 : 0, 0])
    rotate([90, 0, 90]) linear_extrude(w) hook(reach);
}

module cap_body() {
  o = cap_clr + cap_wall;
  difference() {
    union() {
      linear_extrude(cap_h) rrect([-o, -o], [board[0] + o, board[1] + o], cap_r);
      linear_extrude(cap_h)
        rrect([centre_x - socket_w / 2, board[1]], [centre_x + socket_w / 2, slot_y + slot_len], cap_r);
    }
    translate([-cap_clr, -cap_clr, -1]) cube([board[0] + 2 * cap_clr, board[1] + 2 * cap_clr, cavity + 1]);
  }
}

module cap() {
  difference() {
    cap_body();
    along_y(slot_y, slot_len + 1) tongue_profile(frame_clr);
    translate([0, 0, -eps]) catches(frame_clr);
  }
  hook_at(centre_x - under_w / 2, under_w, far_hook, true);
  hook_at(centre_x - under_w / 2, near_hook_w, near_hook, false);
  hook_at(centre_x + under_w / 2 - near_hook_w, near_hook_w, near_hook, false);
}

module mesh() {
  inside = [centre_x - frame_w / 2 + frame_wall, frame_y + frame_wall];
  size = [frame_w - 2 * frame_wall, chamber_end - inside[1]];
  opening = mesh_pitch - mesh_rib;
  intersection() {
    translate(inside) square(size);
    for (i = [-1 : 1], j = [-2 : 5])
      translate([sound_hole[0] + i * mesh_pitch, sound_hole[1] + j * mesh_pitch]) square(opening, center = true);
  }
}

module mesh_frame(caught = true) {
  end = slot_y + slot_len;
  x0 = centre_x - frame_w / 2;
  difference() {
    union() {
      translate([x0, frame_y, frame_bottom]) cube([frame_w, end + grip - frame_y, frame_top - frame_bottom]);
      translate([x0, slot_y + 0.1, frame_bottom]) cube([frame_w, end + grip - slot_y - 0.1, -frame_bottom]);
      along_y(slot_y + 0.1, slot_len - 0.1) tongue_profile();
      if (caught) catches();
    }
    translate([x0 + frame_wall, frame_y + frame_wall, frame_bottom + mesh_t])
      cube([frame_w - 2 * frame_wall, chamber_end - frame_y - frame_wall, 10]);
    translate([0, 0, frame_bottom - 1]) linear_extrude(mesh_t + 2) mesh();
    for (s = [0, 1]) translate([centre_x, 0, 0]) mirror([s, 0, 0])
      translate([arm_slit[0], arm_y, frame_bottom - 1]) cube([arm_slit[1], 20, 10]);
    translate([centre_x - arm_slit[0] - eps, end - 0.1, frame_bottom - 1]) cube([2 * arm_slit[0] + 2 * eps, 10, 10]);
  }
}

// Centred on the gap, lying on the top bars
module cable_clip() {
  ring_d = clip_bore + 2 * clip_ring_wall;
  translate([0, clip_strip[1] / 2, 0]) rotate([90, 0, 0]) linear_extrude(clip_strip[1]) {
    translate([-clip_strip[0] / 2, 0]) square([clip_strip[0], clip_strip[2]]);
    difference() {
      union() {
        translate([0, -cable_drop]) circle(d = ring_d);
        translate([-ring_d / 2, -cable_drop]) square([ring_d, cable_drop + eps]);
      }
      translate([0, -cable_drop]) circle(d = clip_bore);
      translate([-clip_opening / 2, -cable_drop - ring_d]) square([clip_opening, ring_d]);
    }
  }
}

module notch_shape(w, depth) {
  translate([0, -depth + w / 2]) circle(d = w);
  translate([-w / 2, -depth + w / 2]) square([w, depth - w / 2]);
}

module notch_flange() {
  translate([-flange[0] / 2, -flange[1], -flange[2]]) cube(flange + [0, 0, eps]);
}

// Both notch parts: rim at y = 0, outside face of the hive at z = 0, flange below it
module notch_blank() {
  linear_extrude(notch_plug[1]) notch_shape(notch_plug[0], notch[1] - notch_gap);
  notch_flange();
}

module notch_keeper() {
  r = jacket_d / 2 + keeper_gap;
  half = notch_plug[0] / 2;
  // As deep as its legs stay thick enough, and never into the notch's round bottom
  bottom = max(notch[0] / 2 - notch[1], notch_cable + sqrt(max(0, pow(r, 2) - pow(half - keeper_leg, 2))));
  difference() {
    union() {
      linear_extrude(notch_plug[1]) translate([-half, bottom]) square([notch_plug[0], -bottom]);
      notch_flange();
    }
    translate([0, 0, -flange[2] - 1]) linear_extrude(notch_plug[1] + flange[2] + 2) {
      translate([0, notch_cable]) circle(r = r);
      translate([-r, notch_cable - flange[1]]) square([2 * r, flange[1]]);
    }
  }
}

module in_notch() {
  translate([centre_x, back_outside - 2 * eps, top_space]) rotate([90, 0, 180]) children();
}

/* ---------- What the parts fit round ---------- */

module slots(centres, size) {
  for (c = centres) translate([c[0], c[1], -1]) linear_extrude(board_t + 2) hull()
    for (d = [-1, 1]) translate([0, d * (size[1] - size[0]) / 2]) circle(d = size[0]);
}

module board_model() {
  color("seagreen") difference() {
    cube([board[0], board[1], board_t]);
    translate(sound_hole) translate([0, 0, -1]) cylinder(d = 0.8, h = board_t + 2);
    slots(tie_slots, tie_slot);
    slots(air_slots, air_slot);
  }
  color("dimgray") for (p = top_parts) box_at(p[0], p[1] + [0, 0, solder_t + eps], board_t - eps);
  color("silver") for (p = cable_pads) translate([p[0], p[1], 0]) cylinder(d = 1.3, h = board_t + joint_h);
}

module hive_board() {
  board_model();
  color("dimgray") kicad_boxes(kicad_parts, layout_t, board_t);
}

module acoustic_vent() {
  translate(sound_hole) translate([0, 0, -vent[1] - eps]) difference() {
    cylinder(d = vent[0], h = vent[1]);
    translate([0, 0, -1]) cylinder(d = 2.4, h = vent[1] + 2);
  }
}

module jacket(points) {
  for (i = [0 : len(points) - 2]) hull() for (p = [points[i], points[i + 1]])
    translate(p) rotate([90, 0, 0]) cylinder(d = jacket_d, h = eps, $fn = 48);
}

module hive_cable() {
  under_board = -jacket_d / 2 - eps;
  at_notch = top_space + notch_cable + eps;
  color("steelblue") jacket([
    [centre_x, 5.5, under_board], [centre_x, -3, under_board],
    [centre_x, clip_y + 10, -cable_drop], [centre_x, clip_y - 10, -cable_drop],
    [centre_x, notch_inside + 5, at_notch], [centre_x, back_outside - 8, at_notch]
  ]);
  color("orange") for (i = [0 : 7]) {
    p = cable_pads[i];
    wire([
      [centre_x + (i - 3.5) * 0.45, 5.4, -jacket_d / 2], [p[0], p[1] - 1, -1.8], [p[0], p[1], -wire_d / 2 - eps]
    ], wire_d, 16);
  }
}

module cable_tie() {
  y = tie_slots[0][1];
  clr = 0.03;
  // Up through the slots, or outside a jacket wider than they are
  half = max(jacket_d / 2 + clr, (tie_slots[1][0] - tie_slots[0][0] - tie[1]) / 2);
  module inside() {
    translate([0, -jacket_d / 2]) circle(d = jacket_d + 2 * clr);
    translate([-half, -jacket_d / 2]) square([2 * half, jacket_d / 2 + board_t + clr]);
  }
  module strap(width, thickness) translate([centre_x, 0, 0]) along_y(y - width / 2, width) difference() {
    offset(delta = thickness) inside();
    inside();
  }
  color("black") {
    strap(tie[0] - 0.6, tie[1]);
    strap(tie[0], tie[1] - 0.3);     // its edges are rounded
    box_at([centre_x, y], tie_head, -jacket_d - tie_head[2] - 2 * clr);
  }
}

module top_bars(gap, count = 2) {
  for (s = [-1, 1], i = [0 : count / 2 - 1])
    translate([centre_x + s * (gap / 2 + bar[0] / 2 + i * bar_pitch) - bar[0] / 2, (board[1] - bar[1]) / 2, -eps]) {
      translate([0, 0, -lug[1] + 2 * eps]) cube([bar[0], bar[1], lug[1] - 2 * eps]);
      translate([0, lug[0], -bar[2]]) cube([bar[0], bar[1] - 2 * lug[0], bar[2]]);
    }
}

module back_wall(w) {
  difference() {
    translate([centre_x - w / 2, back_outside, top_space - 40]) cube([w, hive_wall, 40]);
    translate([centre_x - w, notch_inside, top_space - rebate_h]) cube([2 * w, rebate_w + 1, rebate_h + 1]);
    translate([centre_x, back_outside - 1, top_space]) rotate([90, 0, 180]) linear_extrude(hive_wall + 2) {
      notch_shape(notch[0], notch[1]);
      translate([-notch[0] / 2, -eps]) square([notch[0], 1]);
    }
  }
}

module excluder() {
  translate([centre_x - 60, back_outside, top_space + eps]) cube([120, hive_wall + 230, excluder_t]);
}

module clip_in_hive() {
  translate([centre_x, clip_y, 0]) cable_clip();
}

/* ---------- Checks ---------- */

tallest = max([for (p = top_parts) p[1][2]]);
stack_margin = parts_h - tallest - solder_t;
echo(str("Room above the tallest part: ", stack_margin, " mm"));
assert(cap_h < top_space_min, "the cap can lift the excluder off the rim");
assert(stack_margin >= 0, "the cap rests on a part");
assert(joint_h <= cavity - board_t - 0.1, "the cable's joints touch the cap");

for (w = [under_w, frame_w, clip_bore + 2 * clip_ring_wall, jacket_d + 2 * tie[1], cable_pads[7][0] - cable_pads[0][0] + wire_d])
  assert(w <= gap_min - 0.3, "something under the board is too wide for the gap");

// The board goes in far edge first, then its near edge snaps past the two near hooks
assert(near_hold > 0 && near_hold <= 0.2, "the near hooks don't hold the board, or it can't get past them");
assert(abs(real_len - board[1]) <= 0.3, "the board is too long or too short for the cap");
assert(far_hook > cap_clr + 0.3, "the far hook doesn't reach under the board");

// Tipped as far as its slot lets it, the frame stays off the vent and still keeps bees out
tip = 2 * frame_clr / slot_len;
function rise(y) = frame_clr + tip * (slot_y - y);
assert(-frame_top - rise(sound_hole[1] - vent[0] / 2) > vent[1], "the frame can press on the vent");
bee = 3;
assert(-frame_top + rise(frame_y) < bee, "a bee fits between the frame and the board");
assert(mesh_pitch - mesh_rib < bee, "a bee fits through the mesh");
assert(catch > frame_clr && catch - frame_clr < arm_slit[1], "the frame doesn't catch, or can't be released");
assert(frame_y < sound_hole[1] - vent[0] / 2 && chamber_end > board[1], "the mesh doesn't cover the sound hole and the slots");

assert(clip_strip[2] <= 1.2, "the clip's strip is too thick");
assert((clip_strip[0] - gap) / 2 >= 5, "the clip's strip doesn't reach the top bars");

module fit() {
  echo(kicad = [
    ["outline", board],
    ["thickness", layout_t],
    ["cable pads", cable_pads],
    ["tie slots", [for (s = tie_slots) concat(s, tie_slot)]],
    ["air slots", [for (s = air_slots) concat(s, air_slot)]],
    ["sound hole", sound_hole],
    ["ESD arrays", [for (p = esd_arrays) p[0]]],
    ["microphone", microphone[0]],
    ["SHT40", sht40[0]]
  ]);
  clashes() {
    cap();
    mesh_frame();
    hive_board();
    acoustic_vent();
    hive_cable();
    cable_tie();
    top_bars(gap_min);
    clip_in_hive();
    in_notch() notch_keeper();
    back_wall(60);
    excluder();
    translate([-20, -20, cap_h + eps]) cube([80, 80, 1]);
  }
  clashes() {
    in_notch() notch_blank();
    back_wall(60);
    excluder();
  }
  // The notch parts fill the notch at the rim
  difference() {
    in_notch() translate([eps - notch_plug[0] / 2, -1, eps])
      cube([notch_plug[0] - 2 * eps, 1 - notch_gap - eps, notch_plug[1] - 2 * eps]);
    intersection() {
      in_notch() notch_blank();
      in_notch() notch_keeper();
    }
  }
  // Air straight up through the mesh to the microphone, and through the slots to the SHT40
  intersection() {
    union() {
      translate(sound_hole) translate([0, 0, frame_bottom - 1]) cylinder(d = 0.8, h = -frame_bottom + 1 - eps);
      for (s = air_slots) translate([s[0], s[1], frame_bottom - 1]) cylinder(d = air_path, h = cavity - frame_bottom + 1 - eps);
    }
    union() {
      cap();
      mesh_frame();
      hive_board();
      acoustic_vent();
    }
  }
  // The frame slides out with the board still in the cap; only its catches touch, and they spring in
  for (out = [0 : 0.5 : slot_len + 2]) intersection() {
    translate([0, out, 0]) mesh_frame(caught = false);
    union() {
      cap();
      hive_board();
      acoustic_vent();
      hive_cable();
      cable_tie();
    }
  }
}

/* ---------- Output ---------- */

module cap_unit(lift = 0) {
  translate([0, 0, lift]) color("orange") cap();
  hive_board();
  color("white") translate([0, 0, -lift / 6]) acoustic_vent();
  translate([0, lift, -lift]) color("khaki") mesh_frame();
}

module cable_end() {
  intersection() {
    union() {
      hive_cable();
      cable_tie();
    }
    translate([-50, -40, -50]) cube(100);
  }
}

module section_cut() {
  color("orange") slice() cap();
  color("khaki") slice() mesh_frame();
  color("seagreen") slice() hive_board();
  color("white") slice() acoustic_vent();
  color("steelblue") slice() hive_cable();
  color("black") slice() cable_tie();
  color("dimgray") slice() for (p = top_parts) translate([0, 0, eps]) box_at(p[0], p[1], board_t + solder_t);
}

// Along the gap, through the microphone and the SHT40
module slice() {
  projection(cut = true) rotate(a = -120, v = [1, 1, 1]) translate([-centre_x, 0, 0]) children();
}

module hive() {
  color("burlywood") top_bars(gap, 4);
  color("tan") back_wall(160);
  cap_unit();
  hive_cable();
  cable_tie();
  color("orange") {
    clip_in_hive();
    in_notch() notch_keeper();
  }
  color("khaki") translate([50, 0, 0]) in_notch() translate([0, 25, 0]) notch_blank();
}

if (part == "cap") translate([0, 0, cap_h]) rotate([180, 0, 0]) cap();
else if (part == "mesh_frame") translate([0, 0, -frame_bottom]) mesh_frame();
else if (part == "cable_clip") translate([0, 0, clip_strip[2]]) rotate([180, 0, 0]) cable_clip();
else if (part == "notch_keeper") translate([0, 0, flange[2]]) notch_keeper();
else if (part == "notch_blank") translate([0, 0, flange[2]]) notch_blank();
else if (part == "fit") fit();
else if (part == "section") section_cut();
else if (part == "hive") hive();
else if (part == "assembly") {
  cap_unit(24);
  cable_end();
} else if (part == "underside") {
  cap_unit();
  cable_end();
}
