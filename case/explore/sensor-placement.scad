// Hive sensor placement options on an Australian 10-frame full-depth Langstroth
// brood box, and printable mock-ups to try them in a real box.
//   openscad -D 'option="carrier"' -D 'view="inspect2"' -o x.png sensor-placement.scad
//   openscad -D 'part="carrier"' -o stl/carrier.stl sensor-placement.scad
// Options: floor, tab, blade_slot, blade_hole, excluder_pod, carrier
// Views: overview, section, wall, inspect1, inspect2, inspect3
// Parts: carrier, board_dummy, cable_bridge, notch_keeper, notch_blank, and for
//   options not chosen tab_dummy, blade_tip, blade_head, tip_guard, cover_slot,
//   cover_hole, grommet, park_clip
// The hive is built from clipped cubes so section faces keep their colour.

option = "carrier";
view = "overview";
part = "none";

$fn = 48;
big = 2000;
eps = 0.01;

wall = 22;
inner = [362, 465];
box_h = 243;
outer = [inner[0] + 2 * wall, inner[1] + 2 * wall];
rebate_w = 10;
back_face = inner[1] + wall;

top_space = 6.4;
tb_top = box_h - top_space;
tb = [25, 482, 16];
lug_t = 10;
lug_len = 19;
rebate_floor = tb_top - lug_t;
pitch = 35;
frames = 10;
frame_depth = 232;
end_bar_t = 10;
end_bar_w = 25;
shoulder_h = 60;
bottom_bar = [25, 10];
comb_t = 24;

centre_x = inner[0] / 2;
centre_y = inner[1] / 2;
function frame_x(i) = centre_x + (i - (frames - 1) / 2) * pitch;
gap_x = centre_x;

flat_excluder = [410, 510, 2];
slot = 4.2;
slot_pitch = 8;
framed_excluder_t = 11;
framed_rim_w = 20;
grid_t = 2;

blade_option = option == "blade_slot" || option == "blade_hole";
step = view == "inspect1" ? 1 : view == "inspect2" ? 2 : view == "inspect3" ? 3 : 0;
exploded = view == "overview" ? 140 : 0;
show_upper = view == "section" || view == "wall";
excluder_off = (step > 0) && !(option == "blade_hole" && step < 3);
lifted_frame = step == 3 || (step == 2 && (option == "excluder_pod"));

wood = "BurlyWood";
frame_wood = "Tan";
comb = [0.85, 0.65, 0.13, 0.55];
steel = view == "overview" ? [0.44, 0.5, 0.56, 0.55] : "SlateGray";
pcb = "DarkGreen";
printed = "OrangeRed";
cable = "DimGray";
metal = "Silver";
mesh = [0.25, 0.25, 0.25];

ribbon_x = frame_x(5);
wall_cut_x = option == "tab" ? ribbon_x + 1 : option == "carrier" ? gap_x + 3.5 : gap_x + 0.4;
clip_lo = view == "section" ? [-big, centre_y, -big] : [-big, -big, -big];
clip_hi = view == "wall" ? [wall_cut_x, big, big] : [big, big, big];

module bx(p, s) {
  lo = [for (i = [0:2]) max(p[i], clip_lo[i])];
  hi = [for (i = [0:2]) min(p[i] + s[i], clip_hi[i])];
  if (hi[0] > lo[0] && hi[1] > lo[1] && hi[2] > lo[2]) translate(lo) cube(hi - lo);
}

module clipped(c) {
  inset = [0, view == "section" ? 0.1 : 0, 0];
  color(c) intersection() {
    children();
    translate(clip_lo + inset) cube(clip_hi - clip_lo - inset - [view == "wall" ? 0.1 : 0, 0, 0]);
  }
}

// Hive

module box() {
  lip_y = inner[1] + rebate_w;
  lip = wall - rebate_w;
  color(wood) {
    bx([-wall, -wall, 0], [wall, outer[1], box_h]);
    bx([inner[0], -wall, 0], [wall, outer[1], box_h]);
    bx([0, -wall, 0], [inner[0], lip, box_h]);
    bx([0, -rebate_w, 0], [inner[0], rebate_w, rebate_floor]);
    bx([0, inner[1], 0], [inner[0], rebate_w, rebate_floor]);
    if (option == "blade_slot") {
      bx([0, lip_y, 0], [gap_x - slot_w / 2, lip, box_h]);
      bx([gap_x + slot_w / 2, lip_y, 0], [inner[0] - gap_x - slot_w / 2, lip, box_h]);
      bx([gap_x - slot_w / 2, lip_y, 0], [slot_w, lip, blade_z - 0.5]);
    } else if (option == "blade_hole") {
      hw = hole_d / 2;
      bx([0, lip_y, 0], [gap_x - hw, lip, box_h]);
      bx([gap_x + hw, lip_y, 0], [inner[0] - gap_x - hw, lip, box_h]);
      bx([gap_x - hw, lip_y, 0], [hole_d, lip, hole_z - hw]);
      bx([gap_x - hw, lip_y, hole_z + hw], [hole_d, lip, box_h - hole_z - hw]);
    } else if (option == "carrier") {
      hw = notch_w / 2;
      bx([0, lip_y, 0], [gap_x - hw, lip, box_h]);
      bx([gap_x + hw, lip_y, 0], [inner[0] - gap_x - hw, lip, box_h]);
      bx([gap_x - hw, lip_y, 0], [notch_w, lip, notch_bottom]);
    } else bx([0, lip_y, 0], [inner[0], lip, box_h]);
  }
}

module frame(i) {
  x = frame_x(i);
  y0 = (inner[1] - tb[1]) / 2;
  bottom = tb_top - frame_depth;
  color(frame_wood) {
    bx([x - tb[0] / 2, y0 + lug_len, tb_top - tb[2]], [tb[0], tb[1] - 2 * lug_len, tb[2]]);
    for (y = [y0, y0 + tb[1] - lug_len]) bx([x - tb[0] / 2, y, rebate_floor], [tb[0], lug_len, lug_t]);
    for (y = [1, inner[1] - end_bar_t - 1]) {
      bx([x - end_bar_w / 2, y, bottom], [end_bar_w, end_bar_t, frame_depth - tb[2]]);
      bx([x - pitch / 2 + 0.3, y, tb_top - tb[2] - shoulder_h], [pitch - 0.6, end_bar_t, shoulder_h]);
    }
    bx([x - bottom_bar[0] / 2, end_bar_t + 1, bottom], [bottom_bar[0], inner[1] - 2 * end_bar_t - 2, bottom_bar[1]]);
  }
  color(comb) bx([x - comb_t / 2, end_bar_t + 1, bottom + bottom_bar[1]], [comb_t, inner[1] - 2 * end_bar_t - 2, frame_depth - tb[2] - bottom_bar[1] - 4]);
}

module frames_all() {
  for (i = [0:frames - 1]) if (!(lifted_frame && i == 4)) frame(i);
  if (lifted_frame) translate([0, 0, 170]) frame(4);
}

module flat_excluder(z) {
  x0 = centre_x - flat_excluder[0] / 2;
  y0 = centre_y - flat_excluder[1] / 2;
  border = 22;
  rows = 4;
  row_l = (flat_excluder[1] - 2 * border - (rows - 1) * 8) / rows;
  color(steel) {
    bx([x0, y0, z], [flat_excluder[0], border, flat_excluder[2]]);
    bx([x0, y0 + flat_excluder[1] - border, z], [flat_excluder[0], border, flat_excluder[2]]);
    for (r = [0:rows - 2]) bx([x0, y0 + border + (r + 1) * row_l + r * 8, z], [flat_excluder[0], 8, flat_excluder[2]]);
    for (x = [x0:slot_pitch:x0 + flat_excluder[0] - slot_pitch]) bx([x, y0, z], [slot_pitch - slot, flat_excluder[1], flat_excluder[2]]);
  }
}

module framed_excluder(z) {
  color(wood) {
    bx([-wall, -wall, z], [outer[0], framed_rim_w, framed_excluder_t]);
    bx([-wall, back_face - framed_rim_w, z], [outer[0], framed_rim_w, framed_excluder_t]);
    bx([-wall, -wall, z], [framed_rim_w, outer[1], framed_excluder_t]);
    bx([inner[0] + wall - framed_rim_w, -wall, z], [framed_rim_w, outer[1], framed_excluder_t]);
  }
  color(steel) for (x = [-wall + framed_rim_w:6.2:inner[0] + wall - framed_rim_w - 2])
    bx([x, -wall + framed_rim_w, z + framed_excluder_t - grid_t], [2, outer[1] - 2 * framed_rim_w, grid_t]);
}

module upper_box(z) {
  color([0.87, 0.72, 0.53, 0.35]) {
    bx([-wall, -wall, z], [wall, outer[1], 60]);
    bx([inner[0], -wall, z], [wall, outer[1], 60]);
    bx([0, -wall, z], [inner[0], wall, 60]);
    bx([0, inner[1], z], [inner[0], wall, 60]);
  }
}

// Today: the hive board in its vented housing on the mesh floor.

module floor_housing() {
  color(printed) bx([centre_x - 22, centre_y - 27.5, 0], [44, 55, 23.3]);
  color(cable) bx([centre_x - 3, centre_y + 27.5, 2], [6, inner[1] - centre_y - 27.5, 6]);
}

// Option A: a 1 mm tab across the two centre top bars. A flat cable runs out
// between the brood box rim and the excluder to a junction box with the jack.

tab = [45, 28, 1];
ribbon = [10, 0.8];
junction = [40, 14, 50];

module tab_board() {
  p = [gap_x - tab[0] / 2, centre_y - tab[1] / 2, tb_top];
  color(pcb) bx(p, tab);
  color([0.15, 0.15, 0.15]) bx(p + [4, 4, tab[2]], [tab[0] - 8, tab[1] - 8, 1]);
  color(mesh) bx([gap_x - 4, centre_y - 4, tb_top - 0.8], [8, 8, 0.8]);
}

module tab_parts() {
  rx = ribbon_x - ribbon[0] / 2;
  parked = step >= 2;
  if (!parked) {
    tab_board();
    color(cable) {
      bx([rx, centre_y + tab[1] / 2 - 4, tb_top + 1], [ribbon[0], inner[1] - centre_y - tab[1] / 2 + 4, ribbon[1]]);
      bx([rx, inner[1] - ribbon[1], tb_top + 1], [ribbon[0], ribbon[1], box_h - tb_top - 1]);
    }
  } else {
    translate([ribbon_x + 32, back_face + 3.5, box_h - 25]) rotate([-90, 0, 0]) translate([-gap_x, -centre_y, -tb_top - tab[2] - 1]) tab_board();
  }
  color(cable) {
    bx([rx, inner[1], box_h], [ribbon[0], wall, ribbon[1]]);
    if (parked) bx([rx + ribbon[0], back_face, box_h - 30], [20, ribbon[1], ribbon[0]]);
    bx([rx, back_face, box_h - 60], [ribbon[0], ribbon[1], 60 + ribbon[1]]);
  }
  color(printed) bx([ribbon_x - junction[0] / 2, back_face, box_h - 60 - junction[2]], junction);
}

// Options B1 and B2: one long PCB standing on edge in the gap between the two
// centre top bars, sensors at the tip under a mesh guard. Outside the wall it
// turns down into a head carrying the RJ45 jack under a printed cover.
// B1 leaves through a saw slot and lifts out. B2 leaves through a drilled hole
// and pulls out backwards. Either parks in clips on the back wall.

blade_t = 1.6;
dummy_t = 2;
blade_h = 9;
blade_z = rebate_floor;
blade_top = blade_z + blade_h;
tip_y = centre_y - 25;
head_y = back_face + 5;
head = [40, 34];
head_z = blade_top - head[1];
end_y = head_y + head[0];
split_y = tip_y + 150;
lap = 20;

slot_w = 3;
guard = [6, 30, 10];
hole_d = 14;
hole_z = blade_z + guard[2] / 2;
grommet_flange = [20, 1.5];
pass = [guard[0] + 0.4, guard[2] + 0.4];
pass_z = blade_z - 0.2;

cover_wall = 2;
cover_gap = 2;
cover_x = [gap_x - blade_t / 2 - cover_gap - cover_wall, gap_x + blade_t / 2 + 16 + cover_wall];
cover_y = [back_face + 2, end_y + cover_wall];
cover_z = [head_z - 2, box_h];
blade_clr = 0.4;

jack = [15, 16, 13];
jack_y = head_y + 16;

clip_x = [90, 250];
clip_z = 150;
clip_chan = [dummy_t + 1, 6];
clip_w = 18;
clip_off = 5;

module blade_outline(t) {
  translate([gap_x - t / 2, 0, 0]) {
    translate([0, tip_y, blade_z]) cube([t, end_y - tip_y, blade_h]);
    translate([0, head_y, head_z]) cube([t, head[0], head[1]]);
  }
}

module tip_guard() {
  y0 = tip_y - 2;
  difference() {
    translate([gap_x - guard[0] / 2, y0, blade_z]) cube(guard);
    translate([gap_x - (dummy_t + blade_clr) / 2, y0 + 2, blade_z - eps]) cube([dummy_t + blade_clr, guard[1], blade_h + eps]);
    for (y = [y0 + 6, y0 + 17]) translate([gap_x - guard[0], y, blade_z + 2]) cube([2 * guard[0], 8, 5]);
  }
}

module cover(tongue) {
  difference() {
    translate([cover_x[0], cover_y[0], cover_z[0]]) cube([cover_x[1] - cover_x[0], cover_y[1] - cover_y[0], cover_z[1] - cover_z[0]]);
    translate([cover_x[0] + cover_wall, cover_y[0] + cover_wall, cover_z[0] - eps]) cube([cover_x[1] - cover_x[0] - 2 * cover_wall, cover_y[1] - cover_y[0] - 2 * cover_wall, cover_z[1] - cover_z[0] - cover_wall + eps]);
    translate([gap_x - (dummy_t + blade_clr) / 2, cover_y[0] - eps, cover_z[0] - eps]) cube([dummy_t + blade_clr, cover_wall + 2 * eps, blade_top + blade_clr - cover_z[0] + eps]);
  }
  if (tongue) translate([gap_x - (slot_w - 0.4) / 2, inner[1] + rebate_w + 1, blade_top + blade_clr]) cube([slot_w - 0.4, cover_y[0] + cover_wall - inner[1] - rebate_w - 1, box_h - blade_top - blade_clr]);
}

module grommet() {
  lip_y = inner[1] + rebate_w;
  difference() {
    union() {
      translate([gap_x, lip_y, hole_z]) rotate([-90, 0, 0]) cylinder(d = hole_d - 0.3, h = wall - rebate_w);
      translate([gap_x, back_face, hole_z]) rotate([-90, 0, 0]) cylinder(d = grommet_flange[0], h = grommet_flange[1]);
    }
    translate([gap_x - pass[0] / 2, lip_y - 1, pass_z]) cube([pass[0], wall, pass[1]]);
  }
}

module park_clip(x) {
  y0 = back_face;
  difference() {
    translate([x, y0, clip_z - 8]) cube([clip_w, clip_chan[0] + clip_off + 3, clip_chan[1] + 8]);
    translate([x - eps, y0 + clip_off, clip_z]) cube([clip_w + 2 * eps, clip_chan[0], big]);
    translate([x + clip_w / 2, y0 - eps, clip_z - 4]) rotate([-90, 0, 0]) cylinder(d = 3.4, h = 4);
  }
}

module blade_assembly() {
  color(pcb) {
    bx([gap_x - blade_t / 2, tip_y, blade_z], [blade_t, end_y - tip_y, blade_h]);
    bx([gap_x - blade_t / 2, head_y, head_z], [blade_t, head[0], head[1]]);
  }
  clipped(metal) translate([gap_x + blade_t / 2, jack_y, head_z]) cube(jack);
  color(metal) for (y = [tip_y + 6, tip_y + 17]) bx([gap_x + blade_t / 2, y, blade_z + 2], [0.8, 3, 3]);
  clipped(mesh) translate([gap_x - guard[0] / 2 - 0.3, tip_y + 2, blade_z + 1]) cube([guard[0] + 0.6, 26, 7]);
  clipped(printed) tip_guard();
  clipped(printed) cover(option == "blade_slot");
  color(cable) translate([gap_x + blade_t / 2 + jack[0] / 2, jack_y + jack[1] / 2, head_z - 80]) cylinder(d = 6, h = 80);
}

park_head_x = 20;
module park() {
  translate([park_head_x + end_y, back_face + clip_off + clip_chan[0] / 2 - gap_x, clip_z - blade_z]) rotate([0, 0, 90]) children();
}

module blade_parts() {
  moved = step == 0 ? 0 : option == "blade_slot" && step == 2 ? 1 : option == "blade_hole" && step == 1 ? 2 : 3;
  if (moved == 0) blade_assembly();
  else if (moved == 1) translate([0, 0, 50]) blade_assembly();
  else if (moved == 2) translate([0, 150, 0]) blade_assembly();
  else park() blade_assembly();
  if (option == "blade_hole") clipped(printed) grommet();
  if (step > 0) for (x = clip_x) color(printed) park_clip(x);
}

// Option C: a slim pod under a framed excluder's grid, over the centre gap,
// with its cable through a hole in the excluder rim to a jack box outside.

pod = [40, 60, 7];

module pod_parts(z) {
  grid_z = z + framed_excluder_t - grid_t;
  color(printed) bx([gap_x - pod[0] / 2, centre_y - pod[1] / 2, grid_z - pod[2]], pod);
  color(mesh) bx([gap_x - 6, centre_y - 6, grid_z - pod[2] - 0.6], [12, 12, 0.6]);
  color(cable) bx([gap_x - 2.5, centre_y + pod[1] / 2, grid_z - 6.5], [5, back_face - centre_y - pod[1] / 2 + 2, 5]);
  color(printed) bx([gap_x - 20, back_face, z - 30], [40, 18, framed_excluder_t + 30]);
}

module pod_excluder(z) {
  framed_excluder(z);
  pod_parts(z);
}

module scene() {
  box();
  frames_all();
  if (option == "floor") floor_housing();
  if (option == "tab") tab_parts();
  if (blade_option) blade_parts();
  if (option == "carrier") carrier_parts();
  if (option == "excluder_pod") {
    if (step == 0) pod_excluder(box_h + exploded);
    else if (step == 1) translate([0, 0, 120]) pod_excluder(box_h);
    else translate([inner[0] + 2 * wall + 40 + outer[0], 0, framed_excluder_t]) rotate([0, 180, 0]) pod_excluder(0);
  } else if (!excluder_off) flat_excluder(box_h + (option == "tab" ? ribbon[1] : 0) + exploded);
  if (show_upper) upper_box(box_h + (option == "excluder_pod" ? framed_excluder_t : flat_excluder[2] + (option == "tab" ? ribbon[1] : 0)));
}

// Option D: a printed carrier resting across the two centre top bars, with a
// small board in a boat that hangs into the gap, sensors looking down. Cat5e
// runs from it along the gap and out through a U notch cut down from the rim,
// held up halfway by a bridge clip. A keeper drops in over the cable so the
// rim stays flat, and a blank fills the notch when there is no cable.

cat_d = 6;
cable_z = tb_top - 1 - cat_d / 2;
notch_w = cat_d + 1;
notch_bottom = cable_z - cat_d / 2 - 0.5;
flange = [45, 40, 1.2];
boat = [7.6, 40, 12];
boat_wall = 1.1;
sense_board = [5, 30, 1.6];
board_z = tb_top - boat[2] + boat_wall + 2.5;
carrier_y = centre_y - boat[1] / 2;
bridge_y = 360;
bridge = [30, 8, 1.2];
keeper_flange = [16, 2];

module carrier() {
  difference() {
    union() {
      translate([gap_x - flange[0] / 2, carrier_y, tb_top]) cube(flange);
      translate([gap_x - boat[0] / 2, carrier_y, tb_top - boat[2]]) cube([boat[0], boat[1], boat[2] + eps]);
    }
    translate([gap_x - boat[0] / 2 + boat_wall, carrier_y + boat_wall, tb_top - boat[2] + boat_wall]) cube([boat[0] - 2 * boat_wall, boat[1], boat[2] - boat_wall]);
    translate([gap_x - boat[0] / 2 + boat_wall, carrier_y + boat_wall, tb_top - boat[2] - 1]) cube([boat[0] - 2 * boat_wall, boat[1], boat_wall + 2]);
  }
  for (s = [-1, 1]) translate([gap_x + s * (boat[0] / 2 - boat_wall) - (s > 0 ? 0.7 : 0), carrier_y + boat_wall, board_z - 1]) cube([0.7, boat[1] - boat_wall, 1]);
}

module board_dummy() translate([gap_x - sense_board[0] / 2, carrier_y + boat_wall + 2, board_z]) cube(sense_board);

module cable_bridge() {
  ring = cat_d + 0.4;
  translate([gap_x - bridge[0] / 2, bridge_y, tb_top]) cube(bridge);
  translate([gap_x, bridge_y, cable_z]) rotate([-90, 0, 0]) difference() {
    cylinder(d = ring + 2, h = bridge[1]);
    translate([0, 0, -eps]) cylinder(d = ring, h = bridge[1] + 2 * eps);
  }
}

module notch_fill(cable) {
  lip_y = inner[1] + rebate_w;
  difference() {
    union() {
      translate([gap_x - (notch_w - 0.3) / 2, lip_y, notch_bottom + (cable ? 0 : 0.15)]) cube([notch_w - 0.3, wall - rebate_w, box_h - notch_bottom - (cable ? 0 : 0.15)]);
      translate([gap_x - keeper_flange[0] / 2, back_face, cable_z + cat_d / 2 + 1]) cube([keeper_flange[0], keeper_flange[1], box_h - cable_z - cat_d / 2 - 1]);
    }
    if (cable) translate([gap_x, lip_y - 1, cable_z]) rotate([-90, 0, 0]) cylinder(d = cat_d + 0.4, h = wall);
    if (cable) translate([gap_x - (cat_d + 0.4) / 2, lip_y - 1, notch_bottom - 1]) cube([cat_d + 0.4, wall, cable_z - notch_bottom + 1]);
  }
}

module cable_run() {
  rotate([-90, 0, 0]) cylinder(d = cat_d, h = 1);
}

module carrier_in_place() {
  clipped(printed) carrier();
  clipped(pcb) board_dummy();
  clipped(metal) for (y = [carrier_y + 8, carrier_y + 22]) translate([gap_x - 1.5, y, board_z - 1]) cube([3, 3, 1]);
  clipped(mesh) translate([gap_x - 2.5, carrier_y + 5, tb_top - boat[2] - 0.3]) cube([5, 27, 0.3]);
  clipped(printed) cable_bridge();
  clipped([0.2, 0.2, 0.2]) translate([gap_x - 3, carrier_y + boat[1] - 4, cable_z - 3]) cube([6, 6, 6]);
  clipped(cable) {
    translate([gap_x, carrier_y + boat[1], cable_z]) rotate([-90, 0, 0]) cylinder(d = cat_d, h = back_face + 6 - carrier_y - boat[1]);
    translate([gap_x, back_face + 6, cable_z - 120]) cylinder(d = cat_d, h = 120 + cat_d / 2);
  }
}

module carrier_parked() {
  z = box_h - 70;
  translate([gap_x - flange[0] / 2, back_face + 12, z]) rotate([90, 0, 0]) translate([-(gap_x - flange[0] / 2), -carrier_y, -tb_top]) {
    color(printed) carrier();
    color(pcb) board_dummy();
  }
  color(cable) {
    translate([gap_x, inner[1] + 2, box_h + cat_d / 2]) rotate([-90, 0, 0]) cylinder(d = cat_d, h = wall + 6);
    translate([gap_x, back_face + 6, z]) cylinder(d = cat_d, h = box_h - z + cat_d / 2);
    translate([gap_x, back_face + 6, z - 120]) cylinder(d = cat_d, h = 120);
  }
}

module carrier_parts() {
  if (step < 2) carrier_in_place();
  else carrier_parked();
  if (step < 2) clipped(printed) notch_fill(true);
}

// Printable mock-ups, in print orientation. The dummy blade is 2 mm PLA in two
// halves glued at a lap joint, to try fit and handling in a real box.

module lay_flat(flip) {
  rotate([0, -90, 0]) translate([-gap_x + dummy_t / 2, 0, 0])
    if (flip) translate([gap_x, 0, 0]) mirror([1, 0, 0]) translate([-gap_x, 0, 0]) children();
    else children();
}

module blade_half(tip_end) {
  half = dummy_t / 2;
  lay_flat(!tip_end) intersection() {
    blade_outline(dummy_t);
    if (tip_end) union() {
      translate([0, 0, 0]) cube([big, split_y, big]);
      translate([gap_x - dummy_t / 2 - eps, split_y - eps, 0]) cube([half + eps, lap + eps, big]);
    }
    else union() {
      translate([0, split_y + lap, 0]) cube([big, big, big]);
      translate([gap_x - eps, split_y, 0]) cube([half + eps, lap + eps, big]);
    }
  }
}

module print_part() {
  if (part == "blade_tip") blade_half(true);
  if (part == "blade_head") blade_half(false);
  if (part == "tip_guard") translate([0, 0, blade_z + guard[2]]) rotate([180, 0, 0]) tip_guard();
  if (part == "cover_slot") translate([0, 0, cover_z[1]]) rotate([180, 0, 0]) cover(true);
  if (part == "cover_hole") translate([0, 0, cover_z[1]]) rotate([180, 0, 0]) cover(false);
  if (part == "grommet") translate([0, 0, back_face + grommet_flange[1]]) rotate([-90, 0, 0]) grommet();
  if (part == "park_clip") rotate([0, -90, 0]) translate([-clip_x[0], 0, 0]) park_clip(clip_x[0]);
  if (part == "tab_dummy") cube([tab[0], tab[1], 2]);
  if (part == "carrier") translate([0, 0, tb_top + flange[2]]) rotate([180, 0, 0]) carrier();
  if (part == "board_dummy") cube(sense_board);
  if (part == "cable_bridge") translate([0, 0, tb_top + bridge[2]]) rotate([180, 0, 0]) cable_bridge();
  if (part == "notch_keeper") translate([0, 0, box_h]) rotate([180, 0, 0]) notch_fill(true);
  if (part == "notch_blank") translate([0, 0, box_h]) rotate([180, 0, 0]) notch_fill(false);
}

if (part == "none") scene();
else print_part();
