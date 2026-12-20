// Beehive monitor enclosures. Export one part at a time, e.g.
//   openscad -D 'part="box"' -o stl/box.stl beehive-case.scad
// Parts: box, lid, clamp, foot
// Views: assembly, layout, seal_section

part = "assembly";

$fn = 48;
eps = 0.01;
layer_h = 0.2;

/* ---------- Main box ---------- */

wall = 2.4;
floor_t = 2.4;
corner_r = 8;               // keeps the O-ring bend radius above 3x its diameter

board = [65, 108];
board_t = 1.3;
board_gap = 3;              // left and top edges
connector_clearance = 30;   // right and bottom (terminal) edges
board_z = 15;               // board underside above the floor
component_h = 20;
headroom = 5.4;

inner = [
  board_gap + board[0] + connector_clearance,
  board_gap + board[1] + connector_clearance,
  board_z + board_t + component_h + headroom
];
outer = [inner[0] + 2 * wall, inner[1] + 2 * wall, inner[2] + floor_t];

// Board in inner coordinates; y runs from the bottom (terminal) edge.
board_pos = [board_gap, connector_clearance];
board_right = board_pos[0] + board[0];

// Left edge M3 holes, measured from the board's left and bottom edges
left_hole_inset = 2.5;
left_holes_y = [15, board[1] - 35];
post_d = 8;
insert_d = 4;               // M3 x 5.7 heat-set insert
insert_depth = 9;           // room for M3 x 10 screws past the insert
insert_chamfer = 0.5;       // catches plastic displaced when pressing

// Right edge clamps, measured from the board's bottom edge
clamps_y = [25, board[1] - 20];
clamp_w = 8;
clamp_ledge = 3;            // support under the board
clamp_gap = 1;              // board edge to clamp column
clamp_col = 8;
clamp_t = 2.5;
clamp_finger = [3, 3];      // overlap onto the board, width
clamp_preload = 0.3;
tower_top = board_z + board_t - clamp_preload;

battery = [54, 59, 6];
battery_pos = [10.25, 68];
charger = [45, 20, 8];      // CN3065
charger_pos = [12, 36];
guide_t = 1.2;
guide_len = 10;
guide_clr = 0.5;

silica_pos = [40, 2];
silica = [30, 14, 6];

// Glands on the +x wall: load cells (PG9), Cat6 (PG9), solar (PG7)
gland_d = [15.5, 15.5, 12.9];
gland_y = [28, 58, 106];
gland_z = floor_t + 13;

// M12 ePTFE vent on the -y wall
vent_d = 12.2;
vent_x = 25;
vent_z = floor_t + 13;
hole_cap = 0.6;             // flat top above the gland and vent holes, kept under their seals

// Lid lugs with heat-set inserts
lug_depth = 14;
lug_w = 12;
lug_h = 10;
lug_y = [10, 76, outer[1] - 10];  // long sides; middle off-centre to clear the glands
lug_end_x = outer[0] / 2;                     // one on each short side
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
groove_len = 2 * (inner[0] + inner[1] + 4 * groove_offset) - 8 * groove_r + 2 * PI * groove_r;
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

// Top of the hole at the origin
module insert_hole(depth = insert_depth) {
  translate([0, 0, -depth]) cylinder(d = insert_d, h = depth + eps);
  translate([0, 0, -insert_chamfer]) cylinder(d1 = insert_d, d2 = insert_d + 2 * insert_chamfer, h = insert_chamfer + eps);
}

module to_inner() {
  translate([wall, wall, floor_t]) children();
}

module corner_guides(pos, size, h) {
  x0 = pos[0] - guide_clr;
  y0 = pos[1] - guide_clr;
  x1 = pos[0] + size[0] + guide_clr;
  y1 = pos[1] + size[1] + guide_clr;
  for (c = [[x0, y0, 1, 1], [x1, y0, -1, 1], [x0, y1, 1, -1], [x1, y1, -1, -1]]) {
    translate([c[0], c[1], 0]) {
      translate([c[2] < 0 ? 0 : -guide_t, c[3] < 0 ? -guide_len + guide_t : -guide_t, 0])
        cube([guide_t, guide_len, h]);
      translate([c[2] < 0 ? -guide_len + guide_t : -guide_t, c[3] < 0 ? 0 : -guide_t, 0])
        cube([guide_len, guide_t, h]);
    }
  }
}

/* ---------- Main box parts ---------- */

module shell() {
  difference() {
    linear_extrude(outer[2]) rrect([0, 0], [outer[0], outer[1]], corner_r);
    translate([0, 0, floor_t])
      linear_extrude(outer[2]) rrect([wall, wall], [outer[0] - wall, outer[1] - wall], corner_r - wall);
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

module lugs() {
  z = outer[2] - lug_h - lug_depth;
  for (y = lug_y) {
    translate([outer[0], y - lug_w / 2, z]) lug();
    translate([0, y + lug_w / 2, z]) rotate([0, 0, 180]) lug();
  }
  translate([lug_end_x - lug_w / 2, 0, z]) rotate([0, 0, -90]) lug();
  translate([lug_end_x + lug_w / 2, outer[1], z]) rotate([0, 0, 90]) lug();
}

lid_screws = concat(
  [for (y = lug_y) for (x = [-screw_offset, outer[0] + screw_offset]) [x, y]],
  [[lug_end_x, -screw_offset], [lug_end_x, outer[1] + screw_offset]]
);

module inner_outline() {
  rrect([wall, wall], [outer[0] - wall, outer[1] - wall], corner_r - wall);
}

module rim() {
  z0 = outer[2] - rim_t;
  difference() {
    hull() {
      translate([0, 0, z0 - rim_ext]) linear_extrude(eps) rrect([0, 0], [outer[0], outer[1]], corner_r);
      translate([0, 0, z0]) linear_extrude(rim_t) offset(r = rim_ext) rrect([0, 0], [outer[0], outer[1]], corner_r);
    }
    translate([0, 0, z0 - rim_ext - 1]) linear_extrude(rim_t + rim_ext + 2) inner_outline();
  }
}

module oring_groove() {
  translate([0, 0, outer[2] - groove_depth]) linear_extrude(groove_depth + 1) difference() {
    offset(r = groove_land + groove_w) inner_outline();
    offset(r = groove_land) inner_outline();
  }
}

module clamp_tower() {
  translate([board_right - clamp_ledge, -clamp_w / 2, 0])
    cube([clamp_ledge + clamp_gap + clamp_col, clamp_w, board_z]);
  translate([board_right + clamp_gap, -clamp_w / 2, 0])
    cube([clamp_col, clamp_w, tower_top]);
}

module inner_features() {
  for (y = left_holes_y)
    translate([board_pos[0] + left_hole_inset, board_pos[1] + y, 0]) cylinder(d = post_d, h = board_z);
  for (y = clamps_y)
    translate([0, board_pos[1] + y, 0]) clamp_tower();
  corner_guides(battery_pos, battery, 4);
  corner_guides(charger_pos, charger, 2);
  translate(silica_pos) difference() {
    cube(silica);
    translate([guide_t, guide_t, -eps]) cube([silica[0] - 2 * guide_t, silica[1] - 2 * guide_t, silica[2] + 1]);
  }
}

module inner_holes() {
  for (y = left_holes_y)
    translate([board_pos[0] + left_hole_inset, board_pos[1] + y, board_z]) insert_hole();
  for (y = clamps_y)
    translate([board_right + clamp_gap + clamp_col / 2, board_pos[1] + y, tower_top]) insert_hole();
}

module box() {
  difference() {
    union() {
      shell();
      rim();
      lugs();
      to_inner() translate([0, 0, -eps]) inner_features();
      for (p = foot_pos) translate([p[0], p[1], floor_t - eps]) cylinder(d = foot_boss_d, h = foot_boss_h);
    }
    to_inner() inner_holes();
    oring_groove();
    for (i = [0 : len(gland_y) - 1])
      translate([outer[0] - wall - 1, gland_y[i], gland_z]) rotate([90, 0, 90]) linear_extrude(wall + 2) wall_hole(gland_d[i]);
    translate([vent_x, wall + 1, vent_z]) rotate([90, 0, 0]) linear_extrude(wall + 2) wall_hole(vent_d);
    for (p = foot_pos)
      translate([p[0], p[1], -eps]) cylinder(d = foot_hole_d, h = floor_t + foot_boss_h - 1);
  }
}

// Modelled as fitted, underside at z = 0; print it flipped (see export).
module lid() {
  outline = [[-lug_depth, -lug_depth], [outer[0] + lug_depth, outer[1] + lug_depth]];
  difference() {
    union() {
      hull() {
        linear_extrude(lid_t - lid_chamfer) rrect(outline[0], outline[1], lid_r);
        linear_extrude(lid_t) offset(delta = -lid_chamfer) rrect(outline[0], outline[1], lid_r);
      }
      translate([0, 0, -skirt_h]) linear_extrude(skirt_h + eps) difference() {
        offset(r = -skirt_clr) inner_outline();
        offset(r = -skirt_clr - skirt_t) inner_outline();
      }
      translate([0, 0, -lip_h]) linear_extrude(lip_h + eps) difference() {
        rrect(outline[0], outline[1], lid_r);
        offset(r = -lip_t) rrect(outline[0], outline[1], lid_r);
        for (s = lid_screws) translate(s) square(lug_w + 2 * lip_clr, center = true);
      }
    }
    for (s = lid_screws) translate([s[0], s[1], -1]) cylinder(d = screw_clear_d, h = lid_t + 2);
  }
}

module clamp() {
  difference() {
    union() {
      cube([clamp_col, clamp_w, clamp_t]);
      translate([-clamp_gap - clamp_finger[0], (clamp_w - clamp_finger[1]) / 2, 0])
        cube([clamp_gap + clamp_finger[0] + eps, clamp_finger[1], clamp_t]);
    }
    translate([clamp_col / 2, clamp_w / 2, -1]) cylinder(d = screw_clear_d, h = clamp_t + 2);
  }
}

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
// Gland centres on the +x wall, in main_box_fitted() coordinates: load cell, hive cable, solar.
function main_box_glands() = [for (y = gland_y) [outer[0], y, foot_h + gland_z]];

/* ---------- Output ---------- */

module board_dummies() {
  to_inner() {
    %translate([board_pos[0], board_pos[1], board_z]) cube([board[0], board[1], board_t]);
    %translate([board_pos[0], board_pos[1], board_z + board_t]) cube([board[0], board[1], component_h]);
    %translate(battery_pos) cube(battery);
    %translate(charger_pos) cube(charger);
  }
}

module label(t, size = 5) {
  color("black") linear_extrude(0.2) text(t, size = size, halign = "center", valign = "center");
}

// Colour only shows in preview (F5 / PNG export without --render).
module layout() {
  box();
  to_inner() {
    color("royalblue") translate(battery_pos) cube(battery);
    translate([battery_pos[0] + battery[0] / 2, battery_pos[1] + battery[1] / 2, battery[2]]) label("BATTERY");
    color("firebrick") translate(charger_pos) cube(charger);
    translate([charger_pos[0] + charger[0] / 2, charger_pos[1] + charger[1] / 2, charger[2]]) label("CN3065", 4);
    color("seagreen", 0.45) translate([board_pos[0], board_pos[1], board_z]) cube([board[0], board[1], board_t]);
    color("white", 0.12) translate([board_pos[0], board_pos[1], board_z + board_t]) cube([board[0], board[1], component_h]);
    translate([board_pos[0] + board[0] / 2, board_pos[1] + board[1] - 12, board_z + board_t + component_h]) label("FEATHER END");
    translate([board_pos[0] + board[0] / 2, board_pos[1] + 3, board_z + board_t + component_h]) label("TERMINALS", 4);
    for (y = clamps_y)
      color("orange") translate([board_right + clamp_gap, board_pos[1] + y - clamp_w / 2, tower_top]) clamp();
    translate([board_right + connector_clearance / 2 + clamp_gap, inner[1] / 2, 0.5]) rotate(90) label("CABLE ZONE");
    translate([inner[0] / 2, connector_clearance / 2 + 4, 0.5]) label("CABLE ZONE");
  }
}

// Cross-section through a long wall: uncompressed O-ring overlapping the flush lid shows the squeeze.
module seal_section() {
  y = outer[1] / 2 + 20;
  module cut() projection(cut = true) translate([0, 0, -y]) rotate([-90, 0, 0]) mirror([0, 1, 0]) children();
  color("steelblue") cut() box();
  color("orange") cut() translate([0, 0, outer[2]]) lid();
  color("black", 0.7) translate([wall - groove_offset, outer[2] - groove_depth + oring_d / 2]) circle(d = oring_d);
}

if (part == "box") box();
else if (part == "lid") translate([0, 0, lid_t]) mirror([0, 0, 1]) lid();
else if (part == "clamp") clamp();
else if (part == "foot") foot();
else if (part == "layout") layout();
else if (part == "seal_section") seal_section();
else if (part == "assembly") {
  box();
  board_dummies();
  translate([0, 0, outer[2] + 30]) lid();
  to_inner() for (y = clamps_y)
    translate([board_right + clamp_gap, board_pos[1] + y - clamp_w / 2, board_z + board_t + 5]) clamp();
  for (p = foot_pos) translate([p[0], p[1], -foot_h - 10]) foot();
}
