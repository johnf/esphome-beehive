// Hive sensor placement options on an Australian 10-frame full-depth Langstroth
// brood box. Exploration only, nothing here is printed.
//   openscad -D 'option="blade"' -D 'view="overview"' -o x.png sensor-placement.scad
// Options: floor, tab, blade, excluder_pod
// Views: overview, section, wall, inspection
// Every part is built from clipped cubes so cut faces keep their colour.

option = "blade";
view = "overview";

big = 2000;

wall = 22;
inner = [362, 465];
box_h = 243;
outer = [inner[0] + 2 * wall, inner[1] + 2 * wall];
rebate_w = 10;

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

exploded = view == "overview" ? 140 : 0;
show_upper = view == "section" || view == "wall";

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
wall_cut_x = option == "tab" ? ribbon_x + 1 : gap_x + 1.5;
clip_lo = view == "section" ? [-big, centre_y, -big] : [-big, -big, -big];
clip_hi = view == "wall" ? [wall_cut_x, big, big] : [big, big, big];

module bx(p, s) {
  lo = [for (i = [0:2]) max(p[i], clip_lo[i])];
  hi = [for (i = [0:2]) min(p[i] + s[i], clip_hi[i])];
  if (hi[0] > lo[0] && hi[1] > lo[1] && hi[2] > lo[2]) translate(lo) cube(hi - lo);
}

module box(cut_slot = false) {
  color(wood) {
    bx([-wall, -wall, 0], [wall, outer[1], box_h]);
    bx([inner[0], -wall, 0], [wall, outer[1], box_h]);
    bx([0, -wall, 0], [inner[0], wall - rebate_w, box_h]);
    bx([0, -rebate_w, 0], [inner[0], rebate_w, rebate_floor]);
    bx([0, inner[1], 0], [inner[0], rebate_w, rebate_floor]);
    if (cut_slot) {
      bx([0, inner[1] + rebate_w, 0], [gap_x - slot_w / 2, wall - rebate_w, box_h]);
      bx([gap_x + slot_w / 2, inner[1] + rebate_w, 0], [inner[0] - gap_x - slot_w / 2, wall - rebate_w, box_h]);
      bx([gap_x - slot_w / 2, inner[1] + rebate_w, 0], [slot_w, wall - rebate_w, blade_z - 0.5]);
    } else bx([0, inner[1] + rebate_w, 0], [inner[0], wall - rebate_w, box_h]);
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

module frames_all(skip = -1) for (i = [0:frames - 1]) if (i != skip) frame(i);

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
    bx([-wall, inner[1] + wall - framed_rim_w, z], [outer[0], framed_rim_w, framed_excluder_t]);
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

// Option A: a 1 mm tab across the two centre top bars, flat cable out between
// the brood box rim and the excluder, junction board with the RJ45 jack outside.
tab = [45, 28, 1];
ribbon = [10, 0.8];
junction = [40, 14, 50];

module tab_parts() {
  p = [gap_x - tab[0] / 2, centre_y - tab[1] / 2, tb_top];
  color(pcb) bx(p, tab);
  color([0.15, 0.15, 0.15]) bx(p + [4, 4, tab[2]], [tab[0] - 8, tab[1] - 8, 1]);
  color(mesh) bx([gap_x - 4, centre_y - 4, tb_top - 0.8], [8, 8, 0.8]);
  color(cable) {
    rx = ribbon_x - ribbon[0] / 2;
    bx([rx, centre_y + tab[1] / 2 - 4, tb_top + 1], [ribbon[0], inner[1] - centre_y - tab[1] / 2 + 4, ribbon[1]]);
    bx([rx, inner[1] - ribbon[1], tb_top + 1], [ribbon[0], ribbon[1], box_h - tb_top - 1]);
    bx([rx, inner[1], box_h], [ribbon[0], wall, ribbon[1]]);
    bx([rx, inner[1] + wall, box_h - 60], [ribbon[0], ribbon[1], 60 + ribbon[1]]);
  }
  color(printed) bx([ribbon_x - junction[0] / 2, inner[1] + wall, box_h - 60 - junction[2]], junction);
}

// Option B: one long PCB standing on edge in the gap between the two centre top
// bars. It rests on the rebate floor, leaves through a saw slot in the back
// wall's lip and hooks over the wall, with the RJ45 jack on the outside arm.
blade_t = 1.6;
blade_h = 9;
blade_z = rebate_floor;
blade_tip_y = centre_y - 25;
slot_w = 3;
head = [blade_t, 36, 70];
head_cover = [26, 40, 78];
tip_cover = [7, 32, blade_h + 2];

module blade_parts() {
  bx0 = gap_x - blade_t / 2;
  color(pcb) {
    bx([bx0, blade_tip_y, blade_z], [blade_t, inner[1] + wall - blade_tip_y + 2, blade_h]);
    bx([bx0, inner[1] + wall + 0.5, blade_z + blade_h - head[2]], head);
  }
  color(metal) bx([gap_x + blade_t / 2, inner[1] + wall + 4, blade_z + blade_h - head[2] + 2], [13, 16, 21]);
  color(printed) {
    tx = gap_x - tip_cover[0] / 2;
    bx([tx, blade_tip_y - 2, blade_z - 1], [tip_cover[0], tip_cover[1], 1]);
    bx([tx, blade_tip_y - 2, blade_z - 1], [tip_cover[0], 2, tip_cover[2]]);
    bx([gap_x - slot_w / 2 + 0.2, inner[1] + rebate_w, blade_z + blade_h], [slot_w - 0.4, wall - rebate_w, box_h - blade_z - blade_h]);
    cy = inner[1] + wall;
    cz = blade_z + blade_h - head_cover[2] + 4;
    bx([gap_x - head_cover[0] / 2, cy, cz + head_cover[2] - 2], [head_cover[0], head_cover[1], 2]);
    bx([gap_x - head_cover[0] / 2, cy + head_cover[1] - 2, cz], [head_cover[0], 2, head_cover[2]]);
    for (x = [gap_x - head_cover[0] / 2, gap_x + head_cover[0] / 2 - 2]) bx([x, cy, cz], [2, head_cover[1], head_cover[2]]);
  }
  color(mesh) for (x = [gap_x - tip_cover[0] / 2, gap_x + tip_cover[0] / 2 - 0.6])
    bx([x, blade_tip_y, blade_z - 1], [0.6, tip_cover[1] - 2, tip_cover[2]]);
}

// Option C: a slim pod under a framed excluder's grid, over the centre gap,
// with its cable through a hole in the excluder rim to a jack box outside.
pod = [40, 60, 7];

module pod_parts(z) {
  grid_z = z + framed_excluder_t - grid_t;
  color(printed) bx([gap_x - pod[0] / 2, centre_y - pod[1] / 2, grid_z - pod[2]], pod);
  color(mesh) bx([gap_x - 6, centre_y - 6, grid_z - pod[2] - 0.6], [12, 12, 0.6]);
  color(cable) bx([gap_x - 2.5, centre_y + pod[1] / 2, grid_z - 6.5], [5, inner[1] + wall - centre_y - pod[1] / 2 + 2, 5]);
  color(printed) bx([gap_x - 20, inner[1] + wall, z - 30], [40, 18, framed_excluder_t + 30]);
}

module scene() {
  pod_z = box_h + exploded;
  if (view == "inspection") {
    box(cut_slot = option == "blade");
    frames_all(skip = 4);
    translate([0, 0, 160]) frame(4);
    if (option == "tab") translate([0, 0, 40]) tab_parts();
    if (option == "blade") translate([0, 0, 40]) blade_parts();
    if (option == "excluder_pod") translate([0, 0, 120]) { framed_excluder(box_h); pod_parts(box_h); }
    if (option == "floor") floor_housing();
  } else {
    box(cut_slot = option == "blade");
    frames_all();
    if (option == "floor") floor_housing();
    if (option == "tab") tab_parts();
    if (option == "blade") blade_parts();
    if (option == "excluder_pod") { framed_excluder(pod_z); pod_parts(pod_z); }
    else flat_excluder(box_h + (option == "tab" ? ribbon[1] : 0) + exploded);
    if (show_upper) upper_box(box_h + (option == "excluder_pod" ? framed_excluder_t : flat_excluder[2] + (option == "tab" ? ribbon[1] : 0)));
  }
}

scene();
