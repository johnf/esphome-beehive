// PROTOTYPE, throwaway: the hive board on the two centre top bars, true scale, mm.
// x across the bars, y inwards from the cable edge, z up from the bars' top face.
gap = 8;
jacket = 5.5;
tie = 1.1;
one_row = false;
cut_y = -100;
wood_alpha = 1;
cap_lift = -1;       // -1 hides it
excluder_lift = -1;  // -1 hides it
dims = "";
bars = true;
$fn = 28;

lift = one_row ? 1.0 : 0;
hole_y = 18;
sht_y = 25.8;
slot_y = 3;
cols = ["#f4b183", "#ed7d31", "#a9d18e", "#548235", "#2e75b6", "#9dc3e6", "#c9a27e", "#7b4a21"];
pads = [for (i = [0:7]) one_row ? [(i - 3.5) * 2.54, 9] : [-3.15 + 0.9 * i, i % 2 == 0 ? 9 : 11]];
jr = jacket / 2;

module cut(o = 0) {
  if (cut_y > -100) intersection() {
    children();
    translate([-100, cut_y + o, -60]) cube([200, 200, 120]);
  } else children();
}
module part(x, y, w, h, t, c) color(c) cut(0.3) translate([x - w / 2, y - h / 2, 1 + lift]) cube([w, h, t]);

module board() color("#3fa564") cut(0.2) translate([0, 0, lift]) difference() {
  translate([-20, 0, 0]) cube([40, 30, 1]);
  for (s = [-1, 1]) translate([s * (jr + tie / 2) - 0.75, slot_y - 1.5, -1]) cube([1.5, 3, 3]);
  translate([0, hole_y, -1]) cylinder(d = 0.8, h = 3);
  for (p = pads) translate([p[0], p[1], -1]) cylinder(d = 0.8, h = 3);
}
module parts() {
  part(0, hole_y + 0.68, 3, 4, 1.2, "#c9ccd1");
  for (s = [-1, 1]) part(s * (one_row ? 14 : 8.5), 10, 1.5, 3, 1.0, "#222");
  part(7, 21, 1.25, 2, 1.0, "#555");
  for (p = [[3.6, 21], [3.6, 19.6], [3.9, 17.9], [7, 23.2], [7, 18.8], [-3.6, 21], [3.6, sht_y]]) part(p[0], p[1], 1, 0.5, 0.5, "#b08d57");
  part(8.5, 14.5, 1.6, 0.8, 0.9, "#b08d57");
  color("#111") cut(0.1) translate([-0.75, sht_y - 0.75, -0.63 + lift]) cube([1.5, 1.5, 0.63]);
  color("#f5f5f5") cut(0.15) translate([0, hole_y, -0.25 + lift]) difference() { cylinder(d = 6, h = 0.25); translate([0, 0, -1]) cylinder(d = 1.6, h = 3); }
  for (p = pads) color("#e0b030") cut(0.05) translate([p[0], p[1], 0.99 + lift]) cylinder(d1 = 1.3, d2 = 0.7, h = 0.6);
}
module wire(pts, c, o = 0.1) color(c) cut(o) for (i = [0:len(pts) - 2]) hull() {
  translate(pts[i]) sphere(d = 1, $fn = 14);
  translate(pts[i + 1]) sphere(d = 1, $fn = 14);
}
module cable() {
  color("#5b86b8") cut(0.08) translate([0, 6.5, -jr + (one_row ? 0 : 0)]) rotate([90, 0, 0]) cylinder(d = jacket, h = 36.5);
  for (i = [0:7]) {
    p = pads[i];
    z = -0.5 + (one_row ? 1 : 0);
    if (one_row) wire([[p[0] * 0.2, 5.8, -2], [p[0] * 0.25, 6.6, z], [p[0], 8, z], [p[0], 9, z]], cols[i], 0.12 + 0.01 * i);
    else wire([[p[0] * 0.55, 5.8, i % 2 == 0 ? -1.6 : -3], [p[0], p[1] - 0.8, i % 2 == 0 ? -1.2 : -1.8], [p[0], p[1], -0.5]], cols[i], 0.12 + 0.01 * i);
  }
}
module tie2d() difference() {
  hull() { translate([0, -jr]) circle(r = jr + tie, $fn = 64); translate([-jr - tie, 0]) square([2 * (jr + tie), 1 + tie + lift]); }
  hull() { translate([0, -jr]) circle(r = jr, $fn = 64); translate([-jr, 0]) square([2 * jr, 1 + lift]); }
}
module tie3d() translate([0, slot_y + 1.25, 0]) rotate([90, 0, 0]) linear_extrude(2.5) tie2d();
module bars3d() for (s = [-1, 1]) translate([s > 0 ? gap / 2 : -gap / 2 - 26, -30, -18]) cube([26, 90, 18]);
module cap() color("#e8e2d0", 0.45) cut(0.25) translate([0, 0, max(cap_lift, 0) + lift]) difference() {
  translate([-21.2, -1.2, -lift]) cube([42.4, 32.4, 3.5 + lift]);
  translate([-20.2, -0.2, -1 - lift]) cube([40.4, 30.4, 3.5 + lift]);
}
module excluder() color("#f0c419", 0.5) cut(0.25) translate([0, 0, 6.4 + max(excluder_lift, 0)]) {
  for (x = [-30:5.5:30]) translate([x - 0.65, -30, 0]) cube([1.3, 90, 2]);
  for (y = [-30:30:60]) translate([-30, y - 1, 0]) cube([60, 2, 2]);
}

module face(s, size, p, c = "#111", h = "center") color(c) translate([p[0], cut_y - 0.6, p[1]]) rotate([90, 0, 0]) linear_extrude(0.1) text(s, size = size, halign = h, valign = "center", font = "Noto Sans:style=Bold");
module span(x1, x2, z, s, c = "#111", size = 0.8) {
  color(c) translate([x1, cut_y - 0.6, z - 0.06]) cube([x2 - x1, 0.1, 0.12]);
  for (x = [x1, x2]) color(c) translate([x - 0.06, cut_y - 0.6, z - 0.4]) cube([0.12, 0.1, 0.8]);
  face(s, size, [(x1 + x2) / 2, z - 1.0], c);
}

board();
parts();
cable();
color("#333") cut(0.0) tie3d();
if (bars) color("#d9b27c", wood_alpha) cut(0.4) bars3d();
if (cap_lift >= 0) cap();
if (excluder_lift >= 0) excluder();

if (dims == "tie") {
  t = jacket + 2 * tie;
  bad = t > gap;
  if (bad) color("#e00000") translate([0, -0.3, 0]) intersection() { cut() tie3d(); bars3d(); }
  span(-gap / 2, gap / 2, -11, str("gap ", gap, " mm"));
  span(-t / 2, t / 2, -8.2, str("cable + tie ", t, " mm"), bad ? "#d00000" : "#107030");
  face(str(jacket), 1.1, [0, -jr], "#fff");
  face("top bar", 1.1, [-10, -6], "#5a3d14");
  face("top bar", 1.1, [10, -6], "#5a3d14");
  face("board 1 mm", 0.8, [-13, 0.5], "#fff");
}
if (dims == "row") {
  face("top bar", 1.1, [-13, -6], "#5a3d14");
  face("top bar", 1.1, [13, -6], "#5a3d14");
  face("board", 0.7, [-17, 0.5 + lift], "#fff");
  if (one_row) span(-9.4, 9.4, -2, "8 wires in one row: 18.8 mm", "#d00000");
  else span(-3.65, 3.65, -4, "7.3 mm", "#107030");
}
if (dims == "height") {
  x = 24;
  for (h = [[0, 1, "board 1.0"], [1, 2.5, "parts 1.5"], [2.5, 3.5, "cap 1.0"], [3.5, 6.4, "clear 2.9"]]) {
    color(h[0] == 3.5 ? "#107030" : "#111") translate([x - 0.1, cut_y - 0.6, h[0] + 0.06]) cube([0.2, 0.1, h[1] - h[0] - 0.12]);
    face(h[2], 0.8, [x + 0.6, (h[0] + h[1]) / 2], h[0] == 3.5 ? "#107030" : "#111", "left");
  }
  face("top bar", 1.1, [-12, -5], "#5a3d14");
  face("queen excluder", 1.0, [-12, 7.4], "#111");
}
