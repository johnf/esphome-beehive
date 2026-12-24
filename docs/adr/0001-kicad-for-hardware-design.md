# KiCad for hardware design

## Context

The circuit was prototyped in Fritzing, whose breadboard view suited the
stripboard build. The next hardware is a fab-assembled PCB (ADR 0008).
Fritzing's PCB tooling is weak, it has no headless checks, and its files are
hard for an agent to read or edit; the repo needed a Python extractor just to
list the nets.

## Decision

The hardware is designed in KiCad 10, under `kicad/`, and that project is the
design of record.

- Symbols, footprints and 3D models used by the project live in project-local
  libraries referenced through `${KIPRJMOD}`, so the project opens identically
  on any machine and in CI.
- Every part carries its LCSC part number for JLCPCB assembly.
- CI runs `kicad-cli` ERC and DRC, checks that the case models fit the boards, and exports each
  board's Gerbers, parts list, positions and schematic PDF. Tagging a revision publishes them as a
  GitHub release.
- Agent edits go through Copperpour (an MCP server for KiCad). Schematic
  tools edit the `.kicad_sch` files directly; PCB tools need KiCad running
  with the board open.
- The case models hold their own copy of each board's outline, holes and terminals.
  `script/check-main-box.py` and `script/check-hive-parts.py` compare them with the layouts, in CI too.

Fritzing is retired. The stripboard design, its custom parts, the
`fzz_nets.py` extractor and the stripboard documentation live on the
`stripboard` branch, which is kept for as long as stripboard units are in
service and still takes their firmware fixes.

## Consequences

- Stripboard units run firmware from the `stripboard` branch, so their device
  configurations must set the package `ref:` to it before PCB firmware lands
  on `main`.
- The schematic is drawn afresh from the ADRs and each chip's datasheet
  reference circuit, and checked against them by hand before the first order.
