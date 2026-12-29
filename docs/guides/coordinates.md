---
id: coordinates
title: Board Coordinates, Blocks & Constraints
aliases: [frame, uv, rotation, blocks, keepout]
category: guide
summary: Board-frame (u, v) conventions, footprint local transforms, placement constraints, and relocatable blocks.
---

# Board Coordinates, Blocks & Constraints

## Board Frame `(u, v)`

All coordinates in Kinection use the **Board Frame** `(u, v)` in millimeters:
- `u` increases **left to right** (`+X` in KiCad).
- `v` increases **bottom to top** (`-Y` in KiCad).
- With default origin `(100.0, 170.0)` mm on the KiCad sheet:
  - `x_kicad = origin_x + u`
  - `y_kicad = origin_y - v`

## Rotation and Component Sides

- Component `rot_deg` in `[0, 360)` is **counter-clockwise** on the board view (matching KiCad's `(at x y rot)` angle).
- Placing a component on `back` (`B.Cu`) mirrors its local `.kicad_mod` Y axis before applying `rot_deg` and swaps `F.*` and `B.*` footprint layers.

## Placement Constraints

Each component carries one of four placement constraints:
- `free`: Movable by `place-auto` and `place-move`.
- `locked`: Mechanical anchor; rejected with [anchor-locked](../rules/anchor-locked.md) if moved without unlocking.
- `slide_segment`: Restricted to a line segment `(a_u, a_v) .. (b_u, b_v)` (such as sliding a USB-C connector along the top board edge); out-of-range moves trigger [edge-slide-violation](../rules/edge-slide-violation.md).
- `region_box`: Restricted to `[u0, v0 .. u1, v1]`.

## Relocatable Blocks

Subsystems with tightly coupled placement and critical copper (for example an MCU with QSPI flash, crystal, SMPS inductor, and decoupling capacitors) can be grouped with `place-block`:
- Moving or rotating the block rigidly transforms every member component **and** every track/via carrying `block:<id>` provenance.
- `place-block` reports all `boundary_nets` crossing between block members and external components so you can selectively reroute just those nets.

See also:
- [Placement Exploration & Capacity Estimation](placement.md)
- [Steerable Incremental Routing & Autorouter](routing.md)
