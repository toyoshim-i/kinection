---
id: coordinates
title: Board Coordinates, Blocks & Constraints
aliases: [frame, uv, rotation, blocks, keepout]
category: guide
summary: Board-frame (u, v) conventions, footprint local transforms, placement constraints, and relocatable blocks.
---

# Board Coordinates, Blocks & Constraints

## Board Frame `(u, v)`

All coordinates in Kinection use the **Board Frame** `(u, v)` in millimeters, always viewed **top-down from the front (`F.Cu`) side**:
- `u` increases **left to right** (`+X` in KiCad).
- `v` increases **bottom to top** (`-Y` in KiCad).
- Every CLI command (`place-set`, `place-move`, `route-manual`, `route-clear`, `pour`, `keepout`) and every `render` output—including `render --layers B.Cu`—stays in this same top-down front-view frame.
- With default origin `(100.0, 170.0)` mm on the KiCad sheet:
  - `x_kicad = origin_x + u`
  - `y_kicad = origin_y - v`

## Rotation, Component Sides, and `B.Cu` Mirroring

- Component `rot_deg` in `[0, 360)` is **counter-clockwise** on the top-down board view (matching KiCad's `(at x y rot)` angle).
- Placing a component on `back` (`B.Cu`) swaps `F.*` and `B.*` footprint layers, mirrors footprint-local **Y** (`ly_eff = -ly`) around the footprint origin (matching KiCad's bottom-side flip convention), and adds `(justify mirror)` to `B.SilkS` text so silkscreen reads normally from the underside of the physical board.
- Exact local-to-board transform (`Placement::local_to_board`) for `.kicad_mod` local coordinates `(lx, ly)` (`+lx` right, `+ly` down):
  - `ly_eff = ly` on `front`, `-ly` on `back`
  - `du = lx * cos(rot_deg) + ly_eff * sin(rot_deg)`
  - `dv = lx * sin(rot_deg) - ly_eff * cos(rot_deg)`
  - `(u, v) = (pl.u + du, pl.v + dv)`
- Concrete example at `(u, v) = (20.0, 10.0)`, `rot_deg = 0`:
  - A vertical 3-pad strip with local pads `1=(0, -2.54)`, `2=(0, 0)`, `3=(0, +2.54)` maps to `1=(20, 12.54)`, `2=(20, 10)`, `3=(20, 7.46)` on `front`, and flips vertically to `1=(20, 7.46)`, `2=(20, 10)`, `3=(20, 12.54)` on `back`.
  - A horizontal 3-pad strip (`SWCLK=(-2.54, 0)`, `GND=(0, 0)`, `SWDIO=(+2.54, 0)`) maps to `SWCLK=(17.46, 10)`, `GND=(20, 10)`, `SWDIO=(22.54, 10)` in top-down `(u, v)` on both sides; when inspecting the physical board bottom-side up (flipped horizontally around the vertical axis), `SWDIO` appears on the left and `SWCLK` on the right.

## Placement Constraints

Each component carries one of four placement constraints:
- `free`: Movable by `place-auto` and `place-move`.
- `locked`: Mechanical anchor; rejected with [anchor-locked](../rules/anchor-locked.md) if moved without unlocking.
- `slide_segment`: Restricted to a line segment `(a_u, a_v) .. (b_u, b_v)` (such as sliding a USB-C connector along the top board edge); out-of-range moves trigger [edge-slide-violation](../rules/edge-slide-violation.md).
- `region_box`: Restricted to `[u0, v0 .. u1, v1]`.

## Keepout Zones (`keepout`)

Keepout zones restrict placement, tracks, vias, or pours inside a polygon or rectangle (`--forbid footprints,tracks,vias,copperpour,all`). For routing guards such as protecting a crystal's `B.Cu` reference plane without triggering KiCad DRC errors against the protected circuit's own copper:
- `--router-only`: Enforced inside Kinection (router, fanout, pours, placement) and omitted from `.kicad_pcb` export.
- `--allow-nets "MCU.XIN,MCU.XOUT,GND"`: Exempts matching net names or glob patterns from track, via, and pour restrictions (also omitted from `.kicad_pcb` export because native KiCad keepouts cannot express net allowlists).

## Relocatable Blocks

Subsystems with tightly coupled placement and critical copper (for example an MCU with QSPI flash, crystal, SMPS inductor, and decoupling capacitors) can be grouped with `place-block`:
- Moving or rotating the block rigidly transforms every member component **and** every track/via carrying `block:<id>` provenance.
- Unlocked blocks participate in `place-auto` as rigid copper-preserving super-macros; lock a finalized block in place with `place-lock block:<id>` (and unlock with `place-lock block:<id> --unlock`).
- `place-block` reports all `boundary_nets` crossing between block members and external components so you can selectively reroute just those nets.

See also:
- [Placement Exploration & Capacity Estimation](placement.md)
- [Steerable Incremental Routing & Autorouter](routing.md)
