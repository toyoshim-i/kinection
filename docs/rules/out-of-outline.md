---
id: out-of-outline
title: Item Extends Outside Board Outline or Into Cutout
aliases: [board-edge, overhang]
category: rule
summary: Courtyard, pad, track, or via violates the board outer contour or internal cutout clearance.
---

# `out-of-outline`

## Cause

A physical item extends beyond the `Edge.Cuts` outer contour, crosses an internal slot/cutout, or violates `edge_clearance_mm`. Note that overhanging edge-mount connectors should anchor their body inside the outline unless explicitly locked as overhanging anchors.

## Remediation

- Move the offending component or copper inward with `place-move` or `route-clear` + `route-auto`.
- Verify the board dimensions defined via `kinection outline`.

See also:
- [Board Coordinates, Blocks & Constraints](../guides/coordinates.md)
