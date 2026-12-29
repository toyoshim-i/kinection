---
id: kicad-drc-violation
title: Downstream KiCad DRC Violation
aliases: [drc-error, unconnected-items]
category: rule
summary: kicad-cli pcb drc reported a physical design rule or connectivity error on the exported board.
---

# `kicad-drc-violation`

## Cause

`kicad-cli pcb drc --refill-zones` detected a clearance, track-width, hole-to-hole, board-edge, silk-over-copper, or unconnected-items violation on the exported `.kicad_pcb`.

## Remediation

1. Inspect the Board Frame `(u, v)` coordinates and affected nets/instances translated by `kinection drc`, and zoom in with `kinection render --zoom u0,v0,u1,v1`.
2. Run `kinection cleanup` to prune dangling track stubs, `kinection silk --auto` to clear silk-over-pad warnings, or clear and reroute the offending net with `route-clear` + `route-auto`.

See also:
- [Copper Pours, Silkscreen & KiCad Export](../guides/finishing.md)
