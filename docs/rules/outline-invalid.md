---
id: outline-invalid
title: Board Outline or Internal Cutouts Overlap or Duplicate
aliases: [cutout-overlap, duplicate-cutout, invalid-outline]
category: rule
summary: Two or more internal board cutouts overlap or duplicate each other, which can cause self-intersecting Edge.Cuts geometry in KiCad DRC.
---

# `outline-invalid`

## Cause

Two internal cutouts in `board.outline.cutouts` overlap or share identical boundaries (for example, from repeated manual `--cutout-*` additions or legacy imports). KiCad DRC rejects self-intersecting `Edge.Cuts` contours with `invalid_outline`.

## Remediation

- Re-import the clean board outline and cutouts from KiCad with `kinection outline --from-kicad <board.kicad_pcb>` (which replaces existing cutouts atomically).
- Or clear and re-specify cutouts with `kinection outline --clear-cutouts --cutout-...`.

See also:
- [Board Coordinates, Blocks & Constraints](../guides/coordinates.md)
