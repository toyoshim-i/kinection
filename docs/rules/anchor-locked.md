---
id: anchor-locked
title: Attempted to Move Locked Anchor Component
aliases: [locked-component]
category: rule
summary: Placement modification targeted a component whose constraint is locked.
---

# `anchor-locked`

## Cause

`place-move` or `place-align` targeted a component marked `locked` (typically a mechanical edge connector, mounting feature, or finalized sub-circuit).

## Remediation

- Keep mechanical anchors fixed and adjust neighboring movable components instead.
- If the anchor truly needs relocation, unlock it explicitly with `kinection place-lock --unlock <path>` first.

See also:
- [Board Coordinates, Blocks & Constraints](../guides/coordinates.md)
