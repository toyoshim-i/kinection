---
id: courtyard-overlap
title: Component Courtyard Overlap
aliases: [overlap, collision]
category: rule
summary: Two components on the same board side have intersecting courtyards.
---

# `courtyard-overlap`

## Cause

Two footprints placed on the same side (`front` or `back`) have overlapping courtyard polygons, risking assembly collision or solder bridging.

## Remediation

1. Inspect the reported pair and coordinates with `kinection render --zoom u0,v0,u1,v1`.
2. Separate the components with `kinection place-move`, or unlock them and run `kinection place-auto`.

See also:
- [Placement Exploration & Capacity Estimation](../guides/placement.md)
