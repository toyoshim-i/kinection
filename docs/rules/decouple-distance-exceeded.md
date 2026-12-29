---
id: decouple-distance-exceeded
title: Decoupling Capacitor Exceeds Maximum Supply Pad Distance
aliases: [bypass-cap, nearby-distance]
category: rule
summary: Bypass capacitor pad is farther than max_distance_mm from its target IC supply pad.
---

# `decouple-distance-exceeded`

## Cause

A decoupling capacitor belonging to a Kinema `nearby` group is placed too far from the IC power pad it serves, increasing loop inductance.

## Remediation

1. Move the capacitor directly adjacent to the reported IC pad using `kinection place-move`, or unlock the capacitor and run `kinection place-auto`.
2. Ensure wide buses do not wrap between the IC supply pin and its bypass capacitor; consider locking a short direct stub with `route-manual --lock`.

See also:
- [Placement Exploration & Capacity Estimation](../guides/placement.md)
