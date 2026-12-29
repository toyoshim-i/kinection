---
id: edge-slide-violation
title: Placement Violates Slide or Region Constraint
aliases: [slide-out-of-bounds, region-violation]
category: rule
summary: Requested placement lies outside the component's allowed SlideSegment or RegionBox.
---

# `edge-slide-violation`

## Cause

A component constrained to slide along a line segment (`--slide u0,v0,u1,v1`) or stay inside a bounding region (`--region u0,v0,u1,v1`) was moved to coordinates outside its permitted domain.

## Remediation

- Project the target position onto the allowed segment or box bounds.
- Update or clear the constraint via `kinection place-set` if the mechanical envelope changed.

See also:
- [Board Coordinates, Blocks & Constraints](../guides/coordinates.md)
