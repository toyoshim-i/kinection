---
id: channel-capacity-deficit
title: Routing Channel Capacity Below Requested Track Demand
aliases: [bottleneck-estimate, congestion]
category: rule
summary: Geometric gap between adjacent obstacles cannot fit the number of ratsnest nets crossing it.
---

# `channel-capacity-deficit`

## Cause

During `kinection estimate`, the open geometric gap between two components, a keepout, or a board edge has fewer available routing lanes (`estimated_capacity`) than the crossing ratsnest demand (`requested_tracks`).

## Remediation

1. Slide or shift one of the bounding components (`place-move` or `place-block`) to widen the channel before running `route-auto`.
2. Split bus traffic across `F.Cu` and `B.Cu` (or inner layers) using a `corridor`.
3. If pin order forces unnecessary crossovers, reassign swappable GPIOs in Kinema `.v` and re-sync.

See also:
- [Placement Exploration & Capacity Estimation](../guides/placement.md)
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
