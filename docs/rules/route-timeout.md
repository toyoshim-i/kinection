---
id: route-timeout
title: Negotiated Routing Reached Iteration Limit With Congestion
aliases: [unrouted, partial-route, bottleneck]
category: rule
summary: Individual nets are reachable, but PathFinder negotiation did not resolve channel contention within iteration budget.
---

# `route-timeout`

## Cause

Every unrouted net has at least one obstacle-free path in isolation, but too many nets compete for the same narrow corridor or via region (`requested_tracks` vs. `estimated_capacity` in the returned `bottleneck` object), or PathFinder negotiation stagnated/oscillated without reducing conflicts across consecutive iterations (reported via `bottleneck.crossing_pairs` and `bottleneck.hint`).

## Remediation

1. Inspect `bottleneck.between`, `bottleneck.layer`, `bottleneck.region`, `bottleneck.crossing_pairs`, and `bottleneck.hint`, and view `kinection render --zoom ...`.
2. Widen the physical channel by sliding a connector (`place-move`) or shifting an adjacent block (`place-block`).
3. Separate crossing buses onto orthogonal layers using `kinection corridor` (e.g. data bus on `B.Cu`, address bus on `F.Cu` with a dedicated hop box).
4. Increase `--iters` or `--shove-depth` if contention is nearly resolved (1–2 remaining overloaded CDT portals or conflicting nets), or revise pin order in Kinema when `crossing_pairs` indicates a bus permutation bottleneck.

See also:
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
