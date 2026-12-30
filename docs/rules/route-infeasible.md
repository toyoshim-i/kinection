---
id: route-infeasible
title: Net Topologically Unreachable Against Fixed Obstacles
aliases: [unreachable-net, blocked-pad]
category: rule
summary: No valid path exists between net endpoints even when ignoring negotiable peer nets.
---

# `route-infeasible`

## Cause

Obstacle-only search proved that the net's disconnected pad clusters cannot reach each other because of fixed obstacles (when a tight CDT gap is identified, `details.narrowest_passage` reports `{ layer, location, available_mm, required_mm }`):
- A fine-pitch pad or power corridor is completely boxed in by locked tracks, vias, footprint copper graphics (`net_tie_pad_groups`), solder-mask openings, or neighboring pads (`track_width + 2 * clearance` exceeds the available gap even after stepping down to netclass `min_width_mm`).
- A `corridor` hard-blocked every copper layer (`cost < 0`) or excluded all reachable `via_regions` around a pad.
- A keepout or board cutout completely severs the path.

## Remediation

1. Inspect the reported pad coordinates, `narrowest_passage`, and blocking items using `kinection render --zoom u0,v0,u1,v1`.
2. Relax overly restrictive `corridor` layer or via-region bounds around the endpoint pads so pads can escape.
3. Configure netclass `min_width` in `kinema.toml` so wide power trunks can neck cleanly through narrow passages (and auto-widen open segments back to nominal width), or run `route-auto --ripup-unlocked` if earlier unlocked phases fenced the pad in.

See also:
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
