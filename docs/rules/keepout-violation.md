---
id: keepout-violation
title: Physical Item Violates Keepout Zone
aliases: [keepout]
category: rule
summary: Footprint, track, via, or pour intrudes into a keepout zone forbidding that item type.
---

# `keepout-violation`

## Cause

A component courtyard, track, via, or copper pour intersects a `KeepoutZone` (such as an enclosure rib notch or antenna clearance region) that forbids that item class on the active layer.

## Remediation

- Relocate the component outside the keepout polygon or reroute tracks around it.
- Check keepout permissions (`footprints`, `tracks`, `vias`, `copperpour`) with `kinection inspect`.

See also:
- [Board Coordinates, Blocks & Constraints](../guides/coordinates.md)
