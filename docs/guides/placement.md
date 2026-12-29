---
id: placement
title: Placement Exploration & Capacity Estimation
aliases: [place, decoupling, capacity, estimate, snapshots]
category: guide
summary: Auto-placement, manual refinement, decoupling checks, channel capacity scoring, and snapshot comparison.
---

# Placement Exploration & Capacity Estimation

## Recommended Placement Order

1. **Mechanical Anchors**: Lock edge connectors, mounting features, switches, and jacks with `place-set ... --lock` or `--slide`.
2. **Relocatable Blocks**: Position reusable IC subsystems with `place-block`.
3. **Automated Global & Local Placement**: Run `place-auto` across remaining components (or scope to a hierarchy prefix such as `--prefix AUD_L.`). `place-auto` clusters hierarchical modules, pulls `nearby_groups` bypass capacitors next to their supply pads, avoids courtyard/keepout collisions, and reserves inter-IC routing channels.
4. **Targeted Manual Refinement**: Use `place-move`, `place-align` (for resistor arrays or bus buffer rows), and `place-lock` after inspecting `render` and `estimate`.

## Fast Pre-Route Capacity Scoring (`estimate`)

Before spending routing iterations on a dense layout, run `kinection estimate`:
- Checks [courtyard-overlap](../rules/courtyard-overlap.md), [out-of-outline](../rules/out-of-outline.md), [keepout-violation](../rules/keepout-violation.md), and [decouple-distance-exceeded](../rules/decouple-distance-exceeded.md).
- Evaluates geometric bottleneck cuts between neighboring components, keepouts, and board edges, comparing crossing ratsnest demand (`requested_tracks`) against available clearance lanes (`estimated_capacity`). Any cut with insufficient lanes emits [channel-capacity-deficit](../rules/channel-capacity-deficit.md).

## Non-Destructive What-If Exploration (`snapshot`)

Save candidate layouts and compare metrics without disturbing your baseline:

```bash
kinection snapshot --save usb_center
kinection place-move USB.J_USB --to 72.6,52.26
kinection snapshot --compare usb_center
```

See also:
- [Board Coordinates, Blocks & Constraints](coordinates.md)
- [Steerable Incremental Routing & Autorouter](routing.md)
