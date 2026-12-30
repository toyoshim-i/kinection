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
2. **Relocatable Blocks**: Group tightly coupled IC subsystems (and optional pre-routed `block:<id>` copper) with `place-block`. Leave blocks unlocked to let `place-auto` translate and rotate them rigidly as super-macros, or lock a positioned block with `place-lock block:<id>`.
3. **Automated Three-Stage Placement (`place-auto`)**: Run `place-auto` across remaining components (or scope with `--patterns "AUD_L.*"`). `place-auto` clusters hub ICs with their `nearby_groups` bypass capacitors and crystal + load-cap sub-clusters so fine-pitch signal rows stay unobstructed, pairs differential-pair series passives symmetrically, weights wirelength by net criticality (crystals, diffpairs, `max_lengths`, `skew_groups`, power), discourages fold-backs along 2-pin series signal chains, groups split pour domains (such as `AGND`) while pulling bridging NetTies toward the domain boundary, runs Nesterov analytical global placement with pin-orientation torque to untwist facing buses, and refines poses via spatial-grid Simulated Annealing and zero-temperature legalization. Pass `--sides passives-back` to allow 2-pin passives and decoupling capacitors onto `B.Cu` (such as directly beneath QFN supply pads), or `--sides both` for full double-sided placement.
4. **Targeted Manual Refinement**: Use `place-move`, `place-align` (for resistor arrays or bus buffer rows), and `place-lock` after inspecting `render` and `estimate`.

## Fast Pre-Route Capacity & Crossing Scoring (`estimate`)

Before spending routing iterations on a dense layout, run `kinection estimate`:
- Checks [courtyard-overlap](../rules/courtyard-overlap.md), [out-of-outline](../rules/out-of-outline.md), [keepout-violation](../rules/keepout-violation.md), and [decouple-distance-exceeded](../rules/decouple-distance-exceeded.md).
- Builds an exact Constrained Delaunay Triangulation (CDT) over obstacles to evaluate portal bottleneck cuts between neighboring components, keepouts, and board edges, comparing crossing ratsnest demand (`requested_tracks`) against available clearance lanes (`estimated_capacity`), and emits [channel-capacity-deficit](../rules/channel-capacity-deficit.md) on overloaded cuts.
- Counts same-layer `ratsnest_crossings` and reports advisory `pin_swap_hints` when swapping two pins on a component bank in Kinema `.v` can untangle bus crossovers before routing.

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
