---
id: routing
title: Steerable Incremental Routing & Autorouter
aliases: [partial-routing, autorouter, corridors, fanout, length-matching, diffpair]
category: guide
summary: Incremental bus routing, regional layer corridors, fanout, manual/serpentine traces, and bottleneck diagnostics.
---

# Steerable Incremental Routing & Autorouter

## Incremental Phased Strategy

Dense 2-layer and 4-layer boards route best in ordered phases rather than a single unstructured pass:

1. **Pour-Net & Staggered Fanout (`fanout`)**: Give SMD `GND`/`AGND` pads short escape stubs and vias before signal routing so signals never box them in. On fine-pitch QFN/QFP parts (e.g., 0.40 mm pitch), you can optionally pre-escape rows with `fanout --component MCU.U_MCU --stagger`, or let the gridless autorouter allocate staggered two-column escape slots automatically.
2. **Critical Manual, Coupled Diff-Pair & Tuned Copper (`route-manual`, `route-auto`, `route-tune`)**: Route differential pairs (either manually via `route-manual --diffpair` or automatically via `route-auto` on `board.rules.diffpairs`, supporting both single-layer coupled ribbons and multi-layer symmetric twin-via transitions), SMPS loops, crystal guards, or length-matched QSPI buses first and mark them `--lock` (or attach them to a block).
3. **Steered Gridless Bus Phases (`corridor` + `route-auto`)**: Route ordered buses (`CHR[*]`, `G[0..26]`) using `RoutingCorridor` rules to assign dedicated layer lanes and via regions. `route-auto` builds a multi-layer CDT portal graph, negotiates River-Routed Rubber-Band Sketches, embeds chamfered octilinear tracks (with zero 90-degree corners), and packs tight channels via continuous geometric Push-and-Shove (`--iters`, `--shove-depth`, `--max-seconds`).
4. **Power & Remaining Signals (`route-auto --ripup-unlocked`)**: Route wider power nets (automatically necking down into fine-pitch pads and widening open trunks) and remaining signals, allowing local rip-up and repair of earlier unlocked auto-routed nets while strictly preserving locked, manual, fanout, and block copper.

## Corridor Steering (`corridor`)

A corridor assigns per-layer base step costs (`< 0` forbids the layer outside explicit regional overrides; `> 0` scales step cost), regional boxes `(layer, u0, v0, u1, v1, cost)`, and optional `via_regions`:
- Keep a data bus exclusively on `B.Cu` inside a horizontal band by setting `F.Cu=-1, B.Cu=-1` globally and enabling `F.Cu` only around endpoint fanouts plus `B.Cu` inside the band.
- Keep address lines on `F.Cu` (`F.Cu=1.0, B.Cu=-1`) while allowing `B.Cu` crossovers only inside a disjoint `HOP` box.

## Interpreting Routing Diagnostics

When `route-auto` cannot complete every net, it distinguishes two root causes:
- [route-infeasible](../rules/route-infeasible.md): Even ignoring negotiable peer nets, fixed obstacles, keepouts, or hard corridor masks leave no valid path between pad clusters.
- [route-timeout](../rules/route-timeout.md): Each net is individually reachable, but multiple nets compete for a narrow channel (`requested_tracks > estimated_capacity`). Inspect the reported `bottleneck` (`layer`, `region`, `between`, `competing_nets`) and zoomed `render --zoom u0,v0,u1,v1` view.

See also:
- [Placement Exploration & Capacity Estimation](placement.md)
- [Copper Pours, Silkscreen & KiCad Export](finishing.md)
