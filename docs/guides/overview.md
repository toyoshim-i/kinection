---
id: overview
title: Kinection Overview & Core Principles
aliases: [getting-started, intro, principles, kinema]
category: getting-started
summary: How Kinection pairs with Kinema to drive headless, agent-native PCB placement and routing.
---

# Kinection Overview & Core Principles

`kinection` is an offline, headless physical PCB layout engine built for AI coding agents and hardware engineers. Paired with `kinema` (circuit description in structural Verilog), `kinection` covers the full physical design loop without opening KiCad's GUI editors:

1. **Direct Kinema Synchronization**: Import `kinema ir --json` and `kinema.toml` directly into `board.kinection.json`, resolving `.kicad_mod` footprints via `fp-lib-table` while preserving placement and locked copper by UUID.
2. **Interactive Placement Exploration**: Combine mechanical anchors, edge-sliding connectors, relocatable subsystem blocks, and seeded auto-placement with millisecond channel-capacity estimation.
3. **Steerable Incremental Routing**: Generate pour-pad fanout, author critical manual/differential-pair/length-tuned copper, and steer multi-layer variable-width octilinear PathFinder routing with regional layer corridors and via regions.
4. **Board Finishing & Export**: Flood and stitch copper pours, prune dangling stubs, place reference designator silkscreen, inspect SVG/PNG board views, export deterministic `.kicad_pcb` files, and verify with headless `kicad-cli pcb drc`.

## Core Principles

- **Logical Ground Truth Remains in Kinema**: Never edit pad-to-net connectivity on the board. Fix electrical changes in `.v` and re-run `kinection sync`.
- **Native Physical Ground Truth**: `board.kinection.json` stores placement constraints, relocatable blocks, corridors, and copper provenance tags (`manual`, `fanout`, `block:<id>`, `auto:<group>:<phase>`). Treat `board.kicad_pcb` as a deterministic export artifact.
- **Actionable Multimodal Feedback**: Use `inspect`, `estimate`, `route-auto`, and `render` to combine structured bottleneck JSON with zoomed board previews.

See also:
- [End-to-End Physical Layout Workflow](workflow.md)
- [Board Coordinates, Blocks & Constraints](coordinates.md)
- [MCP Server Setup & Multimodal Loop](mcp.md)
- [Human Web UI & Live Co-Pilot Observation](ui.md)
