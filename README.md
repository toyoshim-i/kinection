# kinection

> **Headless, Agent-Native PCB Placement and Routing Engine**

`kinection` is an offline physical PCB design toolchain built in Rust for AI coding agents and hardware engineers. Paired with [`kinema`](https://github.com/toyoshim-i/kinema), it ingests elaborated circuit descriptions directly—without going through KiCad's GUI schematic or PCB editors—and drives the complete physical layout loop over CLI and Model Context Protocol (MCP):

- **Direct Kinema Sync**: Resolves `.kicad_mod` footprints via `fp-lib-table` and synchronizes `kinema ir --json` by stable instance UUID while preserving existing placements, blocks, and locked copper.
- **Interactive Auto + Manual Placement**: Combines hierarchical and decoupling-aware auto-placement with mechanical anchors, edge-sliding connectors, relocatable blocks (shifting components and critical internal copper as a unit), and fast geometric channel-capacity estimation.
- **Steerable Incremental Routing**: Supports automatic pour-pad fanout, manual/differential-pair/serpentine routing, and multi-layer variable-width octilinear PathFinder routing steered by regional layer corridors and via boxes, returning structured bottleneck diagnostics (`infeasible` vs. `timeout`, conflict regions, capacity estimates, lengths, and skew).
- **Board Finishing & Multimodal Views**: Performs copper pour island analysis and stitching-via placement, dangling stub cleanup, collision-free silkscreen layout, pure-Rust SVG/PNG rendering (returned inline over MCP), deterministic `.kicad_pcb` export, and headless `kicad-cli` DRC verification.

## Getting Started

- **Specification**: Read [`spec.md`](spec.md) for the complete architectural design.
- **In-CLI Guides**: Run `kinection guide` to browse embedded documentation topics, or `kinection explain <CODE>` for diagnostic remediations.
- **MCP Server**: Run `kinection mcp` to launch the stdio Model Context Protocol server.
- **Contributor Hooks**: Enable local pre-commit gates (file size/naming, `rustfmt`, and `clippy`) with `git config core.hooksPath .githooks`. See [`AGENTS.md`](AGENTS.md) for guidelines.

## License

MIT OR Apache-2.0
