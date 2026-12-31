---
name: kinection-pcb-layout
description: Headless, agent-native PCB placement, steerable routing, copper pours, and KiCad export.
---

# kinection

Run `kinection guide` to browse available documentation and topics.

## Available Topics

### Getting Started & Migration
- **overview**: How Kinection pairs with Kinema to drive headless, agent-native PCB placement and routing. (`kinection guide overview`)

### Guides & Best Practices
- **coordinates**: Board-frame (u, v) conventions, footprint local transforms, placement constraints, and relocatable blocks. (`kinection guide coordinates`)
- **finishing**: Zone pours, isolated island detection and stitching vias, stub cleanup, silkscreen layout, and KiCad DRC export. (`kinection guide finishing`)
- **mcp**: Running kinection as an MCP server with structured JSON diagnostics and inline PNG board previews. (`kinection guide mcp`)
- **placement**: Auto-placement, manual refinement, decoupling checks, channel capacity scoring, and snapshot comparison. (`kinection guide placement`)
- **routing**: Incremental bus routing, regional layer corridors, fanout, manual/serpentine traces, and bottleneck diagnostics. (`kinection guide routing`)
- **ui**: Using `kinection ui` to interactively observe live board edits and trigger CLI auto-placement and routing workflows in a browser. (`kinection guide ui`)
- **workflow**: Step-by-step workflow from Kinema IR synchronization through placement, routing, pours, and DRC sign-off. (`kinection guide workflow`)

### Diagnostics & Rules
- **anchor-locked**: Placement modification targeted a component whose constraint is locked. (`kinection explain anchor-locked`)
- **channel-capacity-deficit**: Geometric gap between adjacent obstacles cannot fit the number of ratsnest nets crossing it. (`kinection explain channel-capacity-deficit`)
- **courtyard-overlap**: Two components on the same board side have intersecting courtyards. (`kinection explain courtyard-overlap`)
- **decouple-distance-exceeded**: Bypass capacitor pad is farther than max_distance_mm from its target IC supply pad. (`kinection explain decouple-distance-exceeded`)
- **diffpair-skew-exceeded**: Routed differential pair P/N length difference or spacing exceeds its declared tolerance. (`kinection explain diffpair-skew-exceeded`)
- **edge-slide-violation**: Requested placement lies outside the component's allowed SlideSegment or RegionBox. (`kinection explain edge-slide-violation`)
- **footprint-not-found**: Referenced KiCad footprint Library:Name could not be resolved in fp-lib-table or search paths. (`kinection explain footprint-not-found`)
- **instance-not-found**: Referenced Kinema hierarchical instance path or RefDes does not exist in BoardState. (`kinection explain instance-not-found`)
- **keepout-violation**: Footprint, track, via, or pour intrudes into a keepout zone forbidding that item type. (`kinection explain keepout-violation`)
- **kicad-drc-violation**: kicad-cli pcb drc reported a physical design rule or connectivity error on the exported board. (`kinection explain kicad-drc-violation`)
- **length-limit-exceeded**: Routed trace length (including via barrel thickness) violates a max_length or skew_group rule. (`kinection explain length-limit-exceeded`)
- **net-not-found**: Referenced net name or bus selector matched zero nets in BoardState. (`kinection explain net-not-found`)
- **out-of-outline**: Courtyard, pad, track, or via violates the board outer contour or internal cutout clearance. (`kinection explain out-of-outline`)
- **outline-invalid**: Two or more internal board cutouts overlap or duplicate each other, which can cause self-intersecting Edge.Cuts geometry in KiCad DRC. (`kinection explain outline-invalid`)
- **pour-island-isolated**: A copper pour zone is split by signal tracks into disconnected islands or cannot reach a pour pad. (`kinection explain pour-island-isolated`)
- **route-infeasible**: No valid path exists between net endpoints even when ignoring negotiable peer nets. (`kinection explain route-infeasible`)
- **route-timeout**: Individual nets are reachable, but PathFinder negotiation did not resolve channel contention within iteration budget. (`kinection explain route-timeout`)

