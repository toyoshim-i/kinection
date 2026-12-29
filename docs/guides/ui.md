---
id: ui
title: Human Web UI & Live Co-Pilot Observation
aliases: [gui, web-ui, frontend, viewer, watch]
category: guides
summary: Using `kinection ui` to interactively observe live board edits and trigger CLI auto-placement and routing workflows in a browser.
---

# Human Web UI & Live Co-Pilot Observation

While `kinection` is headless and agent-native by default, engineers can launch the embedded local web workbench at any time to visually inspect the board, watch an AI agent's live MCP/CLI progress in real time, or trigger automated placement and routing runs with reproducible CLI logging.

## Launching the Local Web Workbench

```bash
kinection ui --board board.kinection.json --open
```

Options:
- `--board <PATH>` (`-b`): Path to `board.kinection.json` to watch and operate on (default: `board.kinection.json`). Can be started even before `init` creates the file.
- `--host <ADDR>`: Local bind address (default: `127.0.0.1`).
- `--port <PORT>` (`-p`): TCP port (default: `3210`; pass `0` for an ephemeral OS-assigned port).
- `--open`: Open the UI URL in the default desktop browser on startup.

Because the UI is served over pure HTTP + Server-Sent Events (SSE) with zero native GUI library dependencies, it works out of the box on Linux, macOS, Windows, WSL2, and remote SSH port-forwarding (`ssh -L 3210:127.0.0.1:3210 ...`).

## Core Capabilities

1. **Real-Time File-Watch Observation**: Whenever an external AI coding agent (via `kinection mcp`) or another terminal modifies `board.kinection.json`, the server detects the content hash change and pushes a `board_changed` SSE event so the HTML5 Canvas refreshes immediately.
2. **Interactive Board Frame `(u, v)` Canvas**:
   - Wheel zoom-to-cursor, pointer drag pan, `Fit` (`F`), and live `(u, v)` mm + KiCad `(x, y)` sheet readout.
   - Layer visibility toggles (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`) and overlays for copper pours, tracks, pads, vias, courtyards, ratsnest, channel-capacity bottleneck cuts, corridors/keepouts, and RefDes labels.
   - Hover and click inspection of components, pads, tracks, vias, and nets.
3. **CLI Workflow Triggering & Reproducible Command Log**:
   - Run individual stages (`init`, `outline`, `sync`, `place-auto`, `estimate`, `fanout`, `route-auto`, `route-tune`, `pour`, `cleanup`, `silk`, `export-kicad`, `drc`, `snapshot`) or the full auto-layout pipeline from the left sidebar.
   - Every action invokes the `kinection` CLI subprocess directly and records the exact reproducible `kinection ...` command line, execution time, and stdout/stderr output in the bottom **CLI Command Log** drawer.
4. **Clickable Spatial Diagnostics**:
   - Clicking any diagnostic or bottleneck alert zooms and flashes the exact `(u, v)` location or bounding region on the PCB canvas, and **Explain** displays the embedded [diagnostic remediation guide](overview.md) in place.

See also:
- [End-to-End Physical Layout Workflow](workflow.md)
- [MCP Server Setup & Multimodal Loop](mcp.md)
