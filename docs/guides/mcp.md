---
id: mcp
title: MCP Server Setup & Multimodal Loop
aliases: [mcp-server, agent-setup, claude, antigravity]
category: guide
summary: Running kinection as an MCP server with structured JSON diagnostics and inline PNG board previews.
---

# MCP Server Setup & Multimodal Loop

`kinection` embeds a standard Model Context Protocol (MCP) server over `stdio` powered by `agent-man`:

```bash
kinection mcp
```

## Client Configuration

```json
{
  "mcpServers": {
    "kinema": {
      "command": "kinema",
      "args": ["mcp"]
    },
    "kinection": {
      "command": "kinection",
      "args": ["mcp"]
    }
  }
}
```

## Multimodal Agent Feedback Loop

Every layout and inspection tool returns structured JSON (`structuredContent`) so agents can inspect metrics programmatically, and `render` (as well as `--render` on `place-auto` and `route-auto`) attaches a pure-Rust PNG image block directly in the MCP response:

1. Call `sync` after `kinema` generates `ir.json`.
2. Call `place-set` for anchors, then `place-auto` and `render` / `estimate` to inspect courtyard layout and channel capacities visually and numerically.
3. Refine specific components with `place-move`, `place-align`, or `place-block`, saving branches with `snapshot`.
4. Call `fanout`, `corridor`, and `route-auto` per net group; zoom into any conflict region with `render` (`zoom: "40,18,82,34"`).
5. Finish with `pour`, `cleanup`, `silk`, `export-kicad`, and `drc`, then verify logical equivalence with `kinema`'s `check` (`strict: true`).

See also:
- [Kinection Overview & Core Principles](overview.md)
- [End-to-End Physical Layout Workflow](workflow.md)
