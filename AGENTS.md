# Agent Guidelines for `kinection`

This file is the single source of truth for architectural judgment, contract governance, crate layering, and code quality gates in the `kinection` workspace.

## Workspace Map

- **Core Model**: `crates/kinection-model` — Board Frame `(u, v)` mm state (`board.kinection.json`), geometry primitives, exact fixed-point CDT & Funnel shortest-path (`src/cdt.rs`), BVH & spatial grid (`src/spatial.rs`), design rules, net/component selectors, connectivity analysis, snapshots, and diagnostic codes.
- **KiCad Adapter**: `crates/kinection-kicad` — S-expression parser/writer, `.kicad_mod` / `fp-lib-table` footprint resolution, `kinema` IR / KiCad netlist / `kinema.toml` sync, deterministic `.kicad_pcb` / `.kicad_pro` / `.kicad_dru` export, and headless `kicad-cli` DRC & Gerber/fab generation.
- **Placement Engine**: `crates/kinection-place` — placement validation, interactive placement ops, relocatable physical blocks, three-stage macro + Nesterov analytical + simulated-annealing auto-placement (`src/auto_place/{mod,cluster,analytical,cost,anneal,tests}.rs`), and CDT-portal channel-capacity & pin-swap estimation.
- **Routing Engine**: `crates/kinection-route` — automatic pour-pad fanout, manual / differential-pair routing and clearance checks, serpentine length tuning, and multi-layer steerable gridless CDT topological + continuous Push-and-Shove autorouting (`src/autoroute/{mod,portal_graph,steiner,sketch,embed,shove,diffpair,diagnostics}.rs`).
- **Finishing & Rendering**: `crates/kinection-finish` — copper pours with island analysis and stitching vias, dangling-copper cleanup, collision-free silkscreen placement, and pure-Rust SVG/PNG rendering.
- **Local Web Frontend**: `crates/kinection-ui` — embedded pure-Rust HTTP + SSE server and interactive Canvas UI (`assets/{index.html,app.css,app.js}`) that observes `board.kinection.json` and runs the `kinection` CLI as a subprocess.
- **CLI & MCP Server**: `crates/kinection-cli` — thin CLI and `agent-man` stdio MCP adapter (`src/commands/{mod,board,place,route,finish}.rs`) plus embedded documentation consistency tests.
- **Key Docs**: [spec.md](spec.md), [docs/SUMMARY.md](docs/SUMMARY.md), `docs/guides/*.md`, `docs/rules/*.md`, [llms.txt](llms.txt), and [skills/kinection/SKILL.md](skills/kinection/SKILL.md).

---

## 1. Governance: Contract Changes & Issue Triage

### 1.1 Always Obtain Explicit User Approval for Contract or Spec Changes

**Never change user-facing contracts or downgrade specifications unilaterally.** Present the proposed change, rationale, measurements, and alternatives and obtain explicit user approval before editing code or docs whenever a change affects:

- CLI subcommands, flags, argument syntax, or exit behavior.
- MCP tool names, input schemas, or structured JSON response contracts.
- `board.kinection.json` persisted state schema or backward compatibility.
- Diagnostic rule codes (`docs/rules/*.md`) or KiCad `.kicad_pcb` / `.kicad_pro` / `.kicad_dru` output semantics.
- Technical simplifications or feature deferrals driven by performance, memory, or solver constraints.

### 1.2 Critically Evaluate Issues & Dogfooding Reports (Never Overfit)

**Do not treat GitHub Issues or single-board reports as blind implementation prompts.** Before writing code, evaluate:

1. **Ownership**: Does this belong in `kinection`, in `kinema` (netlist/IR/rules authoring), or in the caller's board workflow?
2. **Architectural Health**: Fix the root geometric, solver, or state-model cause instead of layering ad-hoc special cases on top of a broken invariant.
3. **Generality**: Never hardcode part numbers, board dimensions, net names, or footprint-specific hacks into the engine. Express general physical, geometric, or design-rule principles that work across arbitrary PCBs.

---

## 2. Crate Layering & Responsibilities

| Layer | What belongs here | Examples |
| --- | --- | --- |
| **`kinection-model`** | Canonical board state, Board Frame `(u, v)` mm geometry, selectors, design rules, connectivity, snapshots, and diagnostics. | `BoardState`, `Contour`, `Rect2D`, `DesignRules`, `select_nets`, `net_connectivity`, `Diagnostic`, `codes`. |
| **Domain Engines** (`kinection-kicad`, `kinection-place`, `kinection-route`, `kinection-finish`) | Self-contained PCB algorithms and KiCad I/O operating purely on `BoardState` without CLI or UI dependencies. | `sync_board_from_ir`, `auto_place`, `auto_route`, `tune_lengths`, `apply_copper_pour`, `render_board`, `run_kicad_drc`. |
| **Thin Interfaces** (`kinection-cli`, `kinection-ui`) | Argument parsing, MCP tool wiring, human/JSON formatting, live board observation, and CLI subprocess orchestration. | `commands/{board,place,route,finish}.rs`, `kinection ui` HTTP/SSE server and Canvas viewer. |

### Concrete rules

1. **Keep geometry, rules, and connectivity shared in `kinection-model`.** Do not duplicate selector parsing, net clearance lookup, or coordinate transforms across crates.
2. **Keep KiCad S-expression details isolated in `kinection-kicad`.** Placement, routing, finishing, and UI operate strictly in native Board Frame `(u, v)` mm coordinates.
3. **Keep `kinection-cli` and `kinection-ui` thin.** Never put routing, placement, or DRC algorithms in CLI command handlers or browser JavaScript; `kinection-ui` must stay reproducible by invoking the `kinection` CLI.
4. **Keep embedded docs in sync.** Any CLI flag, MCP tool, or diagnostic code change must update `docs/`, `llms.txt`, and `skills/kinection/SKILL.md` (enforced by `kinection-cli` unit tests).

---

## 3. Determinism, Scalability & Verification Guardrails

- **Determinism**: Use `deterministic_uuid`, deterministic ordering (`BTreeMap` / `BTreeSet` or stable sorts), and explicit seeds so repeated runs produce identical `board.kinection.json` and `.kicad_pcb` output.
- **Scalability & Bounded Search**: Keep hot loops incremental and bounded — reuse scratch buffers (e.g., generation-stamped `AstarScratch`), score placement moves incrementally via reverse indices, and enforce explicit iteration or time budgets (`max_iters`, `max_seconds`).
- **Physical Ground Truth**: Validate real exported copper, pours, diffpairs, and clearances against `kicad-cli pcb drc` in integration tests rather than trusting internal approximations alone.

---

## 4. File Length Limit (2,500 Lines), Module Structure & Anti-Bypass Rules

### Why the 2,500-line hard limit exists

Every `.rs`, `.js`, `.css`, and `.html` source file MUST stay **`<= 2500` lines**. Oversized files consume excessive agent context, trigger premature context compaction, and degrade reasoning accuracy. When `.githooks/pre-commit` rejects an oversized file, shift intentionally into a clean refactoring pass while the file's context is still warm and finish the split properly before committing.

### Forbidden bypasses (do NOT do these)

- **No mechanical suffix/overflow filenames**: Never create files such as `*_ext.rs`, `*_ext2.rs`, `*_part2.rs`, `part2.rs`, `*_extra.rs`, `*_more.rs`, `*_2.rs`, `app-2.js`, or issue-numbered files such as `*_123.rs` / `issue123.rs` (newly added files matching these patterns are rejected by `.githooks/pre-commit`).
- **No parking helpers in unrelated files**: Never dump functions or styles into another module solely because that file has spare lines below 2,500.

### Required refactoring order when a file exceeds 2,500 lines

1. **Extract tests first**: If a `.rs` file contains a large `#[cfg(test)]` block, move unit tests into a sibling or submodule `tests.rs` (or a topic-named `tests/` integration test file, never `part2.rs`).
2. **Split by domain responsibility**: Convert `<module>.rs` into `<module>/mod.rs` and extract cohesive submodules named after what they own (as done for `crates/kinection-route/src/autoroute/` and `crates/kinection-cli/src/commands/`), or split UI assets by functional concern (e.g., canvas viewport, inspector panel, job log).

---

## 5. Verification & Pre-Commit Checks

This repository configures `core.hooksPath = .githooks`. Never bypass `.githooks/pre-commit` with `--no-verify`. All commits must pass:

- **File length & naming checks**: Every staged `.rs`, `.js`, `.css`, and `.html` file `<= 2500` lines, and no newly added mechanical overflow or issue-numbered filenames (Section 4).
- **Formatting**: `rustfmt --edition 2021 --check` on staged `.rs` files (`cargo fmt --all -- --check` across the workspace) with zero diffs.
- **Linting**: `cargo clippy --workspace --all-targets -- -D warnings` with zero warnings.
- **Tests**: Run `cargo test --workspace --release` (or affected crate tests plus `cargo test -p kinection-cli --bin kinection` when docs, CLI, or MCP tools change).
