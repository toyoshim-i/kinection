---
id: finishing
title: Copper Pours, Silkscreen & KiCad Export
aliases: [pour, stitch, silk, export, drc, gerber]
category: guide
summary: Zone pours, isolated island detection and stitching vias, stub cleanup, silkscreen layout, and KiCad DRC export.
---

# Copper Pours, Silkscreen & KiCad Export

## Copper Pours & Island Stitching (`pour`)

Add ground or power pours across `F.Cu`, `B.Cu`, or inner planes:

```bash
kinection pour --net GND --layers F.Cu,B.Cu --inset 0.35 --stitch-pitch 4.0
```

`pour` evaluates flooded copper connectivity around pads, footprint copper graphics (`net_tie_pad_groups`), solder-mask openings, tracks, vias, cutouts, and keepouts:
- Automatically places stitching vias on a clearance-safe grid where front/back pours of the same net overlap (staying clear of non-pad solder-mask openings and foreign footprint copper).
- Detects isolated pour islands or unreached pour pads and emits [pour-island-isolated](../rules/pour-island-isolated.md) with coordinates so you can add a return bridge or adjust blocking tracks.
- Reports thermal-relief pads with fewer than 2 unobstructed spokes (`starved_thermals`). Use `--pad-connect REF.PAD=solid|thermal|none` or `--net-connect NET=solid|thermal|none` to persist per-pad/per-net `(zone_connect ...)` overrides, or pass `--fix-starved` to automatically switch starved pads to `none` (when already connected by a track/via) or `solid`.

## Cleanup & Reference Silkscreen (`cleanup`, `silk`)

- `kinection cleanup` prunes dangling unlocked track stubs and zero-length segments left behind by partial edits.
- `kinection silk --auto` places Reference Designator labels via a 0.2 mm grid search in most-constrained-first order with automatic text-height fallback (`1.0 -> 0.8 -> 0.7 mm`) while avoiding exposed pads, vias, board edges, neighboring courtyards, and other labels (add `--hide-unresolved` to suppress any label that remains crowded; `--json` lists `unresolved_refs`). Individual labels can be nudged, resized, or hidden with `kinection silk --set U1=0.0,3.2,0 --size 0.8`.
- `kinection render --layers B.Cu --mirror-back` flips the rendered view horizontally so `B.Cu` / `B.SilkS` layouts can be inspected as seen looking at the underside of the physical board.

## Deterministic KiCad Export & DRC (`export-kicad`, `drc`)

- `kinection audit --json` runs read-only signal-integrity and physical checks across routed and poured copper: decoupling/nearby GND return-path loop ratios (`> 1.5x` straight-line), differential-pair opposite-layer crossings, parallel aggressor runs, reference-plane coverage %, isolated pour islands trapping active pads or vias, footprint copper-graphic clearance (`net_tie_pad_groups`), solder-mask opening intrusion, and 90-degree corners (flagging clock/crystal/diffpair nets as high priority).
- `kinection export-kicad -o board.kicad_pcb` emits a complete KiCad 9/10 PCB file preserving Kinema UUIDs (`/<uuid>`) for `kinema check --strict`. When the board contains copper zones and `kicad-cli` is available, `export-kicad` automatically refills them via `kicad-cli pcb drc --refill-zones --save-board` and removes leftover `~*.lck` files (pass `--no-refill-zones` to skip refill; a reminder is printed whenever zones remain unfilled).
- `kinection drc` exports the board and runs `kicad-cli pcb drc --format json --refill-zones`, translating any KiCad violations back into Board Frame `(u, v)` coordinates and Kinema instance paths ([kicad-drc-violation](../rules/kicad-drc-violation.md)).

See also:
- [End-to-End Physical Layout Workflow](workflow.md)
- [Steerable Incremental Routing & Autorouter](routing.md)
