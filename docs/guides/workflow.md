---
id: workflow
title: End-to-End Physical Layout Workflow
aliases: [pipeline, stages, howto]
category: guide
summary: Step-by-step workflow from Kinema IR synchronization through placement, routing, pours, and DRC sign-off.
---

# End-to-End Physical Layout Workflow

## Stage 1: Initialize Board & Mechanical Outline

Create `board.kinection.json` and define the board outline and mechanical keepouts in Board Frame `(u, v)` millimeters:

```bash
kinection init --name cartridge --layers 2 --thickness 1.2 --preset jlcpcb-2layer
kinection outline --rect 0,0,90,56.8
kinection keepout --add slot --rect 37.5,33.9,42.5,35.9 --forbid footprints
```

## Stage 2: Synchronize Directly from Kinema

Export `ir.json` from `kinema` and synchronize footprints, nets, `nearby_groups`, and netclasses:

```bash
kinema ir --json > target/ir.json
kinection sync --ir target/ir.json --kinema-toml kinema.toml
```

## Stage 3: Placement Exploration & Capacity Check

Anchor fixed connectors, optionally group or import relocatable blocks, run auto-placement on remaining parts, and check channel capacities before routing:

```bash
kinection place-set J_SLOT=45.0,10.7,0 --lock
kinection place-set USB.J_USB=72.6,52.26,180 --slide 20.0,52.26,80.0,52.26
kinection place-auto --seed 42
kinection estimate
kinection render -o target/placement.png
```

Use `kinection snapshot --save cand_a` before trying alternative placements (`kinection place-move` or `kinection place-block`).

## Stage 4: Fanout, Critical Copper & Steerable Routing

Fan out ground/pour pads, lock any manual or length-matched critical traces, define regional layer corridors for buses, and route incrementally:

```bash
kinection fanout --nets GND,AGND
kinection corridor --name data_bus --nets "G[16..24]" --layer-cost F.Cu=-1,B.Cu=1.0 --region B.Cu:21.6,25.8,45.0,31.9:1.0
kinection route-auto --nets "CHR[*]"
kinection route-auto --ripup-unlocked
```

If `route-auto` reports [route-timeout](../rules/route-timeout.md) or [route-infeasible](../rules/route-infeasible.md), inspect the returned `bottleneck` JSON and zoomed `render` output to decide whether to slide a part, widen a corridor, or revise pin assignments in Kinema.

## Stage 5: Copper Pours, Silkscreen, Export & DRC Sign-off

```bash
kinection pour --net GND --layers F.Cu,B.Cu --stitch-pitch 4.0
kinection cleanup
kinection silk --auto
kinection export-kicad -o board.kicad_pcb
kinection drc --kicad-pcb board.kicad_pcb
```

Finally, run `kinema check --strict` to confirm pad-partition equivalence and zero DRC errors.

See also:
- [Placement Exploration & Capacity Estimation](placement.md)
- [Steerable Incremental Routing & Autorouter](routing.md)
- [Copper Pours, Silkscreen & KiCad Export](finishing.md)
