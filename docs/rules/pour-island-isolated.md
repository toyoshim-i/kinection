---
id: pour-island-isolated
title: Isolated Copper Pour Island or Unconnected Pour Pad
aliases: [ground-island, return-path]
category: rule
summary: A copper pour zone is split by signal tracks into disconnected islands or cannot reach a pour pad.
---

# `pour-island-isolated`

## Cause

Dense signal tracks cut completely across a copper pour layer (`GND`, `AGND`, etc.), isolating a flooded copper region or leaving a ground pad disconnected from the main return plane.

## Remediation

1. Run `kinection fanout` before signal routing so SMD ground pads drop immediately to the opposite pour layer.
2. Increase stitching density (`kinection pour --stitch-pitch 3.0`) where front and back pours overlap.
3. Bridge isolated analog or digital return islands with a dedicated return trace/via (`kinection route-manual --net GND ...`) or reroute the slicing track to the opposite layer.

See also:
- [Copper Pours, Silkscreen & KiCad Export](../guides/finishing.md)
