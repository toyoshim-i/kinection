---
id: instance-not-found
title: Component Instance Not Found
aliases: [unknown-instance, unknown-refdes]
category: rule
summary: Referenced Kinema hierarchical instance path or RefDes does not exist in BoardState.
---

# `instance-not-found`

## Cause

A placement, block, or silkscreen command referenced an instance path (e.g. `MCU.U_MCU`) or reference designator (e.g. `U1`) that is not present in `board.kinection.json`.

## Remediation

1. Run `kinection inspect` to list available component instance paths and reference designators.
2. If the component was recently added in Kinema, re-run `kinema ir --json > target/ir.json` followed by `kinection sync --ir target/ir.json`.

See also:
- [Placement Exploration & Capacity Estimation](../guides/placement.md)
