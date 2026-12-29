---
id: net-not-found
title: Net Name or Pattern Matched Nothing
aliases: [unknown-net]
category: rule
summary: Referenced net name or bus selector matched zero nets in BoardState.
---

# `net-not-found`

## Cause

A routing, corridor, fanout, or pour command specified a net name or selector (such as `CHR[*]`) that matched no nets in `board.kinection.json`.

## Remediation

1. Run `kinection inspect` to check exact hierarchical net names exported from Kinema (for example `MCU.QSPI_SD0` vs `QSPI_SD0`).
2. Re-synchronize with `kinection sync` if nets were renamed in Kinema.

See also:
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
