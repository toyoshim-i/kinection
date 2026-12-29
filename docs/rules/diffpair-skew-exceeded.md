---
id: diffpair-skew-exceeded
title: Differential Pair Length Skew or Coupling Violation
aliases: [diffpair-mismatch]
category: rule
summary: Routed differential pair P/N length difference or spacing exceeds its declared tolerance.
---

# `diffpair-skew-exceeded`

## Cause

The positive and negative nets of a `DiffPairConstraint` (such as `USB_D_P` and `USB_D_N`) differ in routed length by more than `max_skew_mm` or diverge beyond their coupled gap limit.

## Remediation

- Route the pair together using `kinection route-manual --diffpair <name>` or tune the shorter leg with `kinection route-tune`.

See also:
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
