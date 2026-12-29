---
id: length-limit-exceeded
title: Routed Net Length or Matched Group Skew Exceeded
aliases: [skew-exceeded, max-length]
category: rule
summary: Routed trace length (including via barrel thickness) violates a max_length or skew_group rule.
---

# `length-limit-exceeded`

## Cause

A net exceeded its `MaxLengthConstraint`, or the longest and shortest members of a `SkewGroupConstraint` (such as `MCU.QSPI_SD0..3`) differ by more than `max_skew_mm`.

## Remediation

- For `max_length` violations: move the connected ICs closer together or route the net in an earlier phase so it takes a direct path.
- For `skew_group` violations: run `kinection route-tune --skew-group <name>` to add serpentine meanders to shorter members.

See also:
- [Steerable Incremental Routing & Autorouter](../guides/routing.md)
