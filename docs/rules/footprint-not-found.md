---
id: footprint-not-found
title: Footprint Library or Definition Not Found
aliases: [missing-footprint, fp-lib-table]
category: rule
summary: Referenced KiCad footprint Library:Name could not be resolved in fp-lib-table or search paths.
---

# `footprint-not-found`

## Cause

During `kinection sync`, a component referenced a footprint identifier (`Library:FootprintName`) whose `.pretty` library directory or `.kicad_mod` file could not be located via `fp-lib-table`, environment variables (`KICAD10_FOOTPRINT_DIR`), `/usr/share/kicad/footprints`, or `-I` search directories.

## Remediation

1. Verify the `footprint` attribute in the Kinema leaf module matches `Library:FootprintName`.
2. Ensure project-local libraries are listed in `fp-lib-table` or `[kicad]` inside `kinema.toml`, or pass `-I <path>` to `kinection sync`.

See also:
- [End-to-End Physical Layout Workflow](../guides/workflow.md)
