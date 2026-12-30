---
id: footprint-not-found
title: Footprint Library or Definition Not Found
aliases: [missing-footprint, fp-lib-table]
category: rule
summary: Referenced KiCad footprint Library:Name could not be resolved in fp-lib-table or search paths.
---

# `footprint-not-found`

## Cause

During `kinection sync`, a component referenced a footprint identifier (`Library:FootprintName`) whose `.pretty` library directory or `.kicad_mod` file could not be located via project or user `fp-lib-table` files, environment variables (`KICAD10_FOOTPRINT_DIR`), `/usr/share/kicad/footprints`, or `-I` search directories. The diagnostic details list the exact `searched_tables` and `searched_dirs` inspected.

## Remediation

1. Verify the `footprint` attribute in the Kinema leaf module matches `Library:FootprintName`.
2. Ensure project-local libraries are listed in `./fp-lib-table` (automatically resolved when running `kinection sync` with bare `--kinema-toml kinema.toml` or implicit `./kinema.toml`) or `[kicad]` inside `kinema.toml`, or pass `-I <path>` to `kinection sync`.

See also:
- [End-to-End Physical Layout Workflow](../guides/workflow.md)
