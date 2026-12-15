#!/usr/bin/env python3
"""Verify SHA-256 hash-chain integrity on recorded JSONL bench audit logs.

Same as ``hil-bench verify-audit``: with no arguments it checks the two recorded logs under
logs/. Options: --json, --expect-tip SHA256, --min-entries N. Exit codes: 0 valid,
1 a chain is invalid, 2 usage or a missing file, 4 nothing to verify.
"""

from __future__ import annotations

import sys

from hil_bridge.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["verify-audit", *sys.argv[1:]]))
