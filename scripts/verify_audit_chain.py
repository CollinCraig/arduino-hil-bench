#!/usr/bin/env python3
"""Verify SHA-256 hash-chain integrity on recorded JSONL bench audit logs."""

from __future__ import annotations

import sys
from pathlib import Path

from hil_bridge.audit import verify_audit_chain

DEFAULT_LOGS = [
    Path("logs/live_mavlink_audit.jsonl"),
    Path("logs/live_hardware_audit.jsonl"),
]


def main(argv: list[str]) -> int:
    targets = [Path(p) for p in argv] if argv else DEFAULT_LOGS
    ok = True
    for log_path in targets:
        res = verify_audit_chain(log_path)
        status = "VALID" if res.valid else f"INVALID (line {res.failed_line}: {res.error})"
        print(f"{log_path}: {status} | entries={res.entries_checked} | tip={res.last_hash[:16]}...")
        if not res.valid:
            ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
