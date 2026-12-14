"""Hash-chained JSONL audit logger and verifier matching sitl-mcp-guard's integrity scheme."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

GENESIS_HASH = "0" * 64


def _canonical_json(payload: dict[str, Any]) -> str:
    return json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def compute_entry_hash(entry_without_hash: dict[str, Any]) -> str:
    canonical = _canonical_json(entry_without_hash).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


@dataclass(frozen=True)
class AuditEntry:
    seq: int
    ts_utc: str
    event_type: str
    command: str
    decision: str
    code: str
    reason: str
    telemetry: dict[str, Any] | None
    prev_hash: str
    entry_hash: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "ts_utc": self.ts_utc,
            "event_type": self.event_type,
            "command": self.command,
            "decision": self.decision,
            "code": self.code,
            "reason": self.reason,
            "telemetry": self.telemetry,
            "prev_hash": self.prev_hash,
            "entry_hash": self.entry_hash,
        }


@dataclass(frozen=True)
class AuditVerificationResult:
    valid: bool
    entries_checked: int
    last_hash: str
    error: str | None = None
    failed_line: int | None = None


class AuditLogger:
    """Append-only SHA-256 hash-chained JSONL audit log."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._seq = 0
        self._last_hash = GENESIS_HASH
        if self.path.exists() and self.path.stat().st_size > 0:
            result = verify_audit_chain(self.path)
            if not result.valid:
                raise ValueError(
                    f"Existing audit log failed integrity check at line {result.failed_line}: {result.error}"
                )
            self._seq = result.entries_checked
            self._last_hash = result.last_hash

    @property
    def entry_count(self) -> int:
        return self._seq

    @property
    def last_hash(self) -> str:
        return self._last_hash

    def append(
        self,
        *,
        event_type: str,
        command: str,
        decision: str,
        code: str,
        reason: str,
        telemetry: dict[str, Any] | None = None,
    ) -> AuditEntry:
        next_seq = self._seq + 1
        ts_utc = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        body: dict[str, Any] = {
            "seq": next_seq,
            "ts_utc": ts_utc,
            "event_type": event_type,
            "command": command,
            "decision": decision,
            "code": code,
            "reason": reason,
            "telemetry": telemetry,
            "prev_hash": self._last_hash,
        }
        entry_hash = compute_entry_hash(body)
        record = dict(body)
        record["entry_hash"] = entry_hash

        line = _canonical_json(record) + "\n"
        with self.path.open("a", encoding="utf-8", newline="\n") as fh:
            fh.write(line)
            fh.flush()

        self._seq = next_seq
        self._last_hash = entry_hash
        return AuditEntry(
            seq=next_seq,
            ts_utc=ts_utc,
            event_type=event_type,
            command=command,
            decision=decision,
            code=code,
            reason=reason,
            telemetry=telemetry,
            prev_hash=body["prev_hash"],
            entry_hash=entry_hash,
        )


def verify_audit_chain(path: str | Path) -> AuditVerificationResult:
    """Verify sequence numbering, prev_hash links, and SHA-256 hashes of a JSONL audit log."""
    log_path = Path(path)
    if not log_path.exists():
        return AuditVerificationResult(
            valid=False,
            entries_checked=0,
            last_hash=GENESIS_HASH,
            error="audit log file does not exist",
            failed_line=0,
        )

    expected_prev = GENESIS_HASH
    expected_seq = 1
    checked = 0

    with log_path.open("r", encoding="utf-8") as fh:
        for line_no, raw_line in enumerate(fh, start=1):
            stripped = raw_line.strip()
            if not stripped:
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error="unexpected blank line in audit log",
                    failed_line=line_no,
                )
            try:
                record = json.loads(stripped)
            except json.JSONDecodeError as exc:
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error=f"corrupt JSON: {exc.msg}",
                    failed_line=line_no,
                )
            if not isinstance(record, dict):
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error="entry is not a JSON object",
                    failed_line=line_no,
                )

            if record.get("seq") != expected_seq:
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error=f"sequence mismatch: expected {expected_seq}, got {record.get('seq')}",
                    failed_line=line_no,
                )
            if record.get("prev_hash") != expected_prev:
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error="prev_hash chain broken",
                    failed_line=line_no,
                )

            recorded_hash = record.get("entry_hash")
            if not isinstance(recorded_hash, str):
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error="missing entry_hash",
                    failed_line=line_no,
                )

            body = {k: v for k, v in record.items() if k != "entry_hash"}
            computed = compute_entry_hash(body)
            if computed != recorded_hash:
                return AuditVerificationResult(
                    valid=False,
                    entries_checked=checked,
                    last_hash=expected_prev,
                    error="entry_hash mismatch (tampered record)",
                    failed_line=line_no,
                )

            expected_prev = recorded_hash
            expected_seq += 1
            checked += 1

    return AuditVerificationResult(valid=True, entries_checked=checked, last_hash=expected_prev)