"""Hash-chained JSONL audit logger and verifier matching sitl-mcp-guard's integrity scheme.

Each line is one JSON object holding its sequence number, the previous entry's hash and its
own SHA-256. The chain shows edits, reordering and removed lines in the middle of a log.
It cannot show that entries were cut off the end, or that the whole file was rewritten:
for that, record the tip hash and entry count somewhere else and pass them to the verifier
(``expect_tip``, ``min_entries``).
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
from collections.abc import Iterator
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

GENESIS_HASH = "0" * 64
TORN_SIDECAR_SUFFIX = ".torn"

# Writers lock one byte far past any real log, so a reader of the entries is never blocked.
_LOCK_OFFSET = 0x7FFFFFF0


class AuditLogError(ValueError):
    """An existing audit log cannot be continued: an entry in it fails verification."""


def _json_safe(value: Any) -> Any:
    """Replace NaN and infinity with None so every line is strict JSON."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def _canonical_json(payload: dict[str, Any]) -> str:
    return json.dumps(_json_safe(payload), sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False)


def compute_entry_hash(entry_without_hash: dict[str, Any]) -> str:
    canonical = _canonical_json(entry_without_hash).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def _reject_constant(name: str) -> Any:
    raise ValueError(f"non-standard JSON constant {name}")


def _reject_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    record: dict[str, Any] = {}
    for key, value in pairs:
        if key in record:
            raise ValueError(f"duplicate key {key!r}")
        record[key] = value
    return record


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
    # True when the only fault is an incomplete last line (a write cut short by a crash or
    # power loss). valid_bytes is the length of the verified prefix of the file.
    torn_tail: bool = False
    valid_bytes: int = 0
    missing_final_newline: bool = False


def _check_line(raw: bytes, expected_seq: int, expected_prev: str) -> tuple[str | None, str, bool]:
    """Verify one line. Returns (error, entry_hash, parsed), parsed meaning it is a JSON object."""
    try:
        stripped = raw.decode("utf-8").strip()
    except UnicodeDecodeError:
        return "corrupt JSON: not UTF-8", "", False
    if not stripped:
        return "unexpected blank line in audit log", "", False
    try:
        record = json.loads(stripped, parse_constant=_reject_constant, object_pairs_hook=_reject_duplicate_keys)
    except json.JSONDecodeError as exc:
        return f"corrupt JSON: {exc.msg}", "", False
    except ValueError as exc:
        return f"corrupt JSON: {exc}", "", False
    if not isinstance(record, dict):
        return "entry is not a JSON object", "", False

    seq = record.get("seq")
    if type(seq) is not int or seq != expected_seq:
        return f"sequence mismatch: expected {expected_seq}, got {seq!r}", "", True
    if record.get("prev_hash") != expected_prev:
        return "prev_hash chain broken", "", True
    recorded_hash = record.get("entry_hash")
    if not isinstance(recorded_hash, str):
        return "missing entry_hash", "", True
    body = {k: v for k, v in record.items() if k != "entry_hash"}
    if compute_entry_hash(body) != recorded_hash:
        return "entry_hash mismatch (tampered record)", "", True
    return None, recorded_hash, True


def _verify_bytes(data: bytes) -> AuditVerificationResult:
    expected_prev = GENESIS_HASH
    checked = 0
    pos = 0
    line_no = 0
    missing_final_newline = False
    while pos < len(data):
        newline = data.find(b"\n", pos)
        terminated = newline >= 0
        end = newline if terminated else len(data)
        next_pos = end + 1 if terminated else end
        line_no += 1
        error, entry_hash, parsed = _check_line(data[pos:end], checked + 1, expected_prev)
        if error is not None:
            is_last_line = next_pos >= len(data)
            return AuditVerificationResult(
                valid=False,
                entries_checked=checked,
                last_hash=expected_prev,
                error=error,
                failed_line=line_no,
                torn_tail=is_last_line and (not terminated or not parsed),
                valid_bytes=pos,
            )
        missing_final_newline = not terminated
        expected_prev = entry_hash
        checked += 1
        pos = next_pos
    return AuditVerificationResult(
        valid=True,
        entries_checked=checked,
        last_hash=expected_prev,
        valid_bytes=len(data),
        missing_final_newline=missing_final_newline,
    )


def verify_audit_chain(
    path: str | Path,
    *,
    expect_tip: str | None = None,
    min_entries: int | None = None,
) -> AuditVerificationResult:
    """Verify sequence numbering, prev_hash links, and SHA-256 hashes of a JSONL audit log.

    ``expect_tip`` (the hash of the last entry, recorded elsewhere) and ``min_entries`` are
    the outside anchors that catch a log whose end was cut off or that was rewritten whole.
    """
    log_path = Path(path)
    if not log_path.exists():
        return AuditVerificationResult(
            valid=False,
            entries_checked=0,
            last_hash=GENESIS_HASH,
            error="audit log file does not exist",
            failed_line=0,
        )

    result = _verify_bytes(log_path.read_bytes())
    if not result.valid:
        return result
    anchor_error: str | None = None
    if min_entries is not None and result.entries_checked < min_entries:
        anchor_error = f"log has {result.entries_checked} entries, expected at least {min_entries}"
    elif expect_tip is not None and result.last_hash != expect_tip.strip().lower():
        anchor_error = f"tip hash is {result.last_hash}, expected {expect_tip.strip().lower()}"
    if anchor_error is None:
        return result
    return AuditVerificationResult(
        valid=False,
        entries_checked=result.entries_checked,
        last_hash=result.last_hash,
        error=anchor_error,
        failed_line=None,
        valid_bytes=result.valid_bytes,
        missing_final_newline=result.missing_final_newline,
    )


@contextlib.contextmanager
def _exclusive_lock(fh: Any) -> Iterator[None]:
    """Hold an exclusive lock on the log for one append, across processes."""
    if os.name == "nt":
        import msvcrt

        fh.seek(_LOCK_OFFSET)
        msvcrt.locking(fh.fileno(), msvcrt.LK_LOCK, 1)
        try:
            yield
        finally:
            fh.seek(_LOCK_OFFSET)
            msvcrt.locking(fh.fileno(), msvcrt.LK_UNLCK, 1)
    else:
        import fcntl

        fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(fh.fileno(), fcntl.LOCK_UN)


def _write_all(fh: Any, data: bytes) -> None:
    view = memoryview(data)
    while view:
        written = fh.write(view)
        view = view[written:]


class AuditLogger:
    """Append-only SHA-256 hash-chained JSONL audit log.

    Opening an existing log verifies it. An incomplete last line (a write cut short by a
    crash) is moved to ``<log>.torn`` and noted with a ``TORN_TAIL_RECOVERED`` entry; any
    other fault raises ``AuditLogError`` and nothing is written. Every append takes an
    exclusive file lock and continues from the entry that is last in the file at that
    moment, so two loggers on one file extend one chain instead of forking it.

    ``fsync=True`` forces every entry to disk before ``append`` returns. It is off by default
    because it adds several milliseconds per entry to the bench control loop; a line cut
    short by a crash is recovered on the next start either way.
    """

    def __init__(self, path: str | Path, *, fsync: bool = False) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fsync = fsync
        self._seq = 0
        self._last_hash = GENESIS_HASH
        self._size = 0
        self.recovered_torn_bytes = 0
        if self.path.exists() and self.path.stat().st_size > 0:
            with self._locked() as fh:
                self._adopt_file(fh)

    @property
    def entry_count(self) -> int:
        return self._seq

    @property
    def last_hash(self) -> str:
        return self._last_hash

    @contextlib.contextmanager
    def _locked(self) -> Iterator[Any]:
        with self.path.open("a+b", buffering=0) as fh, _exclusive_lock(fh):
            yield fh

    def _adopt_file(self, fh: Any) -> None:
        """Verify what is in the file now and continue from its last entry."""
        fh.seek(0)
        data = fh.readall()
        result = _verify_bytes(data)
        if not result.valid and not result.torn_tail:
            raise AuditLogError(
                f"Existing audit log failed integrity check at line {result.failed_line}: {result.error}"
            )
        self._seq = result.entries_checked
        self._last_hash = result.last_hash
        self._size = len(data)
        if result.torn_tail:
            torn = data[result.valid_bytes:]
            sidecar = self.path.with_name(self.path.name + TORN_SIDECAR_SUFFIX)
            with sidecar.open("ab") as side:
                side.write(torn if torn.endswith(b"\n") else torn + b"\n")
            fh.truncate(result.valid_bytes)
            self._size = result.valid_bytes
            self.recovered_torn_bytes += len(torn)
            self._write_entry(
                fh,
                event_type="AUDIT",
                command="RECOVER_TORN_TAIL",
                decision="STATE",
                code="TORN_TAIL_RECOVERED",
                reason=(
                    f"Moved {len(torn)} bytes of an incomplete last line to {sidecar.name}; "
                    f"the chain continues after entry {result.entries_checked}."
                ),
                telemetry=None,
            )
        elif result.missing_final_newline:
            _write_all(fh, b"\n")
            self._size += 1

    def _write_entry(
        self,
        fh: Any,
        *,
        event_type: str,
        command: str,
        decision: str,
        code: str,
        reason: str,
        telemetry: dict[str, Any] | None,
    ) -> AuditEntry:
        next_seq = self._seq + 1
        ts_utc = datetime.now(UTC).isoformat(timespec="milliseconds")
        telemetry = _json_safe(telemetry)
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

        line = (_canonical_json(record) + "\n").encode("utf-8")
        _write_all(fh, line)
        if self._fsync:
            os.fsync(fh.fileno())

        self._seq = next_seq
        self._last_hash = entry_hash
        self._size += len(line)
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
        with self._locked() as fh:
            if os.fstat(fh.fileno()).st_size != self._size:
                # Another logger wrote to this file: verify it and continue from its tip.
                self._adopt_file(fh)
            return self._write_entry(
                fh,
                event_type=event_type,
                command=command,
                decision=decision,
                code=code,
                reason=reason,
                telemetry=telemetry,
            )
