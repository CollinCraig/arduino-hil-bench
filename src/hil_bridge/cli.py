"""``hil-bench``: offline checks with one JSON result object and exit codes a script can branch on.

Exit codes, the same for every command:

    0  ok           the check ran and passed
    1  check failed a check ran and found a fault (invalid audit chain, parity mismatch)
    2  usage        bad arguments or unusable input (missing file, no firmware sources)
    3  internal     the tool itself failed (harness build error, unexpected exception)
    4  no data      nothing could be checked (no C compiler, an empty log)

With ``--json`` a command prints exactly one JSON object on stdout:

    {"schema": "hil-bench.<command>/1", "ok": bool, "exit_code": int, "data": {...}, "error": null | {...}}
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import __version__

EXIT_OK = 0
EXIT_CHECK_FAILED = 1
EXIT_USAGE = 2
EXIT_INTERNAL = 3
EXIT_NO_DATA = 4

EXIT_CODE_HELP = (
    "exit codes: 0 ok, 1 check failed, 2 usage or unusable input, 3 internal error, "
    "4 no data (nothing could be checked)"
)

DEFAULT_AUDIT_LOGS = ("logs/live_mavlink_audit.jsonl", "logs/live_hardware_audit.jsonl")
DEFAULT_PARITY_SEEDS = (1, 2, 3, 4)


def envelope(schema: str, exit_code: int, data: object, error: dict[str, str] | None = None) -> dict[str, object]:
    """The one result object every command prints with --json."""
    return {"schema": schema, "ok": exit_code == EXIT_OK, "exit_code": exit_code, "data": data, "error": error}


def print_json(payload: object) -> None:
    print(json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False))


def _error(code: str, message: str, hint: str = "") -> dict[str, str]:
    error = {"code": code, "message": message}
    if hint:
        error["hint"] = hint
    return error


class _UsageError(Exception):
    pass


class _Parser(argparse.ArgumentParser):
    def error(self, message: str) -> None:  # argparse would print and exit(2); the caller formats it
        raise _UsageError(message)


def _finish(args: argparse.Namespace, schema: str, exit_code: int, data: object,
            error: dict[str, str] | None, text: list[str]) -> int:
    if args.json:
        print_json(envelope(schema, exit_code, data, error))
    else:
        for line in text:
            print(line)
        if error is not None:
            hint = f" ({error['hint']})" if "hint" in error else ""
            print(f"error [{error['code']}]: {error['message']}{hint}", file=sys.stderr)
    return exit_code


# ---------------------------------------------------------------------------------------- commands
def _cmd_version(args: argparse.Namespace) -> int:
    data = {
        "version": __version__,
        "protocol": "MAVLink v1 (ardupilotmega dialect), 115200 baud, system 1 component 1",
        "schemas": ["hil-bench.version/1", "hil-bench.selftest/1", "hil-bench.verify-audit/1",
                    "hil-bench.parity/1", "hil-bench.hud-once/1", "hil-bench.usage/1",
                    "hil-bench.error/1"],
        "exit_codes": {"ok": EXIT_OK, "check_failed": EXIT_CHECK_FAILED, "usage": EXIT_USAGE,
                       "internal": EXIT_INTERNAL, "no_data": EXIT_NO_DATA},
    }
    return _finish(args, "hil-bench.version/1", EXIT_OK, data, None, [f"hil-bench {__version__}"])


def _cmd_selftest(args: argparse.Namespace) -> int:
    from .selftest import FAIL, PASS, SKIP, run_selftest

    results = run_selftest(parity_ops=args.parity_ops, include_parity=not args.no_parity)
    counts = {status: sum(1 for r in results if r.status == status) for status in (PASS, FAIL, SKIP)}
    data = {"checks": [r.to_dict() for r in results], "passed": counts[PASS], "failed": counts[FAIL],
            "skipped": counts[SKIP]}
    text = [f"[{r.status.upper():4}] {r.id}: {r.detail}" for r in results]
    text.append(f"{counts[PASS]} passed, {counts[FAIL]} failed, {counts[SKIP]} skipped")
    if counts[FAIL]:
        failed = ", ".join(r.id for r in results if r.status == FAIL)
        return _finish(args, "hil-bench.selftest/1", EXIT_CHECK_FAILED, data,
                       _error("selftest_failed", f"failed checks: {failed}"), text)
    return _finish(args, "hil-bench.selftest/1", EXIT_OK, data, None, text)


def _cmd_verify_audit(args: argparse.Namespace) -> int:
    from .audit import verify_audit_chain

    schema = "hil-bench.verify-audit/1"
    paths = list(args.paths) or list(DEFAULT_AUDIT_LOGS)
    if args.expect_tip is not None and len(paths) != 1:
        raise _UsageError("--expect-tip applies to exactly one log file")

    logs: list[dict[str, object]] = []
    text: list[str] = []
    missing: list[str] = []
    invalid: list[str] = []
    for name in paths:
        if not Path(name).is_file():
            missing.append(name)
            logs.append({"path": name, "valid": False, "entries": 0, "tip": None,
                         "error": "audit log file does not exist", "failed_line": None})
            text.append(f"{name}: MISSING")
            continue
        result = verify_audit_chain(name, expect_tip=args.expect_tip, min_entries=args.min_entries)
        logs.append({"path": name, "valid": result.valid, "entries": result.entries_checked,
                     "tip": result.last_hash, "error": result.error, "failed_line": result.failed_line})
        if result.valid:
            status = "VALID"
        else:
            invalid.append(name)
            where = f"line {result.failed_line}: " if result.failed_line else ""
            status = f"INVALID ({where}{result.error})"
        text.append(f"{name}: {status} | entries={result.entries_checked} | tip={result.last_hash}")

    data = {"logs": logs}
    if missing:
        return _finish(args, schema, EXIT_USAGE, data,
                       _error("log_missing", f"not found: {', '.join(missing)}"), text)
    if invalid:
        return _finish(args, schema, EXIT_CHECK_FAILED, data,
                       _error("audit_chain_invalid", f"failed verification: {', '.join(invalid)}"), text)
    if all(log["entries"] == 0 for log in logs):
        return _finish(args, schema, EXIT_NO_DATA, data,
                       _error("no_entries", "the log holds no entries, so nothing was verified"), text)
    return _finish(args, schema, EXIT_OK, data, None, text)


def _cmd_parity(args: argparse.Namespace) -> int:
    from . import parity

    schema = "hil-bench.parity/1"
    firmware_dir = Path(args.firmware_dir) if args.firmware_dir else parity.default_firmware_dir()
    language = "c++" if args.cxx else "c"
    if not (firmware_dir / parity.HARNESS_SOURCE).is_file():
        return _finish(args, schema, EXIT_USAGE, {"language": language, "runs": []},
                       _error("firmware_sources_missing", f"{parity.HARNESS_SOURCE} not found in the firmware folder",
                              "run from a source checkout or pass --firmware-dir"), [])
    compiler = parity.find_compiler(cxx=args.cxx)
    if compiler is None:
        return _finish(args, schema, EXIT_NO_DATA, {"language": language, "runs": []},
                       _error("no_compiler", "no compiler found, so the firmware core was not checked",
                              "install gcc or clang (on Windows: gcc inside WSL)"), [])

    runs: list[dict[str, object]] = []
    text: list[str] = []
    data: dict[str, object] = {"compiler": {"kind": compiler.kind, "name": compiler.name}, "language": language,
                               "runs": runs}
    for seed in args.seed or DEFAULT_PARITY_SEEDS:
        try:
            result = parity.run_parity(seed=seed, ops=args.ops, firmware_dir=firmware_dir, compiler=compiler,
                                       cxx=args.cxx)
        except parity.ParityError as exc:
            return _finish(args, schema, EXIT_INTERNAL, data, _error("harness_failed", str(exc)), text)
        runs.append(result.to_dict())
        verdict = "identical" if result.ok else f"{len(result.mismatches)} MISMATCHES"
        text.append(f"seed {seed}: {result.steps_compared} steps, {result.frames_checked} frames: {verdict}")
        text.extend(f"  {line}" for line in result.mismatches[:5])
    data["steps_compared"] = sum(int(run["steps_compared"]) for run in runs)   # type: ignore[call-overload]
    data["frames_checked"] = sum(int(run["frames_checked"]) for run in runs)   # type: ignore[call-overload]
    if not all(run["ok"] for run in runs):
        return _finish(args, schema, EXIT_CHECK_FAILED, data,
                       _error("parity_mismatch", "the compiled firmware core and VirtualMavlinkBench disagree"), text)
    text.append(f"firmware core ({language}, {compiler.name}) and VirtualMavlinkBench agree")
    return _finish(args, schema, EXIT_OK, data, None, text)


# ------------------------------------------------------------------------------------------ parser
def build_parser() -> argparse.ArgumentParser:
    parser = _Parser(
        prog="hil-bench",
        description="Offline checks for the MAVLink v1 HIL bench: self-test, audit log verification, firmware parity.",
        epilog=EXIT_CODE_HELP,
    )
    parser.add_argument("--version", action="version", version=f"hil-bench {__version__}")
    commands = parser.add_subparsers(dest="command", metavar="COMMAND")

    def add(name: str, handler: object, help_text: str) -> argparse.ArgumentParser:
        sub = commands.add_parser(name, help=help_text, description=help_text, epilog=EXIT_CODE_HELP)
        sub.add_argument("--json", action="store_true", help="print one JSON result object on stdout")
        sub.set_defaults(handler=handler)
        return sub

    selftest = add("selftest", _cmd_selftest, "Run the offline self-test against VirtualMavlinkBench.")
    selftest.add_argument("--no-parity", action="store_true", help="skip the compiled-firmware parity check")
    selftest.add_argument("--parity-ops", type=int, default=500, metavar="N",
                          help="random steps in the parity check (default: 500)")

    verify = add("verify-audit", _cmd_verify_audit, "Verify SHA-256 hash-chained JSONL audit logs.")
    verify.add_argument("paths", nargs="*", metavar="LOG",
                        help=f"log files (default: {' '.join(DEFAULT_AUDIT_LOGS)})")
    verify.add_argument("--expect-tip", metavar="SHA256",
                        help="hash the last entry must have; catches a cut-off or rewritten log")
    verify.add_argument("--min-entries", type=int, metavar="N", help="fewest entries each log must hold")

    parity = add("parity", _cmd_parity,
                 "Compile the firmware core on this machine and compare it with VirtualMavlinkBench.")
    parity.add_argument("--seed", type=int, action="append", metavar="N",
                        help="seed of one run, repeatable (default: 1 2 3 4)")
    parity.add_argument("--ops", type=int, default=2000, metavar="N",
                        help="random steps per run, after the directed steps (default: 2000)")
    parity.add_argument("--cxx", action="store_true", help="build the harness as C++11, as the sketch does")
    parity.add_argument("--firmware-dir", metavar="DIR", help="firmware folder (default: the source checkout's)")

    add("version", _cmd_version, "Print the tool version, protocol and result schemas.")
    return parser


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    want_json = "--json" in argv
    parser = build_parser()
    try:
        args = parser.parse_args(argv)
        if getattr(args, "handler", None) is None:
            raise _UsageError("a command is required: selftest, verify-audit, parity or version")
        return int(args.handler(args))
    except _UsageError as exc:
        if want_json:
            print_json(envelope("hil-bench.usage/1", EXIT_USAGE, None, _error("usage", str(exc))))
        else:
            parser.print_usage(sys.stderr)
            print(f"hil-bench: error: {exc}", file=sys.stderr)
        return EXIT_USAGE
    except Exception as exc:  # noqa: BLE001 - the last line of defence: report, never a bare traceback exit code
        message = f"{type(exc).__name__}: {exc}"
        if want_json:
            print_json(envelope("hil-bench.error/1", EXIT_INTERNAL, None, _error("internal_error", message)))
        else:
            print(f"hil-bench: internal error: {message}", file=sys.stderr)
        return EXIT_INTERNAL


if __name__ == "__main__":
    raise SystemExit(main())
