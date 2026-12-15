"""The hil-bench command line: one JSON object with --json, and exit codes a script can branch on."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

import hil_bridge
from hil_bridge import cli, hud, parity
from hil_bridge.audit import AuditLogger
from hil_bridge.selftest import run_selftest

ROOT = Path(__file__).resolve().parents[1]
MAVLINK_LOG = ROOT / "logs" / "live_mavlink_audit.jsonl"
MAVLINK_LOG_TIP = "6cb493fb4c606e6a573aae2a4ce1ba0815f195ac64405b781cd3499c90fb7a85"

SELFTEST_IDS = [
    "link.connect_and_telemetry",
    "gate.servo_requires_arm",
    "command.arm_and_set_servo",
    "gate.refused_before_tx",
    "firmware.non_finite_param1_denied",
    "protocol.encode_refuses_non_finite",
    "estop.latch_drives_servo_safe",
    "estop.reset_needs_operator",
    "estop.reset_blocked_while_held",
    "estop.operator_reset_acked",
    "firmware.diag_acked",
    "telemetry.per_source_freshness",
    "link.stale_telemetry_heartbeat_hold",
    "audit.non_finite_is_null",
    "audit.torn_tail_recovered",
    "audit.cut_tail_needs_anchor",
    "parity.firmware_core",
]


def run_json(capsys, argv: list[str]) -> tuple[int, dict]:
    """Run the CLI in-process and return (exit code, the one JSON object it printed)."""
    code = cli.main(argv)
    out = capsys.readouterr().out
    assert out.count("\n") == 1, f"expected exactly one line on stdout, got: {out!r}"
    payload = json.loads(out)
    assert set(payload) == {"schema", "ok", "exit_code", "data", "error"}
    assert payload["exit_code"] == code
    assert payload["ok"] is (code == 0)
    assert (payload["error"] is None) is (code == 0)
    return code, payload


def write_log(path: Path, entries: int) -> AuditLogger:
    logger = AuditLogger(path)
    for index in range(entries):
        logger.append(event_type="TEST", command=f"C{index}", decision="STATE", code="OK", reason="r")
    return logger


# ------------------------------------------------------------------------------------- version
def test_version_json_lists_schemas_and_exit_codes(capsys):
    code, payload = run_json(capsys, ["version", "--json"])
    assert code == cli.EXIT_OK
    assert payload["schema"] == "hil-bench.version/1"
    assert payload["data"]["version"] == hil_bridge.__version__
    assert payload["data"]["exit_codes"] == {"ok": 0, "check_failed": 1, "usage": 2, "internal": 3, "no_data": 4}
    assert "hil-bench.selftest/1" in payload["data"]["schemas"]


def test_package_version_matches_pyproject():
    project = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    assert project["version"] == hil_bridge.__version__
    assert project["scripts"]["hil-bench"] == "hil_bridge.cli:main"


def test_exit_codes_are_distinct_and_stable():
    assert (cli.EXIT_OK, cli.EXIT_CHECK_FAILED, cli.EXIT_USAGE, cli.EXIT_INTERNAL, cli.EXIT_NO_DATA) == (0, 1, 2, 3, 4)


# ------------------------------------------------------------------------------------ selftest
def test_selftest_json_has_stable_check_ids_and_passes(capsys):
    code, payload = run_json(capsys, ["selftest", "--json", "--no-parity"])
    assert code == cli.EXIT_OK
    assert payload["schema"] == "hil-bench.selftest/1"
    data = payload["data"]
    assert [check["id"] for check in data["checks"]] == SELFTEST_IDS[:-1]
    assert {check["status"] for check in data["checks"]} == {"pass"}
    assert (data["passed"], data["failed"], data["skipped"]) == (len(SELFTEST_IDS) - 1, 0, 0)
    for check in data["checks"]:
        assert set(check) == {"id", "status", "detail"} and check["detail"]


def test_selftest_output_is_identical_from_run_to_run(capsys):
    cli.main(["selftest", "--json", "--no-parity"])
    first = capsys.readouterr().out
    cli.main(["selftest", "--json", "--no-parity"])
    assert capsys.readouterr().out == first


def test_selftest_text_output_ends_with_a_summary(capsys):
    assert cli.main(["selftest", "--no-parity"]) == cli.EXIT_OK
    lines = capsys.readouterr().out.splitlines()
    assert lines[-1] == f"{len(SELFTEST_IDS) - 1} passed, 0 failed, 0 skipped"
    assert all(line.startswith("[PASS]") for line in lines[:-1])


def test_selftest_includes_the_parity_check_and_skips_it_without_a_compiler(monkeypatch):
    monkeypatch.setattr(parity, "find_compiler", lambda **_kwargs: None)
    results = run_selftest()
    assert [result.id for result in results] == SELFTEST_IDS
    assert results[-1].status == "skip"
    assert all(result.status == "pass" for result in results[:-1])


def test_selftest_reports_a_failed_check_with_exit_code_1(capsys, monkeypatch):
    from hil_bridge import selftest

    def broken(_tmp):
        raise AssertionError("planted failure")

    monkeypatch.setattr(selftest, "_check_link", broken)
    code, payload = run_json(capsys, ["selftest", "--json", "--no-parity"])
    assert code == cli.EXIT_CHECK_FAILED
    assert payload["error"]["code"] == "selftest_failed"
    assert "link.connect_and_telemetry" in payload["error"]["message"]
    failed = [check for check in payload["data"]["checks"] if check["status"] == "fail"]
    assert [check["id"] for check in failed] == ["link.connect_and_telemetry"]
    assert "planted failure" in failed[0]["detail"]
    assert payload["data"]["passed"] == len(SELFTEST_IDS) - 2


# -------------------------------------------------------------------------------- verify-audit
def test_verify_audit_default_logs_are_valid(capsys, monkeypatch):
    monkeypatch.chdir(ROOT)
    code, payload = run_json(capsys, ["verify-audit", "--json"])
    assert code == cli.EXIT_OK
    logs = payload["data"]["logs"]
    assert [log["path"] for log in logs] == list(cli.DEFAULT_AUDIT_LOGS)
    assert [log["entries"] for log in logs] == [16, 9]
    assert all(log["valid"] and log["error"] is None for log in logs)
    assert logs[0]["tip"] == MAVLINK_LOG_TIP


def test_verify_audit_expect_tip_and_min_entries(capsys):
    code, _ = run_json(capsys, ["verify-audit", str(MAVLINK_LOG), "--expect-tip", MAVLINK_LOG_TIP,
                                "--min-entries", "16", "--json"])
    assert code == cli.EXIT_OK

    code, payload = run_json(capsys, ["verify-audit", str(MAVLINK_LOG), "--expect-tip", "0" * 64, "--json"])
    assert code == cli.EXIT_CHECK_FAILED
    assert payload["error"]["code"] == "audit_chain_invalid"
    assert payload["data"]["logs"][0]["valid"] is False

    code, payload = run_json(capsys, ["verify-audit", str(MAVLINK_LOG), "--min-entries", "17", "--json"])
    assert code == cli.EXIT_CHECK_FAILED


def test_verify_audit_tampered_log_is_exit_code_1_with_the_line(capsys, tmp_path):
    log = tmp_path / "audit.jsonl"
    write_log(log, 4)
    lines = log.read_text(encoding="utf-8").splitlines()
    row = json.loads(lines[2])
    row["decision"] = "ALLOW"
    lines[2] = json.dumps(row, sort_keys=True, separators=(",", ":"))
    log.write_text("\n".join(lines) + "\n", encoding="utf-8")

    code, payload = run_json(capsys, ["verify-audit", str(log), "--json"])
    assert code == cli.EXIT_CHECK_FAILED
    assert payload["data"]["logs"][0]["failed_line"] == 3

    assert cli.main(["verify-audit", str(log)]) == cli.EXIT_CHECK_FAILED
    captured = capsys.readouterr()
    assert "INVALID (line 3:" in captured.out
    assert "error [audit_chain_invalid]" in captured.err


def test_verify_audit_missing_file_is_usage_and_empty_file_is_no_data(capsys, tmp_path):
    code, payload = run_json(capsys, ["verify-audit", str(tmp_path / "absent.jsonl"), "--json"])
    assert code == cli.EXIT_USAGE
    assert payload["error"]["code"] == "log_missing"

    empty = tmp_path / "empty.jsonl"
    empty.write_bytes(b"")
    code, payload = run_json(capsys, ["verify-audit", str(empty), "--json"])
    assert code == cli.EXIT_NO_DATA
    assert payload["error"]["code"] == "no_entries"


def test_verify_audit_expect_tip_needs_exactly_one_log(capsys):
    code, payload = run_json(capsys, ["verify-audit", "--expect-tip", "0" * 64, "--json"])
    assert code == cli.EXIT_USAGE
    assert payload["schema"] == "hil-bench.usage/1"


# ----------------------------------------------------------------------------------- usage errors
@pytest.mark.parametrize("argv", [
    ["--json"],
    ["no-such-command", "--json"],
    ["selftest", "--parity-ops", "many", "--json"],
    ["parity", "--seed", "x", "--json"],
    ["verify-audit", "--no-such-flag", "--json"],
])
def test_usage_errors_are_exit_code_2_with_one_json_object(capsys, argv):
    code, payload = run_json(capsys, argv)
    assert code == cli.EXIT_USAGE
    assert payload["schema"] == "hil-bench.usage/1"
    assert payload["error"]["code"] == "usage" and payload["error"]["message"]
    assert payload["data"] is None


def test_usage_error_without_json_goes_to_stderr(capsys):
    assert cli.main([]) == cli.EXIT_USAGE
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "a command is required" in captured.err


def test_unexpected_exception_is_exit_code_3_not_a_traceback(capsys, monkeypatch):
    from hil_bridge import selftest

    def explode(**_kwargs):
        raise RuntimeError("boom")

    monkeypatch.setattr(selftest, "run_selftest", explode)
    code, payload = run_json(capsys, ["selftest", "--json"])
    assert code == cli.EXIT_INTERNAL
    assert payload["schema"] == "hil-bench.error/1"
    assert payload["error"] == {"code": "internal_error", "message": "RuntimeError: boom"}


# -------------------------------------------------------------------------------------- parity
def test_parity_without_firmware_sources_is_usage(capsys, tmp_path):
    code, payload = run_json(capsys, ["parity", "--firmware-dir", str(tmp_path), "--json"])
    assert code == cli.EXIT_USAGE
    assert payload["error"]["code"] == "firmware_sources_missing"


def test_parity_without_a_compiler_is_no_data_never_a_pass(capsys, monkeypatch):
    monkeypatch.setattr(parity, "find_compiler", lambda **_kwargs: None)
    code, payload = run_json(capsys, ["parity", "--json"])
    assert code == cli.EXIT_NO_DATA
    assert payload["ok"] is False
    assert payload["error"]["code"] == "no_compiler"
    assert payload["data"]["runs"] == []


def test_parity_mismatch_is_exit_code_1(capsys, monkeypatch):
    monkeypatch.setattr(parity, "find_compiler", lambda **_kwargs: parity.Compiler(("cc",), "native", "cc"))

    def fake_run(**kwargs):
        return parity.ParityResult(seed=kwargs["seed"], ops=kwargs["ops"], steps_compared=10, frames_checked=20,
                                   mismatches=["step 3: state differs"])

    monkeypatch.setattr(parity, "run_parity", fake_run)
    code, payload = run_json(capsys, ["parity", "--seed", "9", "--ops", "5", "--json"])
    assert code == cli.EXIT_CHECK_FAILED
    assert payload["error"]["code"] == "parity_mismatch"
    assert payload["data"]["runs"][0]["mismatches"] == ["step 3: state differs"]


def test_parity_harness_failure_is_exit_code_3(capsys, monkeypatch):
    monkeypatch.setattr(parity, "find_compiler", lambda **_kwargs: parity.Compiler(("cc",), "native", "cc"))

    def fake_run(**_kwargs):
        raise parity.ParityError("harness build failed: planted")

    monkeypatch.setattr(parity, "run_parity", fake_run)
    code, payload = run_json(capsys, ["parity", "--json"])
    assert code == cli.EXIT_INTERNAL
    assert payload["error"] == {"code": "harness_failed", "message": "harness build failed: planted"}


def test_parity_json_on_the_real_firmware(capsys):
    if parity.find_compiler() is None:
        if os.environ.get("HIL_REQUIRE_COMPILER") == "1":
            pytest.fail("no C compiler on this machine and HIL_REQUIRE_COMPILER=1 is set")
        pytest.skip("no C compiler on this machine")
    code, payload = run_json(capsys, ["parity", "--seed", "4", "--ops", "200", "--json"])
    assert code == cli.EXIT_OK
    assert payload["schema"] == "hil-bench.parity/1"
    data = payload["data"]
    assert data["language"] == "c" and data["compiler"]["kind"] in ("native", "wsl")
    assert [run["seed"] for run in data["runs"]] == [4]
    assert data["runs"][0]["mismatches"] == [] and data["runs"][0]["ok"] is True
    assert data["steps_compared"] == data["runs"][0]["steps_compared"] > 0


# ------------------------------------------------------------------------- entry points as a process
def _run_process(argv: list[str], cwd: Path = ROOT) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ, PYTHONPATH=str(ROOT / "src"), PYTHONDONTWRITEBYTECODE="1")
    return subprocess.run([sys.executable, *argv], cwd=cwd, env=env, capture_output=True, text=True, timeout=120)


def test_python_dash_m_runs_the_cli():
    done = _run_process(["-m", "hil_bridge", "version", "--json"])
    assert done.returncode == 0 and done.stderr == ""
    assert json.loads(done.stdout)["data"]["version"] == hil_bridge.__version__


def test_verify_audit_script_keeps_working_with_no_arguments():
    done = _run_process(["scripts/verify_audit_chain.py"])
    assert done.returncode == 0, done.stderr
    assert done.stdout.count("VALID") == 2 and "INVALID" not in done.stdout

    done = _run_process(["scripts/verify_audit_chain.py", "logs/does_not_exist.jsonl", "--json"])
    assert done.returncode == cli.EXIT_USAGE
    assert json.loads(done.stdout)["error"]["code"] == "log_missing"


def test_process_exit_code_for_bad_usage_is_2():
    done = _run_process(["-m", "hil_bridge", "selftest", "--bogus"])
    assert done.returncode == cli.EXIT_USAGE
    assert done.stdout == "" and "error" in done.stderr


# ----------------------------------------------------------------------------------------- HUD
def test_hud_once_json_prints_one_object(capsys, tmp_path):
    log = tmp_path / "hud.jsonl"
    code = hud.main(["--sim", "--once", "--json", "--audit-log", str(log)])
    out = capsys.readouterr().out
    payload = json.loads(out)
    assert out.count("\n") == 1
    assert payload["schema"] == "hil-bench.hud-once/1"
    assert payload["exit_code"] == code
    assert code in (cli.EXIT_OK, cli.EXIT_NO_DATA)
    assert payload["data"]["connected"] is True
    assert payload["data"]["heartbeat_hold"] is False
    if code == cli.EXIT_OK:
        assert payload["data"]["telemetry"]["armed"] is False
    else:
        assert payload["error"]["code"] == "no_telemetry"


def test_hud_json_without_once_is_usage(capsys, tmp_path):
    assert hud.main(["--sim", "--json", "--audit-log", str(tmp_path / "hud.jsonl")]) == cli.EXIT_USAGE
    assert "--json requires --once" in capsys.readouterr().err
    assert not (tmp_path / "hud.jsonl").exists()


def test_hud_refuses_to_append_to_a_damaged_audit_log(capsys, tmp_path):
    log = tmp_path / "hud.jsonl"
    write_log(log, 3)
    lines = log.read_text(encoding="utf-8").splitlines()
    log.write_text("\n".join([lines[0], lines[2]]) + "\n", encoding="utf-8")
    before = log.read_bytes()
    assert hud.main(["--sim", "--once", "--audit-log", str(log)]) == cli.EXIT_USAGE
    assert "Error:" in capsys.readouterr().err
    assert log.read_bytes() == before
