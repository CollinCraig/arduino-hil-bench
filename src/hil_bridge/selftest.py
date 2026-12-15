"""Offline self-test: the host stack against VirtualMavlinkBench, with stable check ids.

Runs without hardware in a few seconds. Each check builds its own bench, so a failure in
one does not hide the others. ``hil-bench selftest --json`` prints the results as one
JSON object.
"""

from __future__ import annotations

import json
import math
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from . import firmware_model as fw
from . import parity
from .audit import AuditLogError, AuditLogger, verify_audit_chain
from .controller import BenchController
from .protocol import ProtocolError, encode_command_long, new_mavlink_codec
from .safety_gate import DecisionCode
from .transport import VirtualMavlinkBench

PASS, FAIL, SKIP = "pass", "fail", "skip"


@dataclass(frozen=True)
class CheckResult:
    id: str
    status: str
    detail: str

    def to_dict(self) -> dict[str, str]:
        return {"id": self.id, "status": self.status, "detail": self.detail}


class _Skip(Exception):
    """The check cannot run on this machine."""


class _Clock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now


def _require(condition: object, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def _bench(tmp: Path, name: str = "audit.jsonl") -> tuple[_Clock, VirtualMavlinkBench, AuditLogger, BenchController]:
    clock = _Clock()
    transport = VirtualMavlinkBench(clock=clock)
    audit = AuditLogger(tmp / name)
    controller = BenchController(transport, audit_logger=audit, clock=clock)
    _require(controller.connect(), "could not connect to the virtual bench")
    return clock, transport, audit, controller


def _armed_bench(tmp: Path) -> tuple[_Clock, VirtualMavlinkBench, AuditLogger, BenchController]:
    clock, transport, audit, controller = _bench(tmp)
    _require(controller.arm().allowed, "ARM was refused on a healthy bench")
    controller.poll_once()
    _require(controller.set_servo(90).allowed, "SET_SERVO 90 was refused while armed")
    controller.poll_once()
    _require(transport.armed and transport.servo_deg == 90, "bench is not armed at 90 deg")
    return clock, transport, audit, controller


def _raw_command(transport: VirtualMavlinkBench, command: int, param1: float, param2: float = 0.0) -> None:
    """Put a COMMAND_LONG on the wire without the host gate, as a faulty or hostile sender would."""
    transport.write_bytes(fw.build_frame(fw.MSG_ID_COMMAND_LONG, fw.pack_command_long(command, param1, param2)))


def _run_for(clock: _Clock, controller: BenchController, seconds: float, step_s: float = 0.05) -> None:
    """The HUD loop: heartbeat, poll, sleep."""
    for _ in range(round(seconds / step_s)):
        clock.now += step_s
        controller.send_heartbeat()
        controller.poll_once()


def _check_link(tmp: Path) -> str:
    _clock, _transport, _audit, controller = _bench(tmp)
    tel = controller.latest_telemetry
    _require(tel is not None, "no telemetry snapshot after connect")
    _require(controller.enforce_runtime_health().allowed, "healthy bench reported a fault")
    return f"telemetry assembled, battery {tel.batt_v:.2f} V"


def _check_servo_requires_arm(tmp: Path) -> str:
    _clock, transport, _audit, controller = _bench(tmp)
    decision = controller.set_servo(90)
    _require(decision.code == DecisionCode.NOT_ARMED, f"expected NOT_ARMED, got {decision.code.value}")
    _require(transport.servo_deg == 0, "servo moved while disarmed")
    return "SET_SERVO refused while disarmed"


def _check_arm_and_servo(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    tel = controller.latest_telemetry
    _require(tel is not None and tel.servo_pwm_us == 1500, "SERVO_OUTPUT_RAW did not report 1500 us")
    _require(controller.last_ack is not None and controller.last_ack.result == mavlink1.MAV_RESULT_ACCEPTED,
             "no ACCEPTED ack for SET_SERVO")
    return f"armed, servo at {transport.servo_deg} deg"


def _check_gate_pre_tx(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    sent_before = len(transport.tx_history)
    for value, code in ((200, DecisionCode.ENVELOPE_OUT_OF_BOUNDS), (-5, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
                        (math.nan, DecisionCode.NON_FINITE_COMMAND), (math.inf, DecisionCode.NON_FINITE_COMMAND)):
        decision = controller.set_servo(value)
        _require(not decision.allowed and decision.code == code, f"SET_SERVO {value!r} gave {decision.code.value}")
    _require(len(transport.tx_history) == sent_before, "a refused command reached the wire")
    return "out-of-range and non-finite targets refused before any byte was sent"


def _check_non_finite_param1(tmp: Path) -> str:
    _clock, transport, _audit, controller = _bench(tmp)
    for value in (math.nan, math.inf, -math.inf, 0.5, 2.0):
        _raw_command(transport, fw.MAV_CMD_COMPONENT_ARM_DISARM, value)
        controller.poll_once()
        _require(not transport.armed, f"ARM_DISARM param1={value!r} armed the bench")
        _require(controller.last_ack is not None and controller.last_ack.result == mavlink1.MAV_RESULT_DENIED,
                 f"ARM_DISARM param1={value!r} was not answered DENIED")
    _raw_command(transport, fw.MAV_CMD_DO_FLIGHTTERMINATION, 1.0)
    _require(transport.estop_latched, "terminate did not latch the E-Stop")
    for value in (math.nan, -math.inf, -1.0, 0.25):
        _raw_command(transport, fw.MAV_CMD_DO_FLIGHTTERMINATION, value)
        _require(transport.estop_latched, f"DO_FLIGHTTERMINATION param1={value!r} cleared the E-Stop latch")
    return "NaN, infinity and off values never arm and never clear the latch"


def _check_encode_refuses_non_finite(tmp: Path) -> str:
    del tmp
    codec = new_mavlink_codec()
    for value in (math.nan, math.inf, -math.inf):
        try:
            encode_command_long(codec, fw.MAV_CMD_COMPONENT_ARM_DISARM, param1=value)
        except ProtocolError:
            continue
        raise AssertionError(f"encode_command_long packed param1={value!r}")
    return "encode_command_long raises on NaN and infinity"


def _check_estop_latch(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    transport.press_estop()
    controller.poll_once()
    tel = controller.latest_telemetry
    _require(transport.servo_deg == 0 and not transport.armed, "E-Stop did not drive the servo safe and disarm")
    _require(tel is not None and tel.estop, "telemetry does not show the E-Stop latch")
    _require(controller.set_servo(60).code == DecisionCode.ESTOP_ACTIVE, "SET_SERVO was not refused under E-Stop")
    return "E-Stop latched, servo at 0 deg, commands refused"


def _check_reset_needs_operator(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    transport.press_estop()
    transport.release_estop()
    controller.poll_once()
    sent_before = len(transport.tx_history)
    decision = controller.reset_estop()
    _require(decision.code == DecisionCode.OPERATOR_CONFIRMATION_REQUIRED, f"got {decision.code.value}")
    _require(len(transport.tx_history) == sent_before, "an unconfirmed reset reached the wire")
    _require(transport.estop_latched, "the latch was cleared without operator confirmation")
    return "RESET_ESTOP without operator confirmation is refused before any byte is sent"


def _check_reset_blocked_while_held(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    transport.press_estop()
    controller.poll_once()
    _require(controller.reset_estop(operator_confirmed=True).allowed, "host gate refused a confirmed reset")
    controller.poll_once()
    _require(transport.estop_latched, "the latch cleared while the button was held")
    _require(controller.last_ack is not None and controller.last_ack.result == mavlink1.MAV_RESULT_DENIED,
             "firmware did not answer DENIED")
    return "firmware keeps the latch while the button is held"


def _check_operator_reset(tmp: Path) -> str:
    _clock, transport, _audit, controller = _armed_bench(tmp)
    transport.press_estop()
    transport.release_estop()
    controller.poll_once()
    _require(controller.reset_estop(operator_confirmed=True).allowed, "host gate refused a confirmed reset")
    controller.poll_once()
    ack = controller.last_ack
    _require(not transport.estop_latched and not transport.armed, "reset did not clear the latch to disarmed")
    _require(ack is not None and ack.command == fw.MAV_CMD_DO_FLIGHTTERMINATION
             and ack.result == mavlink1.MAV_RESULT_ACCEPTED, "reset was not acknowledged ACCEPTED")
    _require(controller.arm().allowed, "re-ARM refused after the reset")
    return "confirmed reset acknowledged, bench disarmed, re-ARM allowed"


def _check_diag_acked(tmp: Path) -> str:
    _clock, _transport, _audit, controller = _bench(tmp)
    _require(controller.request_diag().allowed, "DIAG refused")
    controller.poll_once()
    ack = controller.last_ack
    _require(ack is not None and ack.command == fw.MAV_CMD_REQUEST_MESSAGE
             and ack.result == mavlink1.MAV_RESULT_ACCEPTED, "DIAG was not acknowledged ACCEPTED")
    text = controller.last_statustext.text if controller.last_statustext is not None else ""
    _require(text.startswith("DIAG bus="), "no DIAG STATUSTEXT")
    return text


def _check_per_source_freshness(tmp: Path) -> str:
    clock, transport, _audit, controller = _armed_bench(tmp)
    transport.mute_outbound("HEARTBEAT", "SYS_STATUS")
    for _ in range(40):                       # 2 s of ATTITUDE and SCALED_IMU only
        clock.now += 0.05
        controller.poll_once()
    decision = controller.set_servo(120)
    _require(decision.code in (DecisionCode.STALE_TELEMETRY, DecisionCode.HEARTBEAT_HOLD),
             f"SET_SERVO allowed on stale E-Stop and battery state ({decision.code.value})")
    _require(transport.servo_deg == 0, "servo not returned to safe")
    return "SET_SERVO refused when HEARTBEAT and SYS_STATUS are stale, even with fresh ATTITUDE"


def _check_heartbeat_hold(tmp: Path) -> str:
    clock, transport, audit, controller = _armed_bench(tmp)
    transport.mute_outbound()                 # receive line dead, transmit line fine
    sent_before = len(transport.tx_history)
    _run_for(clock, controller, 4.0)
    sent = transport.tx_history[sent_before:]
    heartbeats = [frame for frame in sent if frame[5] == fw.MSG_ID_HEARTBEAT]
    disarms = [frame for frame in sent if frame[5] == fw.MSG_ID_COMMAND_LONG]
    _require(controller.heartbeat_hold, "host is not holding heartbeats")
    _require(len(disarms) == 1, f"expected one DISARM, saw {len(disarms)} commands")
    _require(len(heartbeats) <= 3, f"{len(heartbeats)} heartbeats were sent while blind")
    _require(not transport.armed and transport.servo_deg == 0, "bench still armed or servo not safe")
    _require(transport.watchdog_tripped, "firmware watchdog did not trip")
    _require(controller.execute_command("PING").code == DecisionCode.HEARTBEAT_HOLD, "PING fed the watchdog")

    transport.unmute_outbound()
    _run_for(clock, controller, 0.5)
    _require(not controller.heartbeat_hold, "heartbeats did not resume on fresh telemetry")
    _require(not transport.watchdog_tripped, "watchdog not cleared after heartbeats resumed")
    _require(verify_audit_chain(audit.path).valid, "audit chain invalid")
    return "one DISARM, heartbeats withheld, firmware watchdog tripped, resumed on fresh telemetry"


def _check_audit_non_finite(tmp: Path) -> str:
    log = tmp / "nan.jsonl"
    logger = AuditLogger(log)
    logger.append(event_type="TEST", command="X", decision="STATE", code="OK", reason="r",
                  telemetry={"batt_v": math.nan, "roll_deg": math.inf, "ok": 1.5})
    text = log.read_text(encoding="utf-8")
    _require("NaN" not in text and "Infinity" not in text, "non-standard JSON token written")
    record = json.loads(text, parse_constant=lambda name: (_ for _ in ()).throw(ValueError(name)))
    _require(record["telemetry"] == {"batt_v": None, "roll_deg": None, "ok": 1.5}, "non-finite values not mapped to null")
    _require(verify_audit_chain(log).valid, "chain invalid")
    return "NaN and infinity are written as null"


def _check_audit_torn_tail(tmp: Path) -> str:
    log = tmp / "torn.jsonl"
    logger = AuditLogger(log)
    for index in range(3):
        logger.append(event_type="TEST", command=f"C{index}", decision="STATE", code="OK", reason="r")
    with log.open("ab") as fh:
        fh.write(b'{"seq":4,"ts_utc":"20')      # power lost in the middle of a write
    _require(not verify_audit_chain(log).valid, "verifier accepted a torn line")
    recovered = AuditLogger(log)
    recovered.append(event_type="TEST", command="AFTER", decision="STATE", code="OK", reason="r")
    result = verify_audit_chain(log)
    _require(result.valid and result.entries_checked == 5, f"after recovery: {result.error}")
    _require((tmp / "torn.jsonl.torn").read_bytes().startswith(b'{"seq":4'), "torn bytes were not kept")

    lines = log.read_text(encoding="utf-8").splitlines()
    row = json.loads(lines[1])
    row["decision"] = "ALLOW"
    damaged = tmp / "damaged.jsonl"
    damaged.write_text("\n".join([lines[0], json.dumps(row), *lines[2:]]) + "\n", encoding="utf-8")
    try:
        AuditLogger(damaged)
    except AuditLogError:
        return "torn last line recovered to a sidecar; a damaged middle entry is refused"
    raise AssertionError("a log with a tampered entry was opened for writing")


def _check_audit_anchor(tmp: Path) -> str:
    log = tmp / "anchor.jsonl"
    logger = AuditLogger(log)
    for index in range(5):
        logger.append(event_type="TEST", command=f"C{index}", decision="STATE", code="OK", reason="r")
    tip = logger.last_hash
    lines = log.read_text(encoding="utf-8").splitlines()
    cut = tmp / "cut.jsonl"
    cut.write_text("\n".join(lines[:2]) + "\n", encoding="utf-8")
    _require(verify_audit_chain(cut).valid, "a cut chain is still a valid chain on its own")
    _require(not verify_audit_chain(cut, expect_tip=tip).valid, "expect_tip did not catch the cut")
    _require(not verify_audit_chain(cut, min_entries=5).valid, "min_entries did not catch the cut")
    _require(verify_audit_chain(log, expect_tip=tip, min_entries=5).valid, "the full log failed its own anchor")
    return "a log with its end cut off fails against the recorded tip hash and entry count"


def _check_parity(tmp: Path, ops: int) -> str:
    del tmp
    compiler = parity.find_compiler()
    if compiler is None:
        raise _Skip("no C compiler on this machine")
    if not (parity.default_firmware_dir() / parity.HARNESS_SOURCE).is_file():
        raise _Skip("firmware sources are not next to this package (not a source checkout)")
    result = parity.run_parity(seed=1, ops=ops)
    _require(result.ok, "; ".join(result.mismatches[:3]) or "no steps compared")
    return f"{result.steps_compared} steps and {result.frames_checked} frames identical"


def run_selftest(*, parity_ops: int = 500, include_parity: bool = True) -> list[CheckResult]:
    """Run every check and return the results in a fixed order."""
    checks: list[tuple[str, Callable[[Path], str]]] = [
        ("link.connect_and_telemetry", _check_link),
        ("gate.servo_requires_arm", _check_servo_requires_arm),
        ("command.arm_and_set_servo", _check_arm_and_servo),
        ("gate.refused_before_tx", _check_gate_pre_tx),
        ("firmware.non_finite_param1_denied", _check_non_finite_param1),
        ("protocol.encode_refuses_non_finite", _check_encode_refuses_non_finite),
        ("estop.latch_drives_servo_safe", _check_estop_latch),
        ("estop.reset_needs_operator", _check_reset_needs_operator),
        ("estop.reset_blocked_while_held", _check_reset_blocked_while_held),
        ("estop.operator_reset_acked", _check_operator_reset),
        ("firmware.diag_acked", _check_diag_acked),
        ("telemetry.per_source_freshness", _check_per_source_freshness),
        ("link.stale_telemetry_heartbeat_hold", _check_heartbeat_hold),
        ("audit.non_finite_is_null", _check_audit_non_finite),
        ("audit.torn_tail_recovered", _check_audit_torn_tail),
        ("audit.cut_tail_needs_anchor", _check_audit_anchor),
    ]
    if include_parity:
        checks.append(("parity.firmware_core", lambda tmp: _check_parity(tmp, parity_ops)))

    results: list[CheckResult] = []
    for check_id, check in checks:
        with tempfile.TemporaryDirectory(prefix="hil-selftest-") as tmp:
            try:
                results.append(CheckResult(check_id, PASS, check(Path(tmp))))
            except _Skip as exc:
                results.append(CheckResult(check_id, SKIP, str(exc)))
            except Exception as exc:  # noqa: BLE001 - a self-test reports every failure, it never stops at one
                results.append(CheckResult(check_id, FAIL, f"{type(exc).__name__}: {exc}"))
    return results
