"""Regression tests for the host-side safety fixes: blind-link heartbeat hold, per-source
telemetry freshness, non-finite command parameters, the operator-gated E-Stop reset, and
the audit log (non-finite values, torn last line, second writer, cut-off tail)."""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import pytest
from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from hil_bridge import firmware_model as fw
from hil_bridge.audit import AuditLogError, AuditLogger, verify_audit_chain
from hil_bridge.controller import BenchController
from hil_bridge.hud import _handle_key
from hil_bridge.protocol import ProtocolError, encode_command_long, new_mavlink_codec
from hil_bridge.safety_gate import DecisionCode, SafetyConfig, SafetyGate
from hil_bridge.transport import VirtualMavlinkBench

ROOT = Path(__file__).resolve().parents[1]

# Tip hash and entry count of the two recorded hardware logs. A chain cannot show that its
# own end was cut off, so the expected end is written down here.
RECORDED_LOGS = {
    "logs/live_mavlink_audit.jsonl": (16, "6cb493fb4c606e6a573aae2a4ce1ba0815f195ac64405b781cd3499c90fb7a85"),
    "logs/live_hardware_audit.jsonl": (9, "30365b4f7a69f892b7fac10f908ef9b1fcbed08fc4d52df947c69224e932abf2"),
}


class ManualClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now


class CommandDroppingBench(VirtualMavlinkBench):
    """A virtual bench whose transmit line can lose COMMAND_LONG frames while heartbeats get through."""

    drop_commands = False

    def write_bytes(self, data: bytes) -> None:
        if self.drop_commands and len(data) > 5 and data[5] == fw.MSG_ID_COMMAND_LONG:
            self.tx_history.append(bytes(data))
            return
        super().write_bytes(data)


def make_bench(tmp_path: Path, *, bench_cls: type[VirtualMavlinkBench] = VirtualMavlinkBench,
               connect: bool = True) -> tuple[ManualClock, VirtualMavlinkBench, AuditLogger, BenchController]:
    clock = ManualClock()
    transport = bench_cls(clock=clock)
    audit = AuditLogger(tmp_path / "audit.jsonl")
    controller = BenchController(transport, audit_logger=audit, clock=clock)
    if connect:
        assert controller.connect() is True
    return clock, transport, audit, controller


def make_armed_bench(tmp_path: Path, **kwargs: object) -> tuple[ManualClock, VirtualMavlinkBench, AuditLogger, BenchController]:
    clock, transport, audit, controller = make_bench(tmp_path, **kwargs)  # type: ignore[arg-type]
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(90).allowed is True
    controller.poll_once()
    assert transport.armed is True and transport.servo_deg == 90
    return clock, transport, audit, controller


def run_hud_loop(clock: ManualClock, controller: BenchController, seconds: float, step_s: float = 0.05) -> None:
    """What the HUD does forever: send a heartbeat if one is due, then poll."""
    for _ in range(round(seconds / step_s)):
        clock.now += step_s
        controller.send_heartbeat()
        controller.poll_once()


def sent_since(transport: VirtualMavlinkBench, start: int) -> tuple[list[bytes], list[bytes]]:
    frames = transport.tx_history[start:]
    heartbeats = [f for f in frames if f[5] == fw.MSG_ID_HEARTBEAT]
    commands = [f for f in frames if f[5] == fw.MSG_ID_COMMAND_LONG]
    return heartbeats, commands


def raw_command(transport: VirtualMavlinkBench, command: int, param1: float, param2: float = 0.0) -> None:
    transport.write_bytes(fw.build_frame(fw.MSG_ID_COMMAND_LONG, fw.pack_command_long(command, param1, param2)))


def audit_rows(audit: AuditLogger) -> list[dict[str, object]]:
    return [json.loads(line) for line in audit.path.read_text(encoding="utf-8").splitlines()]


# ===================== Blind link: DISARM once, then let the firmware watchdog trip =====================


def test_stale_telemetry_while_armed_sends_one_disarm_and_stops_heartbeats(tmp_path: Path) -> None:
    clock, transport, audit, controller = make_armed_bench(tmp_path)

    transport.mute_outbound()  # the receive line fails, the transmit line still works
    start = len(transport.tx_history)
    run_hud_loop(clock, controller, 10.0)

    heartbeats, commands = sent_since(transport, start)
    assert controller.heartbeat_hold is True
    assert len(commands) == 1  # exactly one DISARM
    assert fw.pack_command_long(fw.MAV_CMD_COMPONENT_ARM_DISARM, 0.0) == commands[0][6:-2]
    assert len(heartbeats) <= 3  # only those sent before the telemetry went stale
    assert transport.armed is False
    assert transport.servo_deg == 0
    assert transport.watchdog_tripped is True

    rows = audit_rows(audit)
    assert [r["code"] for r in rows if r["event_type"] == "SAFE_RETURN"] == ["STALE_TELEMETRY"]
    holds = [r for r in rows if r["command"] == "HEARTBEAT_HOLD"]
    assert len(holds) == 1 and holds[0]["decision"] == "FAULT"
    assert verify_audit_chain(audit.path).valid is True


def test_watchdog_trips_even_when_the_disarm_frame_is_lost(tmp_path: Path) -> None:
    clock, transport, _audit, controller = make_armed_bench(tmp_path, bench_cls=CommandDroppingBench)
    assert isinstance(transport, CommandDroppingBench)

    transport.mute_outbound()
    transport.drop_commands = True  # the one DISARM never arrives
    start = len(transport.tx_history)
    run_hud_loop(clock, controller, 1.0)
    assert controller.heartbeat_hold is True
    assert transport.armed is True  # still armed: only the watchdog can save this

    run_hud_loop(clock, controller, 2.0)
    heartbeats, _commands = sent_since(transport, start)
    assert len(heartbeats) <= 3
    assert transport.watchdog_tripped is True
    assert transport.armed is False
    assert transport.servo_deg == 0


def test_heartbeats_resume_only_after_fresh_heartbeat_and_sys_status(tmp_path: Path) -> None:
    clock, transport, audit, controller = make_armed_bench(tmp_path)
    transport.mute_outbound()
    run_hud_loop(clock, controller, 3.0)
    assert controller.heartbeat_hold is True

    # ATTITUDE and SCALED_IMU come back, HEARTBEAT and SYS_STATUS do not: still blind.
    transport.mute_outbound("HEARTBEAT", "SYS_STATUS")
    start = len(transport.tx_history)
    run_hud_loop(clock, controller, 2.0)
    assert controller.heartbeat_hold is True
    assert sent_since(transport, start) == ([], [])

    transport.unmute_outbound()
    run_hud_loop(clock, controller, 0.5)
    assert controller.heartbeat_hold is False
    assert transport.watchdog_tripped is False
    assert sent_since(transport, start)[0]  # heartbeats flow again
    assert [r["command"] for r in audit_rows(audit)].count("HEARTBEAT_RESUME") == 1

    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(60).allowed is True


def test_only_disarm_is_sent_while_the_host_is_blind(tmp_path: Path) -> None:
    clock, transport, _audit, controller = make_armed_bench(tmp_path)
    transport.mute_outbound()
    run_hud_loop(clock, controller, 3.0)
    start = len(transport.tx_history)

    assert controller.send_heartbeat(force=True) is False
    assert controller.execute_command("PING").code == DecisionCode.HEARTBEAT_HOLD
    assert controller.request_diag().code == DecisionCode.HEARTBEAT_HOLD
    assert controller.reset_estop(operator_confirmed=True).code == DecisionCode.HEARTBEAT_HOLD
    assert controller.arm().code == DecisionCode.STALE_TELEMETRY
    assert controller.set_servo(90).code == DecisionCode.STALE_TELEMETRY
    assert sent_since(transport, start) == ([], [])

    assert controller.disarm().allowed is True
    assert len(sent_since(transport, start)[1]) == 1


def test_no_telemetry_after_connect_ends_heartbeats_after_the_grace_period(tmp_path: Path) -> None:
    clock, transport, audit, controller = make_bench(tmp_path, connect=False)
    transport.mute_outbound()  # the bench never answers
    assert controller.connect() is True
    grace_s = controller.gate.config.startup_telemetry_grace_s

    run_hud_loop(clock, controller, grace_s - 0.1)
    assert controller.heartbeat_hold is False  # still inside the grace period
    assert len(sent_since(transport, 0)[0]) >= 4

    run_hud_loop(clock, controller, 0.3)
    assert controller.heartbeat_hold is True
    start = len(transport.tx_history)
    run_hud_loop(clock, controller, 3.0)
    assert sent_since(transport, start) == ([], [])
    assert transport.watchdog_tripped is True
    assert [r["command"] for r in audit_rows(audit)].count("HEARTBEAT_HOLD") == 1


def test_corrupt_telemetry_starts_the_heartbeat_hold(tmp_path: Path) -> None:
    _clock, transport, _audit, controller = make_armed_bench(tmp_path)
    assert controller.latest_telemetry is not None
    controller.latest_telemetry = dataclasses.replace(controller.latest_telemetry, batt_v=math.nan)

    health = controller.enforce_runtime_health()
    assert health.code == DecisionCode.CORRUPT_TELEMETRY
    assert controller.heartbeat_hold is True
    assert transport.armed is False


def test_reconnect_starts_a_fresh_link_session(tmp_path: Path) -> None:
    clock, transport, _audit, controller = make_armed_bench(tmp_path)
    transport.mute_outbound()
    run_hud_loop(clock, controller, 3.0)
    assert controller.heartbeat_hold is True

    transport.yank_cable()
    controller.poll_once()
    transport.unmute_outbound()
    transport.plug_cable()
    assert controller.attempt_reconnect() is True
    assert controller.heartbeat_hold is False
    assert controller.latest_telemetry is not None
    assert controller.enforce_runtime_health().allowed is True


# ===================== Freshness is checked per source message =====================


def test_servo_is_refused_on_stale_estop_and_battery_state_with_fresh_attitude(tmp_path: Path) -> None:
    clock, transport, _audit, controller = make_armed_bench(tmp_path)

    transport.mute_outbound("HEARTBEAT", "SYS_STATUS")
    snapshot = None
    for _ in range(21):  # 1 s of ATTITUDE and SCALED_IMU only: the snapshot itself stays young
        clock.now += 0.05
        transport.emit_telemetry_now()
        snapshot, *_ = controller.assembler.feed(transport.read_bytes(4096), now_monotonic=clock.now)
    assert snapshot is not None
    assert clock.now - snapshot.host_rx_monotonic == 0.0  # fresh snapshot
    assert clock.now - snapshot.sys_rx_monotonic > 1.0  # built on old battery state

    gate = SafetyGate()
    decision = gate.evaluate_command("SET_SERVO", value=90, telemetry=snapshot, now_monotonic=clock.now, connected=True)
    assert decision.code == DecisionCode.STALE_TELEMETRY
    assert "SYS_STATUS" in decision.reason
    health = gate.check_runtime_health(snapshot, now_monotonic=clock.now, connected=True)
    assert health.code == DecisionCode.STALE_TELEMETRY

    # 10 s later the HEARTBEAT (E-Stop, armed) limit is long gone as well.
    for _ in range(200):
        clock.now += 0.05
        transport.emit_telemetry_now()
        snapshot, *_ = controller.assembler.feed(transport.read_bytes(4096), now_monotonic=clock.now)
    assert snapshot is not None
    for name in ("SET_SERVO", "ARM"):
        decision = gate.evaluate_command(name, value=90 if name == "SET_SERVO" else None, telemetry=snapshot,
                                         now_monotonic=clock.now, connected=True)
        assert decision.code == DecisionCode.STALE_TELEMETRY


@pytest.mark.parametrize("field, limit_name", [
    ("hb_rx_monotonic", "max_heartbeat_age_s"),
    ("sys_rx_monotonic", "max_sys_status_age_s"),
    ("att_rx_monotonic", "max_telemetry_age_s"),
    ("imu_rx_monotonic", "max_telemetry_age_s"),
])
def test_each_source_has_its_own_freshness_limit(tmp_path: Path, field: str, limit_name: str) -> None:
    clock, _transport, _audit, controller = make_armed_bench(tmp_path)
    tel = controller.latest_telemetry
    assert tel is not None
    gate = SafetyGate()
    limit_s = getattr(SafetyConfig(), limit_name)

    def decide(rx_monotonic: float) -> DecisionCode:
        frame = dataclasses.replace(tel, **{field: rx_monotonic})
        return gate.evaluate_command("SET_SERVO", value=90, telemetry=frame, now_monotonic=clock.now, connected=True).code

    assert decide(clock.now - limit_s + 0.01) == DecisionCode.OK
    assert decide(clock.now - limit_s - 0.01) == DecisionCode.STALE_TELEMETRY
    assert decide(clock.now + 5.0) == DecisionCode.STALE_TELEMETRY  # a time in the future is not fresh
    assert decide(math.nan) == DecisionCode.STALE_TELEMETRY
    assert decide(-math.inf) == DecisionCode.STALE_TELEMETRY


def test_telemetry_frame_without_source_times_fails_closed(tmp_path: Path) -> None:
    clock, _transport, _audit, controller = make_armed_bench(tmp_path)
    tel = controller.latest_telemetry
    assert tel is not None
    values = {f.name: getattr(tel, f.name) for f in dataclasses.fields(tel) if not f.name.endswith("_rx_monotonic")}
    bare = type(tel)(**values, host_rx_monotonic=clock.now)
    decision = SafetyGate().evaluate_command("ARM", telemetry=bare, now_monotonic=clock.now, connected=True)
    assert decision.code == DecisionCode.STALE_TELEMETRY


# ===================== Non-finite and off-value param1 =====================


@pytest.mark.parametrize("param1", [math.nan, math.inf, -math.inf, 0.5, 0.99999994, 1.0000001, 2.0, -1.0])
def test_malformed_arm_param1_is_denied_and_never_arms(tmp_path: Path, param1: float) -> None:
    _clock, transport, _audit, controller = make_bench(tmp_path)
    raw_command(transport, fw.MAV_CMD_COMPONENT_ARM_DISARM, param1)
    controller.poll_once()
    assert transport.armed is False
    assert controller.last_ack is not None
    assert controller.last_ack.result == mavlink1.MAV_RESULT_DENIED


@pytest.mark.parametrize("param1", [math.nan, math.inf, -math.inf, 0.5, -1.0, 1e-45])
def test_malformed_disarm_and_reset_param1_change_nothing(tmp_path: Path, param1: float) -> None:
    _clock, transport, _audit, controller = make_armed_bench(tmp_path)

    raw_command(transport, fw.MAV_CMD_COMPONENT_ARM_DISARM, param1)
    assert transport.armed is True and transport.servo_deg == 90  # refused, not read as disarm or arm

    raw_command(transport, fw.MAV_CMD_DO_FLIGHTTERMINATION, param1)
    assert transport.estop_latched is False and transport.armed is True  # refused, not read as terminate

    raw_command(transport, fw.MAV_CMD_DO_FLIGHTTERMINATION, 1.0)
    assert transport.estop_latched is True
    raw_command(transport, fw.MAV_CMD_DO_FLIGHTTERMINATION, param1)
    assert transport.estop_latched is True  # refused, not read as reset
    controller.poll_once()
    assert controller.last_ack is not None
    assert controller.last_ack.result == mavlink1.MAV_RESULT_DENIED

    raw_command(transport, fw.MAV_CMD_COMPONENT_ARM_DISARM, param1)
    assert transport.armed is False


@pytest.mark.parametrize("param1, param2", [(math.nan, 1500.0), (1.0, math.nan), (1.0, math.inf), (0.5, 1500.0), (2.0, 1500.0)])
def test_malformed_servo_command_is_denied(tmp_path: Path, param1: float, param2: float) -> None:
    _clock, transport, _audit, controller = make_armed_bench(tmp_path)
    raw_command(transport, fw.MAV_CMD_DO_SET_SERVO, param1, param2)
    controller.poll_once()
    assert transport.servo_deg == 90
    assert controller.last_ack is not None
    assert controller.last_ack.result == mavlink1.MAV_RESULT_DENIED


def test_encode_command_long_refuses_non_finite_parameters() -> None:
    codec = new_mavlink_codec()
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ProtocolError, match="param1"):
            encode_command_long(codec, mavlink1.MAV_CMD_COMPONENT_ARM_DISARM, param1=bad)
        with pytest.raises(ProtocolError, match="param7"):
            encode_command_long(codec, mavlink1.MAV_CMD_DO_SET_SERVO, param1=1.0, param7=bad)
    assert encode_command_long(codec, mavlink1.MAV_CMD_DO_SET_SERVO, param1=1.0, param2=1500.0)[0] == 0xFE


def test_only_well_formed_host_frames_feed_the_watchdog(tmp_path: Path) -> None:
    clock, transport, _audit, _controller = make_armed_bench(tmp_path)
    junk = (
        fw.build_frame(fw.MSG_ID_HEARTBEAT, bytes(8)),  # right id and CRC, wrong length
        fw.build_frame(fw.MSG_ID_COMMAND_LONG, bytes(32)),
        fw.build_frame(30, bytes(28)),  # ATTITUDE echoed back at the device
    )
    for index in range(9):
        clock.now += 0.2
        transport.write_bytes(junk[index % 3])
    assert transport.watchdog_tripped is True
    assert transport.armed is False


# ===================== RESET_ESTOP needs a person =====================


def test_reset_estop_is_refused_without_operator_confirmation(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_armed_bench(tmp_path)
    transport.press_estop()
    transport.release_estop()
    controller.poll_once()

    start = len(transport.tx_history)
    for decision in (controller.reset_estop(), controller.execute_command("RESET_ESTOP"),
                     controller.execute_command("reset_estop", 1)):
        assert decision.allowed is False
        assert decision.code == DecisionCode.OPERATOR_CONFIRMATION_REQUIRED
    assert sent_since(transport, start) == ([], [])
    assert transport.estop_latched is True
    denials = [r for r in audit_rows(audit) if r["code"] == "OPERATOR_CONFIRMATION_REQUIRED"]
    assert len(denials) == 3 and all(r["decision"] == "DENY" for r in denials)

    allowed = controller.reset_estop(operator_confirmed=True)
    assert allowed.allowed is True
    assert "operator" in allowed.reason
    controller.poll_once()
    assert transport.estop_latched is False
    assert verify_audit_chain(audit.path).valid is True


def test_hud_reset_key_needs_the_operator_flag(tmp_path: Path) -> None:
    _clock, transport, _audit, controller = make_armed_bench(tmp_path)
    transport.press_estop()
    transport.release_estop()
    controller.poll_once()

    assert _handle_key("r", controller) is True
    controller.poll_once()
    assert transport.estop_latched is True

    assert _handle_key("r", controller, operator=True) is True
    controller.poll_once()
    assert transport.estop_latched is False


# ===================== Audit log =====================


def test_audit_log_writes_non_finite_values_as_null(tmp_path: Path) -> None:
    log = tmp_path / "nan.jsonl"
    logger = AuditLogger(log)
    entry = logger.append(event_type="T", command="C", decision="STATE", code="OK", reason="r",
                          telemetry={"batt_v": math.nan, "nested": {"roll": -math.inf, "list": [math.inf, 1.5]}})
    assert entry.telemetry == {"batt_v": None, "nested": {"roll": None, "list": [None, 1.5]}}

    def strict(token: str) -> None:
        raise AssertionError(f"non-standard JSON token {token}")

    record = json.loads(log.read_text(encoding="utf-8"), parse_constant=strict)
    assert record["telemetry"] == entry.telemetry
    assert verify_audit_chain(log).valid is True


def test_audit_log_recovers_a_torn_last_line(tmp_path: Path) -> None:
    log = tmp_path / "torn.jsonl"
    logger = AuditLogger(log)
    for index in range(3):
        logger.append(event_type="T", command=f"C{index}", decision="STATE", code="OK", reason="r")
    tip_before = logger.last_hash
    with log.open("ab") as fh:
        fh.write(b'{"seq":4,"ts_utc":"2026-12-04T21')  # power lost in the middle of a write

    torn = verify_audit_chain(log)
    assert torn.valid is False and torn.torn_tail is True and torn.entries_checked == 3

    recovered = AuditLogger(log)
    assert recovered.recovered_torn_bytes == 32
    assert recovered.entry_count == 4
    rows = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
    assert rows[3]["code"] == "TORN_TAIL_RECOVERED" and rows[3]["prev_hash"] == tip_before
    assert (tmp_path / "torn.jsonl.torn").read_bytes() == b'{"seq":4,"ts_utc":"2026-12-04T21\n'

    recovered.append(event_type="T", command="AFTER", decision="STATE", code="OK", reason="r")
    result = verify_audit_chain(log)
    assert result.valid is True and result.entries_checked == 5


def test_audit_log_repairs_a_missing_final_newline(tmp_path: Path) -> None:
    log = tmp_path / "newline.jsonl"
    logger = AuditLogger(log)
    logger.append(event_type="T", command="A", decision="STATE", code="OK", reason="r")
    logger.append(event_type="T", command="B", decision="STATE", code="OK", reason="r")
    log.write_bytes(log.read_bytes().rstrip(b"\n"))  # the entry is whole, only its newline is missing

    reopened = AuditLogger(log)
    assert reopened.entry_count == 2 and reopened.recovered_torn_bytes == 0
    reopened.append(event_type="T", command="C", decision="STATE", code="OK", reason="r")
    result = verify_audit_chain(log)
    assert result.valid is True and result.entries_checked == 3
    assert not (tmp_path / "newline.jsonl.torn").exists()


def test_audit_log_refuses_a_damaged_log_and_leaves_it_untouched(tmp_path: Path) -> None:
    log = tmp_path / "damaged.jsonl"
    logger = AuditLogger(log)
    for index in range(4):
        logger.append(event_type="T", command=f"C{index}", decision="DENY", code="X", reason="r")
    lines = log.read_text(encoding="utf-8").splitlines()

    row = json.loads(lines[1])
    row["decision"] = "ALLOW"
    cases = {
        "edited middle entry": [lines[0], json.dumps(row), lines[2], lines[3]],
        "edited last entry": [lines[0], lines[1], lines[2], lines[3].replace('"DENY"', '"ALLOW"')],
        "torn middle line": [lines[0], lines[1][:40], lines[2], lines[3]],
        "removed middle entry": [lines[0], lines[2], lines[3]],
    }
    for label, content in cases.items():
        damaged = tmp_path / f"{label.replace(' ', '_')}.jsonl"
        damaged.write_text("\n".join(content) + "\n", encoding="utf-8")
        before = damaged.read_bytes()
        result = verify_audit_chain(damaged)
        assert result.valid is False and result.torn_tail is False, label
        with pytest.raises(AuditLogError, match="integrity check"):
            AuditLogger(damaged)
        assert damaged.read_bytes() == before, label
        assert not damaged.with_name(damaged.name + ".torn").exists(), label


def test_two_loggers_on_one_file_extend_one_chain(tmp_path: Path) -> None:
    log = tmp_path / "shared.jsonl"
    first = AuditLogger(log)
    first.append(event_type="T", command="A1", decision="STATE", code="OK", reason="r")
    second = AuditLogger(log)
    for index in range(4):
        first.append(event_type="T", command=f"A{index + 2}", decision="STATE", code="OK", reason="r")
        second.append(event_type="T", command=f"B{index + 1}", decision="STATE", code="OK", reason="r")

    result = verify_audit_chain(log)
    assert result.valid is True and result.entries_checked == 9
    assert second.entry_count == 9 and second.last_hash == result.last_hash
    AuditLogger(log).append(event_type="T", command="C", decision="STATE", code="OK", reason="r")
    assert verify_audit_chain(log).entries_checked == 10


def test_verifier_is_strict_about_json(tmp_path: Path) -> None:
    log = tmp_path / "strict.jsonl"
    logger = AuditLogger(log)
    logger.append(event_type="T", command="A", decision="STATE", code="OK", reason="r")
    line = log.read_text(encoding="utf-8").strip()

    def verdict(text: str) -> str | None:
        target = tmp_path / "case.jsonl"
        target.write_text(text + "\n", encoding="utf-8")
        result = verify_audit_chain(target)
        return None if result.valid else result.error

    assert verdict(line) is None
    assert "sequence mismatch" in str(verdict(line.replace('"seq":1', '"seq":true')))
    assert "sequence mismatch" in str(verdict(line.replace('"seq":1', '"seq":1.0')))
    assert "duplicate key" in str(verdict(line[:-1] + ',"decision":"ALLOW"}'))
    assert "non-standard JSON constant" in str(verdict(line.replace('"telemetry":null', '"telemetry":NaN')))
    assert "not a JSON object" in str(verdict("[1, 2]"))


def test_a_cut_off_tail_needs_an_outside_anchor(tmp_path: Path) -> None:
    log = tmp_path / "full.jsonl"
    logger = AuditLogger(log)
    for index in range(5):
        logger.append(event_type="T", command=f"C{index}", decision="STATE", code="OK", reason="r")
    tip = logger.last_hash

    cut = tmp_path / "cut.jsonl"
    cut.write_text("\n".join(log.read_text(encoding="utf-8").splitlines()[:2]) + "\n", encoding="utf-8")
    assert verify_audit_chain(cut).valid is True  # the chain alone cannot see the missing end

    by_tip = verify_audit_chain(cut, expect_tip=tip)
    assert by_tip.valid is False and "tip hash" in str(by_tip.error)
    by_count = verify_audit_chain(cut, min_entries=5)
    assert by_count.valid is False and "at least 5" in str(by_count.error)
    assert verify_audit_chain(log, expect_tip=tip.upper(), min_entries=5).valid is True


@pytest.mark.parametrize("name", sorted(RECORDED_LOGS))
def test_recorded_hardware_logs_still_end_where_they_did(name: str) -> None:
    entries, tip = RECORDED_LOGS[name]
    result = verify_audit_chain(ROOT / name, expect_tip=tip, min_entries=entries)
    assert result.valid is True, result.error
    assert result.entries_checked == entries
