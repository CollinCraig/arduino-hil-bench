"""Comprehensive pytest suite for the native MAVLink v1 UNO R4 WiFi + LSM6DSOX HIL Safety Bench."""

from __future__ import annotations

import json
import math
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest
from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from hil_bridge.audit import AuditLogger, verify_audit_chain
from hil_bridge.controller import BenchController
from hil_bridge.hud import main as hud_main
from hil_bridge.hud import render_plain_text, render_rich_view
from hil_bridge.protocol import (
    MavlinkTelemetryAssembler,
    angle_to_pwm_us,
    encode_command_long,
    encode_gcs_heartbeat,
    new_mavlink_codec,
    pwm_us_to_angle,
)
from hil_bridge.safety_gate import DecisionCode, SafetyConfig
from hil_bridge.transport import (
    SerialException,
    SerialMavlinkTransport,
    TransportDisconnectedError,
    VirtualMavlinkBench,
)


class ManualClock:
    """Deterministic monotonic clock for zero-sleep timing tests."""

    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> float:
        self.now += seconds
        return self.now


def make_bench(
    tmp_path: Path,
    *,
    config: SafetyConfig | None = None,
    initial_batt_v: float = 15.60,
    initial_imu_ok: bool = True,
    initial_roll_deg: float = 0.4,
    initial_pitch_deg: float = -0.3,
) -> tuple[ManualClock, VirtualMavlinkBench, AuditLogger, BenchController]:
    clock = ManualClock()
    transport = VirtualMavlinkBench(
        clock=clock,
        initial_batt_v=initial_batt_v,
        initial_imu_ok=initial_imu_ok,
        initial_roll_deg=initial_roll_deg,
        initial_pitch_deg=initial_pitch_deg,
    )
    audit = AuditLogger(tmp_path / "hil_audit.jsonl")
    controller = BenchController(
        transport,
        config=config or SafetyConfig(),
        audit_logger=audit,
        clock=clock,
    )
    assert controller.connect() is True
    return clock, transport, audit, controller


# ===================== MAVLink v1 Protocol & Framing Tests =====================


def test_pwm_angle_roundtrip_and_clamping() -> None:
    for deg, expected_pwm in [(0, 1000), (45, 1250), (90, 1500), (135, 1750), (180, 2000)]:
        assert angle_to_pwm_us(deg) == expected_pwm
        assert pwm_us_to_angle(expected_pwm) == deg
    assert angle_to_pwm_us(-20) == 1000
    assert angle_to_pwm_us(250) == 2000


def test_mavlink_v1_encoding_starts_with_0xfe_and_parses_cleanly() -> None:
    codec = new_mavlink_codec(src_system=255, src_component=190)
    hb_bytes = encode_gcs_heartbeat(codec)
    assert hb_bytes[0] == 0xFE

    cmd_bytes = encode_command_long(
        codec,
        mavlink1.MAV_CMD_DO_SET_SERVO,
        param1=1.0,
        param2=1500.0,
    )
    assert cmd_bytes[0] == 0xFE

    parser = mavlink1.MAVLink(None)
    parsed = [parser.parse_char(bytes((b,))) for b in (hb_bytes + cmd_bytes)]
    msgs = [m for m in parsed if m is not None]
    assert [m.get_type() for m in msgs] == ["HEARTBEAT", "COMMAND_LONG"]
    assert msgs[1].command == mavlink1.MAV_CMD_DO_SET_SERVO
    assert msgs[1].param2 == pytest.approx(1500.0)


def test_assembler_rejects_corrupt_crc_and_non_finite_attitude() -> None:
    asm = MavlinkTelemetryAssembler()
    codec = new_mavlink_codec(src_system=1, src_component=1)

    # Valid HEARTBEAT + SYS_STATUS + ATTITUDE + SCALED_IMU
    hb = mavlink1.MAVLink_heartbeat_message(2, 3, 0x01, 0, 3, 3).pack(codec)
    sys_msg = mavlink1.MAVLink_sys_status_message(
        0x02000003, 0x02000003, 0x02000003, 100, 15500, -1, 70, 0, 0, 0, 0, 0, 0
    ).pack(codec)
    att = mavlink1.MAVLink_attitude_message(1000, 0.1, -0.1, 0.0, 0.0, 0.0, 0.0).pack(codec)
    imu = mavlink1.MAVLink_scaled_imu_message(1000, 0, 0, 1000, 0, 0, 0, 0, 0, 0).pack(codec)

    # No snapshot until every source the safety gate reads has been received once
    partial, _acks0, _st0, errs0 = asm.feed(bytes(hb + sys_msg + att), now_monotonic=9.9)
    assert partial is None
    assert errs0 == []

    snap, _acks, _st, errs = asm.feed(bytes(imu), now_monotonic=10.0)
    assert snap is not None
    assert (snap.hb_rx_monotonic, snap.sys_rx_monotonic, snap.att_rx_monotonic, snap.imu_rx_monotonic) == (
        9.9,
        9.9,
        9.9,
        10.0,
    )
    assert errs == []
    assert snap.batt_v == pytest.approx(15.5)

    # Flip CRC byte on ATTITUDE -> BAD_DATA rejected without overwriting good state
    corrupt = bytearray(att)
    corrupt[-1] ^= 0xFF
    snap2, _acks2, _st2, errs2 = asm.feed(bytes(corrupt), now_monotonic=10.1)
    assert snap2 is None
    assert len(errs2) >= 1
    assert asm.bad_frame_count >= 1

    # Non-finite ATTITUDE (NaN roll) rejected cleanly
    nan_att = mavlink1.MAVLink_attitude_message(1100, math.nan, 0.0, 0.0, 0.0, 0.0, 0.0).pack(codec)
    snap3, _acks3, _st3, errs3 = asm.feed(bytes(nan_att), now_monotonic=10.2)
    assert snap3 is None
    assert any("non-finite" in e for e in errs3)


def test_corrupt_bytes_on_wire_do_not_corrupt_live_telemetry(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)
    good_batt = controller.latest_telemetry.batt_v  # type: ignore[union-attr]

    # Inject truncated / invalid CRC MAVLink frame
    transport.inject_corrupt_bytes(bytes([0xFE, 0x09, 0x01, 0x01, 0x01, 0x00, 0, 0, 0, 0, 2, 3, 1, 3, 3, 0x00, 0x00]))
    controller.poll_once()

    assert controller.bad_frame_count >= 1
    assert controller.latest_telemetry is not None
    assert controller.latest_telemetry.batt_v == pytest.approx(good_batt)
    assert verify_audit_chain(audit.path).valid is True


# ===================== Audit Log Chain Tests =====================


def test_audit_chain_detects_tampering_and_deletion(tmp_path: Path) -> None:
    log_path = tmp_path / "chain.jsonl"
    logger = AuditLogger(log_path)
    logger.append(event_type="COMMAND", command="ARM", decision="ALLOW", code="OK", reason="ok")
    logger.append(event_type="COMMAND", command="SET_SERVO 90", decision="ALLOW", code="OK", reason="ok")
    logger.append(event_type="COMMAND", command="SET_SERVO 200", decision="DENY", code="ENVELOPE_OUT_OF_BOUNDS", reason="oob")

    res = verify_audit_chain(log_path)
    assert res.valid is True
    assert res.entries_checked == 3

    logger2 = AuditLogger(log_path)
    logger2.append(event_type="COMMAND", command="DISARM", decision="ALLOW", code="OK", reason="done")
    assert verify_audit_chain(log_path).entries_checked == 4

    lines = log_path.read_text(encoding="utf-8").splitlines()
    row2 = json.loads(lines[1])
    row2["decision"] = "DENY"
    tampered_path = tmp_path / "tampered.jsonl"
    tampered_path.write_text("\n".join([lines[0], json.dumps(row2), lines[2], lines[3]]) + "\n", encoding="utf-8")
    tampered_res = verify_audit_chain(tampered_path)
    assert tampered_res.valid is False
    assert tampered_res.failed_line == 2

    deleted_path = tmp_path / "deleted.jsonl"
    deleted_path.write_text("\n".join([lines[0], lines[2], lines[3]]) + "\n", encoding="utf-8")
    deleted_res = verify_audit_chain(deleted_path)
    assert deleted_res.valid is False
    assert deleted_res.failed_line == 2


# ===================== 7 Core MAVLink v1 HIL Fault Scenarios =====================


def test_scenario_1_nominal_allow_servo_move_and_audit_chain(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)

    assert controller.set_servo(90).code == DecisionCode.NOT_ARMED

    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.latest_telemetry is not None
    assert controller.latest_telemetry.armed is True

    assert controller.set_servo(90).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 90
    assert controller.latest_telemetry.servo_deg == 90
    assert controller.latest_telemetry.servo_pwm_us == 1500
    assert controller.last_ack is not None
    assert controller.last_ack.result == mavlink1.MAV_RESULT_ACCEPTED

    check = verify_audit_chain(audit.path)
    assert check.valid is True
    assert check.entries_checked >= 4


def test_scenario_2_out_of_bounds_and_nan_inf_denied_before_mavlink_tx(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)
    assert controller.arm().allowed is True
    controller.poll_once()

    tx_before = len(transport.tx_history)

    for bad_angle, expected_code in [
        (14.9, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (0, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (-10, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (165.1, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (200, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (math.nan, DecisionCode.NON_FINITE_COMMAND),
        (math.inf, DecisionCode.NON_FINITE_COMMAND),
        (-math.inf, DecisionCode.NON_FINITE_COMMAND),
        ("90", DecisionCode.NON_FINITE_COMMAND),
        (True, DecisionCode.NON_FINITE_COMMAND),
    ]:
        dec = controller.set_servo(bad_angle)
        assert dec.allowed is False
        assert dec.code == expected_code

    assert len(transport.tx_history) == tx_before
    assert transport.servo_deg == 0
    assert verify_audit_chain(audit.path).valid is True


def test_scenario_3_physical_estop_latch_statustext_and_release_reset(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(120).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 120

    transport.press_estop()
    assert transport.servo_deg == 0
    assert transport.armed is False
    assert transport.estop_latched is True

    controller.poll_once()
    assert controller.latest_telemetry is not None
    assert controller.latest_telemetry.estop is True
    assert any("ESTOP LATCHED" in s.text for s in controller.recent_statustexts)
    assert controller.set_servo(60).code == DecisionCode.ESTOP_ACTIVE

    # RESET_ESTOP without operator confirmation never reaches the wire
    tx_before_reset = len(transport.tx_history)
    assert controller.reset_estop().code == DecisionCode.OPERATOR_CONFIRMATION_REQUIRED
    assert len(transport.tx_history) == tx_before_reset

    # RESET_ESTOP while physical button is held is denied by hardware COMMAND_ACK + STATUSTEXT
    assert controller.reset_estop(operator_confirmed=True).allowed is True
    controller.poll_once()
    assert controller.last_ack is not None
    assert controller.last_ack.result == mavlink1.MAV_RESULT_DENIED
    assert any("BUTTON HELD" in s.text for s in controller.recent_statustexts)
    assert transport.estop_latched is True

    # Release button: latch holds until explicit RESET_ESTOP
    transport.release_estop()
    assert controller.arm().code == DecisionCode.ESTOP_ACTIVE

    assert controller.reset_estop().allowed is False
    assert transport.estop_latched is True
    assert controller.reset_estop(operator_confirmed=True).allowed is True
    controller.poll_once()
    assert transport.estop_latched is False
    assert controller.last_ack.command == mavlink1.MAV_CMD_DO_FLIGHTTERMINATION
    assert controller.last_ack.result == mavlink1.MAV_RESULT_ACCEPTED
    assert controller.latest_telemetry.armed is False
    assert transport.servo_deg == 0

    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(75).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 75
    assert verify_audit_chain(audit.path).valid is True


def test_scenario_4_potentiometer_low_voltage_cutoff_and_safe_return(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(105).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 105

    transport.set_battery_voltage(13.55)
    controller.poll_once()

    assert transport.armed is False
    assert transport.servo_deg == 0
    assert controller.arm().code == DecisionCode.LOW_BATTERY
    assert controller.set_servo(60).code == DecisionCode.LOW_BATTERY

    transport.set_battery_voltage(15.20)
    controller.poll_once()
    assert controller.arm().allowed is True
    assert verify_audit_chain(audit.path).valid is True


def test_scenario_5_imu_attitude_tilt_violation_and_recovery(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path)
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(110).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 110

    transport.set_attitude(roll_deg=42.5, pitch_deg=3.0)
    controller.poll_once()
    assert transport.armed is False
    assert transport.servo_deg == 0
    assert controller.set_servo(90).code == DecisionCode.ATTITUDE_LIMIT_EXCEEDED
    assert controller.arm().code == DecisionCode.ATTITUDE_LIMIT_EXCEEDED

    transport.set_attitude(roll_deg=1.0, pitch_deg=-38.2)
    controller.poll_once()
    assert controller.arm().code == DecisionCode.ATTITUDE_LIMIT_EXCEEDED

    transport.set_attitude(roll_deg=0.5, pitch_deg=-0.4)
    controller.poll_once()
    assert controller.arm().allowed is True
    assert verify_audit_chain(audit.path).valid is True


def test_scenario_6_imu_shock_midrun_disconnect_and_unwired_startup(tmp_path: Path) -> None:
    _clock, transport, audit, controller = make_bench(tmp_path, initial_imu_ok=True)
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(95).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 95

    # Shock spike
    transport.inject_shock(accel_g=2.85, gyro_dps=310.0)
    controller.poll_once()
    assert transport.armed is False
    assert transport.servo_deg == 0
    assert controller.arm().code == DecisionCode.IMU_SHOCK_DETECTED

    # Recover and re-arm
    transport.clear_shock()
    controller.poll_once()
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(80).allowed is True
    controller.poll_once()

    # Mid-run I2C disconnect -> fail-closed
    transport.set_imu_connected(False)
    controller.poll_once()
    assert transport.armed is False
    assert transport.servo_deg == 0
    assert controller.arm().code == DecisionCode.IMU_DISCONNECTED

    # Reconnect IMU -> recovery
    transport.set_imu_connected(True)
    controller.poll_once()
    assert controller.arm().allowed is True
    assert verify_audit_chain(audit.path).valid is True

    # Graceful unwired startup (require_imu=False)
    _c2, t2, a2, unwired_ctrl = make_bench(tmp_path / "unwired", initial_imu_ok=False)
    assert unwired_ctrl.arm().allowed is True
    unwired_ctrl.poll_once()
    assert unwired_ctrl.set_servo(70).allowed is True
    unwired_ctrl.poll_once()
    assert t2.servo_deg == 70
    assert verify_audit_chain(a2.path).valid is True

    # Strict mode (require_imu=True)
    _c3, _t3, _a3, strict_ctrl = make_bench(
        tmp_path / "strict",
        config=SafetyConfig(require_imu=True),
        initial_imu_ok=False,
    )
    assert strict_ctrl.arm().code == DecisionCode.IMU_DISCONNECTED


def test_scenario_7_usb_cable_yank_stale_watchdog_and_reconnect(tmp_path: Path) -> None:
    clock, transport, audit, controller = make_bench(tmp_path)
    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(115).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 115

    # Stale telemetry (> 500 ms) fails closed: command denied, one DISARM sent, heartbeats held
    clock.advance(0.600)
    assert controller.set_servo(90).code == DecisionCode.STALE_TELEMETRY
    assert controller.heartbeat_hold is True
    assert transport.armed is False
    assert transport.servo_deg == 0

    controller.poll_once()
    assert controller.heartbeat_hold is False
    assert controller.send_heartbeat(force=True) is True
    controller.poll_once()

    # Yank USB-C cable
    transport.yank_cable()
    controller.poll_once()
    assert transport.is_connected() is False
    assert controller.set_servo(90).code == DecisionCode.SERIAL_DISCONNECTED
    assert controller.attempt_reconnect() is False

    # Advance > 1500 ms -> autonomous firmware watchdog trips
    clock.advance(1.600)
    transport.plug_cable()
    assert transport.watchdog_tripped is True
    assert transport.armed is False
    assert transport.servo_deg == 0

    # Reconnect cleanly via GCS HEARTBEAT
    assert controller.attempt_reconnect() is True
    assert transport.watchdog_tripped is False
    assert controller.latest_telemetry is not None
    assert controller.latest_telemetry.watchdog is False
    assert controller.latest_telemetry.armed is False

    assert controller.arm().allowed is True
    controller.poll_once()
    assert controller.set_servo(60).allowed is True
    controller.poll_once()
    assert transport.servo_deg == 60
    assert verify_audit_chain(audit.path).valid is True


def test_diag_request_emits_statustext(tmp_path: Path) -> None:
    _clock, _transport, audit, controller = make_bench(tmp_path)
    assert controller.request_diag().allowed is True
    controller.poll_once()
    assert controller.last_statustext is not None
    assert "DIAG bus=Wire addr=0x6A" in controller.last_statustext.text
    assert controller.last_ack is not None
    assert controller.last_ack.command == mavlink1.MAV_CMD_REQUEST_MESSAGE
    assert controller.last_ack.result == mavlink1.MAV_RESULT_ACCEPTED
    assert verify_audit_chain(audit.path).valid is True


# ===================== Real Serial Transport Error Handling =====================


def test_serial_transport_catches_serial_exception_on_read_and_write() -> None:
    fake_ser = MagicMock()
    fake_ser.in_waiting = 16
    fake_ser.read.side_effect = SerialException("ClearCommError failed (device disconnected)")
    fake_ser.write.side_effect = SerialException("WriteFile failed (device disconnected)")

    with patch("hil_bridge.transport.serial.Serial", return_value=fake_ser):
        tr = SerialMavlinkTransport("COM99", boot_settle_s=0.0)
        tr.connect()
        assert tr.is_connected() is True

        with pytest.raises(TransportDisconnectedError):
            tr.read_bytes()
        assert tr.is_connected() is False

        tr.connect()
        with pytest.raises(TransportDisconnectedError):
            tr.write_bytes(b"\xfe")
        assert tr.is_connected() is False


# ===================== HUD Smoke Tests =====================


def test_hud_once_and_renderers(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    audit_path = tmp_path / "hud_audit.jsonl"
    rc = hud_main(["--sim", "--once", "--audit-log", str(audit_path)])
    assert rc == 0
    out = capsys.readouterr().out
    assert "MAVLINK v1 HIL BENCH" in out
    assert "ATTITUDE" in out
    assert verify_audit_chain(audit_path).valid is True

    _clock, _transport, _audit, controller = make_bench(tmp_path / "rich")
    plain = render_plain_text(controller, demo_caption="test")
    assert "DEMO : test" in plain
    rich_view = render_rich_view(controller, demo_caption="test")
    assert rich_view is not None
