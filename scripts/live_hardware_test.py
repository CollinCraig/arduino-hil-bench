"""Live native MAVLink v1 hardware verification against a physical Arduino UNO R4 WiFi."""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import serial
from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from hil_bridge.audit import AuditLogger, verify_audit_chain
from hil_bridge.controller import BenchController
from hil_bridge.safety_gate import DecisionCode, SafetyConfig
from hil_bridge.transport import SerialMavlinkTransport


def _poll_for(controller: BenchController, seconds: float, *, send_hb: bool = True) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if send_hb:
            controller.send_heartbeat()
        controller.poll_once()
        time.sleep(0.03)


def main() -> int:
    parser = argparse.ArgumentParser(description="Live MAVLink v1 verification on physical UNO R4 WiFi.")
    parser.add_argument("--port", default="COM3", help="Serial COM port (default: COM3)")
    parser.add_argument("--audit-log", type=Path, default=Path("logs/live_mavlink_audit.jsonl"))
    args = parser.parse_args()

    # Phase A: Verify direct pymavlink v10 parser talks cleanly to the target serial port at 115200 baud.
    # Note: Do NOT use mavutil.mavserial on UNO R4 WiFi because mavserial opens at 1200 baud
    # first, triggering the UNO R4's 1200-baud bootloader reset.
    print(f"=== A. Direct pyserial (115200) + pymavlink v10 parser on {args.port} ===")
    ser = serial.Serial(args.port, 115200, timeout=0.1)
    time.sleep(0.2)
    ser.reset_input_buffer()
    parser_v1 = mavlink1.MAVLink(None)
    parser_v1.robust_parsing = True
    seen_types: dict[str, int] = {}
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        chunk = ser.read(256)
        for b in chunk:
            m = parser_v1.parse_char(bytes((b,)))
            if m is not None:
                mt = m.get_type()
                seen_types[mt] = seen_types.get(mt, 0) + 1
    ser.close()
    print("  pymavlink v1 message counts in 1.5s:", seen_types)
    assert seen_types.get("BAD_DATA", 0) == 0, f"Unexpected BAD_DATA frames: {seen_types}"
    for req in ("HEARTBEAT", "SYS_STATUS", "ATTITUDE", "SCALED_IMU", "SERVO_OUTPUT_RAW"):
        assert seen_types.get(req, 0) >= 1, f"Missing expected MAVLink message {req}: {seen_types}"

    # Phase B: Full BenchController fail-closed gate + live actuation + watchdog test
    if args.audit_log.exists():
        args.audit_log.unlink()

    audit = AuditLogger(args.audit_log)
    transport = SerialMavlinkTransport(args.port, baudrate=115200, boot_settle_s=0.3)
    controller = BenchController(transport, config=SafetyConfig(), audit_logger=audit)

    print(f"=== B. BenchController live MAVLink v1 session on {args.port} ===")
    assert controller.connect()
    _poll_for(controller, 0.8)
    assert controller.latest_telemetry is not None, "No assembled telemetry snapshot"

    # Request live DIAG STATUSTEXT
    assert controller.request_diag().allowed
    _poll_for(controller, 0.65)
    diag_msgs = [s.text for s in controller.recent_statustexts if s.text.startswith("DIAG ")]
    print("  Live DIAG STATUSTEXT:", diag_msgs[-1] if diag_msgs else controller.last_statustext)

    tel = controller.latest_telemetry
    print(
        f"  Live Telemetry: batt_v={tel.batt_v:.2f} V imu_ok={tel.imu_ok} "
        f"roll={tel.roll_deg:+.1f} deg pitch={tel.pitch_deg:+.1f} deg yaw={tel.yaw_deg:+.1f} deg "
        f"accel={tel.accel_g:.2f} g gyro={tel.gyro_dps:.1f} dps "
        f"servo={tel.servo_deg} deg ({tel.servo_pwm_us} us) armed={tel.armed} "
        f"estop={tel.estop} wdt={tel.watchdog} bad_crc={controller.bad_frame_count}"
    )
    assert controller.bad_frame_count == 0

    # Strict default gate check
    strict_arm = controller.arm()
    print(f"  Strict default ARM: allowed={strict_arm.allowed} code={strict_arm.code.value} ({strict_arm.reason})")

    # Explicit attitude check with battery threshold relaxed
    controller.gate.config = SafetyConfig(min_batt_v=0.0, max_roll_deg=35.0, max_pitch_deg=35.0)
    tilt_arm = controller.arm()
    print(f"  Tilt gate ARM:      allowed={tilt_arm.allowed} code={tilt_arm.code.value} ({tilt_arm.reason})")

    # Pre-TX denials
    for bad_val, expected in [
        (200, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (-5, DecisionCode.ENVELOPE_OUT_OF_BOUNDS),
        (math.nan, DecisionCode.NON_FINITE_COMMAND),
        (math.inf, DecisionCode.NON_FINITE_COMMAND),
    ]:
        dec = controller.set_servo(bad_val)
        assert not dec.allowed and dec.code == expected
    print("  Pre-TX denials (200, -5, NaN, Inf): ALL DENIED before MAVLink TX")

    # Bench-adapted live MAVLink actuation + 1500 ms hardware watchdog test
    controller.gate.config = SafetyConfig(min_batt_v=0.0, max_roll_deg=180.0, max_pitch_deg=180.0)
    assert controller.arm().allowed
    _poll_for(controller, 0.3)
    assert controller.latest_telemetry.armed is True

    for angle, expected_pwm in ((90, 1500), (45, 1250)):
        assert controller.set_servo(angle).allowed
        _poll_for(controller, 0.3)
        assert controller.latest_telemetry.servo_deg == angle
        assert controller.latest_telemetry.servo_pwm_us == expected_pwm
        print(f"  Live MAV_CMD_DO_SET_SERVO {angle} deg -> SERVO_OUTPUT_RAW={controller.latest_telemetry.servo_pwm_us} us")

    # Watchdog test: stay silent for 1.85 s while armed at 45 deg
    print("  Testing 1500 ms autonomous hardware watchdog (1.85 s host silence)...")
    _poll_for(controller, 1.85, send_hb=False)
    assert controller.latest_telemetry.watchdog is True
    assert controller.latest_telemetry.armed is False
    assert controller.latest_telemetry.servo_deg == 0
    assert controller.latest_telemetry.servo_pwm_us == 1000
    wdt_texts = [s.text for s in controller.recent_statustexts if "WATCHDOG" in s.text]
    print(f"  Hardware watchdog tripped cleanly: servo=0 deg (1000 us), STATUSTEXT={wdt_texts[-1] if wdt_texts else 'none'}")

    # Recover via GCS HEARTBEAT
    assert controller.send_heartbeat(force=True)
    _poll_for(controller, 0.65)
    assert controller.latest_telemetry.watchdog is False
    assert controller.latest_telemetry.armed is False
    print("  GCS HEARTBEAT cleared watchdog (remains safely disarmed at 0 deg)")

    controller.disconnect()
    chk = verify_audit_chain(args.audit_log)
    print(f"=== C. Audit chain: valid={chk.valid} entries={chk.entries_checked} head={chk.last_hash[:16]}... ===")
    assert chk.valid and chk.entries_checked >= 8
    print("ALL LIVE MAVLINK v1 HARDWARE CHECKS PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
