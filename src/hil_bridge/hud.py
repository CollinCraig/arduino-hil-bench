"""Live terminal HUD for the sitl-mcp-guard native MAVLink v1 HIL Safety Bench."""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

from .audit import AuditLogError, AuditLogger, verify_audit_chain
from .cli import EXIT_CHECK_FAILED, EXIT_NO_DATA, EXIT_OK, EXIT_USAGE, envelope, print_json
from .controller import BenchController
from .safety_gate import SafetyConfig
from .transport import SerialMavlinkTransport, VirtualMavlinkBench

try:
    from rich.console import Console
    from rich.layout import Layout
    from rich.live import Live
    from rich.panel import Panel
    from rich.table import Table
    from rich.text import Text

    HAS_RICH = True
except ImportError:
    HAS_RICH = False


def _gauge_bar(value: float, low: float, high: float, width: int = 22) -> str:
    if high <= low:
        return "[" + "-" * width + "]"
    ratio = max(0.0, min(1.0, (value - low) / (high - low)))
    filled = round(ratio * width)
    return "[" + "#" * filled + "." * (width - filled) + "]"


def _bench_state_banner(controller: BenchController) -> tuple[str, str]:
    if not controller.transport.is_connected():
        return ("LINK LOST // FAIL-CLOSED", "bold white on red")

    tel = controller.latest_telemetry
    if tel is None:
        return ("WAITING FOR MAVLINK v1 TELEMETRY", "bold black on yellow")

    cfg = controller.gate.config
    age_ms = controller.telemetry_age_ms()
    if controller.heartbeat_hold:
        return ("STALE TELEMETRY // HOST HEARTBEATS WITHHELD // FAIL-CLOSED", "bold white on red")
    if age_ms is not None and age_ms > cfg.max_telemetry_age_s * 1000.0:
        return ("STALE TELEMETRY // FAIL-CLOSED", "bold white on red")
    if tel.estop:
        return ("PHYSICAL E-STOP LATCHED // SERVO AT 0 DEG (1000 us)", "bold white on red")
    if tel.watchdog:
        return ("WATCHDOG SAFE // HOST TIMEOUT 1500 MS", "bold white on dark_red")
    if tel.batt_v < cfg.min_batt_v:
        return (f"LOW BATTERY CUTOFF ({tel.batt_v:.2f} V < {cfg.min_batt_v:.2f} V)", "bold white on red")
    if not tel.imu_ok and (cfg.require_imu or controller.imu_seen_healthy):
        return ("IMU DISCONNECTED // FAIL-CLOSED", "bold white on red")
    if tel.imu_ok and (abs(tel.roll_deg) > cfg.max_roll_deg or abs(tel.pitch_deg) > cfg.max_pitch_deg):
        return (
            f"ATTITUDE TILT DENY (R={tel.roll_deg:+.1f} P={tel.pitch_deg:+.1f} deg)",
            "bold white on red",
        )
    if tel.imu_ok and (tel.accel_g > cfg.max_accel_g or tel.gyro_dps > cfg.max_gyro_dps):
        return (
            f"IMU SHOCK / VIBRATION DENY ({tel.accel_g:.2f} g, {tel.gyro_dps:.0f} dps)",
            "bold white on red",
        )
    if tel.armed:
        return ("ARMED // HEALTHY // MAVLINK v1 SAFETY GATE ACTIVE", "bold black on green")
    return ("DISARMED // STANDBY // SERVO SAFE (0 DEG / 1000 us)", "bold black on cyan")


def render_plain_text(controller: BenchController, *, demo_caption: str = "") -> str:
    state_label, _ = _bench_state_banner(controller)
    tel = controller.latest_telemetry
    cfg = controller.gate.config
    age_ms = controller.telemetry_age_ms()
    counts = controller.assembler.msg_counts

    lines: list[str] = []
    lines.append("=" * 82)
    lines.append(f" SITL-MCP-GUARD // MAVLINK v1 HIL BENCH (UNO R4 + LSM6DSOX) [{controller.transport.port_label}]")
    lines.append(f" STATE: {state_label}")
    if demo_caption:
        lines.append(f" DEMO : {demo_caption}")
    lines.append("=" * 82)

    if tel is None:
        lines.append(" MAVLink v1: waiting for HEARTBEAT + SYS_STATUS + ATTITUDE + SCALED_IMU...")
    else:
        batt_bar = _gauge_bar(tel.batt_v, 12.80, 16.80)
        batt_tag = "OK" if tel.batt_v >= cfg.min_batt_v else "CUTOFF"
        servo_bar = _gauge_bar(float(tel.servo_deg), 0.0, 180.0)
        fresh_str = f"{age_ms:4.0f} ms" if age_ms is not None else " N/A"

        if not tel.imu_ok:
            imu_tag = "DROP" if (cfg.require_imu or controller.imu_seen_healthy) else "UNWIRED"
            imu_att_str = f"LSM6DSOX {imu_tag} (auto-probes Wire A4/A5 & Wire1 Qwiic)"
            imu_shk_str = "N/A"
        else:
            max_tilt = max(abs(tel.roll_deg), abs(tel.pitch_deg))
            tilt_bar = _gauge_bar(max_tilt, 0.0, 60.0)
            tilt_tag = "OK" if max_tilt <= cfg.max_roll_deg else "TILT!"
            imu_att_str = (
                f"R={tel.roll_deg:+5.1f} P={tel.pitch_deg:+5.1f} Y={tel.yaw_deg:+5.1f} deg {tilt_bar} [{tilt_tag}]"
            )
            shock_ok = tel.accel_g <= cfg.max_accel_g and tel.gyro_dps <= cfg.max_gyro_dps
            shock_tag = "OK" if shock_ok else "SHOCK!"
            imu_shk_str = (
                f"{tel.accel_g:4.2f} g | {tel.gyro_dps:5.1f} dps [{shock_tag}] "
                f"(limits {cfg.max_accel_g:.1f} g / {cfg.max_gyro_dps:.0f} dps)"
            )

        lines.append(f" SYS_STATUS   : {tel.batt_v:5.2f} V {batt_bar} [{batt_tag}] (cutoff {cfg.min_batt_v:.2f} V)")
        lines.append(f" ATTITUDE     : {imu_att_str}")
        lines.append(f" SCALED_IMU   : {imu_shk_str}")
        lines.append(f" SERVO_RAW    : {tel.servo_deg:3d} deg ({tel.servo_pwm_us:4d} us) {servo_bar} (env 15..165 deg)")
        lines.append(
            f" MAVLink v1   : HB={counts.get('HEARTBEAT', 0)} ATT={counts.get('ATTITUDE', 0)} "
            f"SYS={counts.get('SYS_STATUS', 0)} IMU={counts.get('SCALED_IMU', 0)} "
            f"SRV={counts.get('SERVO_OUTPUT_RAW', 0)} | AGE={fresh_str} | BAD={controller.bad_frame_count}"
        )
        if controller.last_statustext is not None:
            lines.append(f" STATUSTEXT   : [sev={controller.last_statustext.severity}] {controller.last_statustext.text}")

    lines.append("-" * 82)
    if controller.audit is not None:
        lines.append(
            f" AUDIT CHAIN  : {controller.audit.path.name} | "
            f"{controller.audit.entry_count} entries | head={controller.audit.last_hash[:16]}..."
        )
    lines.append(" RECENT GATE DECISIONS:")
    if not controller.recent_events:
        lines.append("   (no events yet)")
    else:
        for ev in list(controller.recent_events)[-6:]:
            lines.append(f"   [{ev.decision:<5}] {ev.command:<16} {ev.code:<24} {ev.reason}")
    lines.append("-" * 82)
    if isinstance(controller.transport, VirtualMavlinkBench):
        lines.append(
            " Keys: [a]Arm [d]Disarm [1/2/3]45/90/135 [x]200 [n]NaN [e]E-Stop [r]Reset [b]Batt [t]Tilt [s]Shock [i]IMU [u]USB [q]Quit"
        )
    else:
        lines.append(" Keys: [a]Arm [d]Disarm [1/2/3]45/90/135deg [x]200deg [n]NaN [r]Reset E-Stop [q]Quit")
    return "\n".join(lines)


def render_rich_view(controller: BenchController, *, demo_caption: str = "") -> object:
    state_label, state_style = _bench_state_banner(controller)
    tel = controller.latest_telemetry
    cfg = controller.gate.config
    age_ms = controller.telemetry_age_ms()
    counts = controller.assembler.msg_counts

    header = Text()
    header.append("SITL-MCP-GUARD ", style="bold white")
    header.append("MAVLINK v1 PHYSICAL HIL BENCH  ", style="bold cyan")
    header.append(f"[{controller.transport.port_label}]\n", style="dim")
    header.append(f"  {state_label}  ", style=state_style)
    if demo_caption:
        header.append(f"\nDemo Step: {demo_caption}", style="bold yellow")

    sensors = Table.grid(padding=(0, 2))
    sensors.add_column(style="bold cyan", width=16)
    sensors.add_column()
    sensors.add_column(width=25)
    sensors.add_column()

    if tel is None:
        sensors.add_row("MAVLink v1", "Waiting for HEARTBEAT + SYS_STATUS + ATTITUDE + SCALED_IMU...", "", "")
    else:
        batt_ok = tel.batt_v >= cfg.min_batt_v
        batt_style = "green" if batt_ok else "bold red"
        sensors.add_row(
            "SYS_STATUS (A0)",
            Text(f"{tel.batt_v:5.2f} V", style=batt_style),
            Text(_gauge_bar(tel.batt_v, 12.80, 16.80), style=batt_style),
            Text("NOMINAL (cutoff 14.00 V)" if batt_ok else "LOW VOLTAGE CUTOFF", style=batt_style),
        )

        if not tel.imu_ok:
            dropped = cfg.require_imu or controller.imu_seen_healthy
            imu_style = "bold red" if dropped else "dim"
            sensors.add_row(
                "ATTITUDE (IMU)",
                Text("DISCONNECTED" if dropped else "UNWIRED", style=imu_style),
                Text("[Wire A4/A5 or Wire1 Qwiic]", style=imu_style),
                Text("FAIL-CLOSED (re-probing)" if dropped else "Graceful standby", style=imu_style),
            )
            sensors.add_row("SCALED_IMU", Text("N/A", style="dim"), Text("", style="dim"), Text("", style="dim"))
        else:
            max_tilt = max(abs(tel.roll_deg), abs(tel.pitch_deg))
            tilt_ok = max_tilt <= cfg.max_roll_deg
            tilt_style = "green" if tilt_ok else "bold red"
            sensors.add_row(
                "ATTITUDE (IMU)",
                Text(f"R={tel.roll_deg:+5.1f} P={tel.pitch_deg:+5.1f}", style=tilt_style),
                Text(_gauge_bar(max_tilt, 0.0, 60.0), style=tilt_style),
                Text(
                    f"LEVEL (limit +/-{cfg.max_roll_deg:.0f} deg)" if tilt_ok else "ATTITUDE ENVELOPE DENY",
                    style=tilt_style,
                ),
            )
            shock_ok = tel.accel_g <= cfg.max_accel_g and tel.gyro_dps <= cfg.max_gyro_dps
            shock_style = "green" if shock_ok else "bold red"
            sensors.add_row(
                "SCALED_IMU",
                Text(f"{tel.accel_g:4.2f} g | {tel.gyro_dps:5.1f} dps", style=shock_style),
                Text(_gauge_bar(tel.accel_g, 0.0, 4.0), style=shock_style),
                Text(
                    f"NOMINAL (< {cfg.max_accel_g:.1f} g / {cfg.max_gyro_dps:.0f} dps)" if shock_ok else "SHOCK / VIBRATION DENY",
                    style=shock_style,
                ),
            )

        servo_style = "green" if tel.armed else "cyan"
        sensors.add_row(
            "SERVO_RAW (D10)",
            Text(f"{tel.servo_deg:3d} deg ({tel.servo_pwm_us} us)", style=servo_style),
            Text(_gauge_bar(float(tel.servo_deg), 0.0, 180.0), style=servo_style),
            Text("Envelope: 15..165 deg (safe=0)", style="dim"),
        )

        fresh_ok = age_ms is not None and age_ms <= cfg.max_telemetry_age_s * 1000.0
        fresh_style = "green" if fresh_ok else "bold red"
        fresh_val = f"{age_ms:.0f} ms" if age_ms is not None else "N/A"
        sensors.add_row(
            "MAVLink v1 Link",
            Text(fresh_val, style=fresh_style),
            Text(f"HB={counts.get('HEARTBEAT', 0)} ATT={counts.get('ATTITUDE', 0)} SYS={counts.get('SYS_STATUS', 0)}", style="white"),
            Text(
                f"ESTOP={'LATCH' if tel.estop else 'OK'} WDT={'TRIP' if tel.watchdog else 'OK'} BAD={controller.bad_frame_count}",
                style="bold red" if (tel.estop or tel.watchdog) else "green",
            ),
        )

    events_table = Table(expand=True, box=None, padding=(0, 1))
    events_table.add_column("Decision", width=8)
    events_table.add_column("Command", width=16)
    events_table.add_column("Code", width=24)
    events_table.add_column("Reason")

    for ev in list(controller.recent_events)[-6:]:
        dec_style = "bold green" if ev.decision == "ALLOW" else ("bold red" if ev.decision in ("DENY", "FAULT") else "cyan")
        events_table.add_row(Text(ev.decision, style=dec_style), ev.command, ev.code, ev.reason)

    audit_footer = "Audit chain disabled"
    if controller.audit is not None:
        audit_footer = (
            f"SHA-256 Audit Chain: {controller.audit.path} | "
            f"entries={controller.audit.entry_count} | head={controller.audit.last_hash[:16]}..."
        )

    controls = (
        "[a] Arm  [d] Disarm  [1/2/3] 45/90/135  [x] 200  [n] NaN  [e] E-Stop  [r] Reset  "
        "[b] Batt  [t] Tilt  [s] Shock  [i] IMU Drop  [u] Yank USB  [q] Quit"
        if isinstance(controller.transport, VirtualMavlinkBench)
        else "[a] Arm  [d] Disarm  [1/2/3] 45/90/135 deg  [x] 200 deg (deny)  [n] NaN (deny)  [r] Reset E-Stop  [q] Quit"
    )

    layout = Layout()
    layout.split_column(
        Layout(Panel(header, border_style="cyan"), size=6 if demo_caption else 5),
        Layout(Panel(sensors, title="Live MAVLink v1 Telemetry (pymavlink, 115200 baud)", border_style="blue"), size=8),
        Layout(Panel(events_table, title="Fail-Closed Safety Gate & MAVLink Decisions", subtitle=audit_footer, border_style="magenta"), size=10),
        Layout(Panel(Text(controls, style="dim"), border_style="white"), size=3),
    )
    return layout


def _read_key_nonblocking() -> str | None:
    if os.name == "nt":
        import msvcrt

        if msvcrt.kbhit():
            return msvcrt.getwch().lower()
        return None
    return None


def _handle_key(key: str, controller: BenchController, *, operator: bool = False) -> bool:
    """Apply one key press. ``operator`` (the --operator flag) lets [r] clear the E-Stop latch."""
    if key == "q":
        return False
    if key == "a":
        controller.arm()
    elif key == "d":
        controller.disarm()
    elif key == "1":
        controller.set_servo(45)
    elif key == "2":
        controller.set_servo(90)
    elif key == "3":
        controller.set_servo(135)
    elif key == "x":
        controller.set_servo(200)
    elif key == "n":
        controller.set_servo(math.nan)
    elif key == "r":
        controller.reset_estop(operator_confirmed=operator)
    elif isinstance(controller.transport, VirtualMavlinkBench):
        v = controller.transport
        if key == "e":
            if v.estop_button_held:
                v.release_estop()
            else:
                v.press_estop()
        elif key == "b":
            v.set_battery_voltage(13.40 if v.batt_v >= 14.0 else 15.60)
        elif key == "t":
            if abs(v.roll_deg) > 35.0:
                v.set_attitude(0.4, -0.3)
            else:
                v.set_attitude(44.5, 4.0)
        elif key == "s":
            if v.accel_g > 2.20:
                v.clear_shock()
            else:
                v.inject_shock(accel_g=2.90, gyro_dps=315.0)
        elif key == "i":
            v.set_imu_connected(not v.imu_ok)
        elif key == "u":
            if v.is_connected():
                v.yank_cable()
            else:
                v.plug_cable()
                controller.attempt_reconnect()
    return True


def _run_demo_step(elapsed_s: float, stage: int, controller: BenchController) -> tuple[int, str]:
    assert isinstance(controller.transport, VirtualMavlinkBench)
    v = controller.transport
    # The script plays the operator on the simulator: it presses the virtual E-Stop and it
    # confirms the reset. On hardware the reset needs the --operator flag and a key press.

    steps = [
        (0.5, "1/7 Nominal MAV_CMD_COMPONENT_ARM_DISARM + DO_SET_SERVO 90 deg", lambda: (controller.arm(), controller.poll_once(), controller.set_servo(90))),
        (3.5, "2/7 Out-of-bounds (200 deg) and NaN denied BEFORE MAVLink TX", lambda: (controller.set_servo(200), controller.set_servo(math.nan))),
        (6.5, "3/7 Physical E-Stop pressed -> STATUSTEXT + 0 deg (1000 us)", lambda: (v.press_estop(), controller.poll_once(), controller.set_servo(60))),
        (9.5, "3/7 Release button + operator RESET_ESTOP + re-ARM", lambda: (v.release_estop(), controller.reset_estop(operator_confirmed=True), controller.poll_once(), controller.arm(), controller.poll_once(), controller.set_servo(75))),
        (12.5, "4/7 SYS_STATUS voltage < 14.0 V (13.40 V) -> low-voltage cutoff", lambda: (v.set_battery_voltage(13.40), controller.poll_once(), controller.set_servo(90))),
        (15.0, "4/7 Voltage restored (15.60 V) + re-ARM", lambda: (v.set_battery_voltage(15.60), controller.poll_once(), controller.arm(), controller.poll_once(), controller.set_servo(110))),
        (17.5, "5/7 ATTITUDE roll +44.5 deg > 35 deg -> attitude cutoff", lambda: (v.set_attitude(44.5, 5.0), controller.poll_once(), controller.set_servo(90))),
        (20.0, "5/7 Breadboard leveled -> re-ARM", lambda: (v.set_attitude(0.5, -0.2), controller.poll_once(), controller.arm(), controller.poll_once(), controller.set_servo(85))),
        (22.5, "6/7 SCALED_IMU shock (2.90 g) + I2C disconnect -> fail-closed", lambda: (v.inject_shock(accel_g=2.90, gyro_dps=315.0), controller.poll_once(), v.clear_shock(), v.set_imu_connected(False), controller.poll_once())),
        (25.0, "6/7 IMU reconnected -> re-ARM", lambda: (v.set_imu_connected(True), controller.poll_once(), controller.arm(), controller.poll_once())),
        (27.0, "7/7 USB-C cable yanked -> SerialException caught fail-closed", lambda: (v.yank_cable(), controller.set_servo(60))),
        (29.0, "7/7 USB-C plugged back in -> clean MAVLink reconnect", lambda: (v.plug_cable(), controller.attempt_reconnect(), controller.poll_once())),
    ]

    caption = "Starting VirtualMavlinkBench..."
    for idx, (trigger_s, text, action) in enumerate(steps):
        if elapsed_s >= trigger_s:
            caption = text
            if stage <= idx:
                action()
                stage = idx + 1
    return stage, caption


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m hil_bridge.hud",
        description="Live HUD for the sitl-mcp-guard MAVLink v1 Physical HIL Safety Bench.",
        epilog=(
            "Exit codes: 0 ok, 1 audit chain invalid at exit, 2 usage or unusable audit log, "
            "3 internal error, 4 no telemetry (--once)."
        ),
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--port", help="Serial COM port for Arduino UNO R4 WiFi (e.g., COM3)")
    mode.add_argument("--sim", action="store_true", help="Run with deterministic VirtualMavlinkBench")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--require-imu", action="store_true", help="Fail closed if LSM6DSOX is unwired at startup")
    parser.add_argument(
        "--audit-log",
        type=Path,
        default=Path("logs/hil_audit.jsonl"),
        help="Path to SHA-256 hash-chained JSONL audit log",
    )
    parser.add_argument("--demo", action="store_true", help="Run scripted 7-scenario showcase (requires --sim)")
    parser.add_argument("--once", action="store_true", help="Render one frame and exit (smoke test)")
    parser.add_argument("--plain", action="store_true", help="Force plain ANSI output instead of Rich")
    parser.add_argument(
        "--operator",
        action="store_true",
        help="A person is at the bench: let the [r] key clear the E-Stop latch (refused without this flag)",
    )
    parser.add_argument("--json", action="store_true", help="With --once: print one JSON object instead of text")
    return parser


def _once_state(controller: BenchController) -> dict[str, object]:
    """Machine-readable form of one HUD frame."""
    state_label, _ = _bench_state_banner(controller)
    tel = controller.latest_telemetry
    age_ms = controller.telemetry_age_ms()
    return {
        "port": controller.transport.port_label,
        "connected": controller.transport.is_connected(),
        "state": state_label,
        "heartbeat_hold": controller.heartbeat_hold,
        "telemetry": tel.to_audit_dict() if tel is not None else None,
        "telemetry_age_ms": round(age_ms, 1) if age_ms is not None else None,
        "bad_frames": controller.bad_frame_count,
        "audit": (
            {"entries": controller.audit.entry_count, "tip": controller.audit.last_hash}
            if controller.audit is not None
            else None
        ),
    }


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.demo and not args.sim:
        print("Error: --demo requires --sim mode.", file=sys.stderr)
        return EXIT_USAGE
    if args.json and not args.once:
        print("Error: --json requires --once.", file=sys.stderr)
        return EXIT_USAGE

    try:
        audit_logger = AuditLogger(args.audit_log)
    except AuditLogError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return EXIT_USAGE
    transport = (
        VirtualMavlinkBench()
        if args.sim
        else SerialMavlinkTransport(args.port, baudrate=args.baud)
    )
    controller = BenchController(
        transport,
        config=SafetyConfig(require_imu=args.require_imu),
        audit_logger=audit_logger,
    )
    controller.connect()

    if args.once:
        controller.poll_once()
        have_telemetry = controller.latest_telemetry is not None
        exit_code = EXIT_OK if have_telemetry else EXIT_NO_DATA
        if args.json:
            error = None if have_telemetry else {"code": "no_telemetry", "message": "No telemetry was received."}
            print_json(envelope("hil-bench.hud-once/1", exit_code, _once_state(controller), error))
        else:
            print(render_plain_text(controller))
        controller.disconnect()
        return exit_code

    use_rich = HAS_RICH and not args.plain
    start_t = time.monotonic()
    last_reconnect_t = 0.0
    demo_stage = 0
    demo_caption = ""

    try:
        if use_rich:
            console = Console()
            with Live(render_rich_view(controller, demo_caption=demo_caption), console=console, refresh_per_second=10, screen=True) as live:
                while True:
                    now = time.monotonic()
                    if args.demo:
                        demo_stage, demo_caption = _run_demo_step(now - start_t, demo_stage, controller)
                        if now - start_t >= 31.5:
                            break
                    if controller.transport.is_connected():
                        controller.send_heartbeat()
                        controller.poll_once()
                    elif not args.demo and (now - last_reconnect_t >= 1.5):
                        last_reconnect_t = now
                        controller.attempt_reconnect()

                    live.update(render_rich_view(controller, demo_caption=demo_caption))

                    key = _read_key_nonblocking()
                    if key is not None and not _handle_key(key, controller, operator=args.operator):
                        break
                    time.sleep(0.05)
        else:
            while True:
                now = time.monotonic()
                if args.demo:
                    demo_stage, demo_caption = _run_demo_step(now - start_t, demo_stage, controller)
                    if now - start_t >= 31.5:
                        break
                if controller.transport.is_connected():
                    controller.send_heartbeat()
                    controller.poll_once()
                elif not args.demo and (now - last_reconnect_t >= 1.5):
                    last_reconnect_t = now
                    controller.attempt_reconnect()

                sys.stdout.write("\x1b[2J\x1b[H" + render_plain_text(controller, demo_caption=demo_caption) + "\n")
                sys.stdout.flush()

                key = _read_key_nonblocking()
                if key is not None and not _handle_key(key, controller, operator=args.operator):
                    break
                time.sleep(0.10)
    except KeyboardInterrupt:
        pass
    finally:
        if controller.transport.is_connected():
            controller.disarm()
        controller.disconnect()

    check = verify_audit_chain(args.audit_log)
    status = "VALID" if check.valid else f"INVALID ({check.error})"
    print(f"\nAudit chain check: {status} ({check.entries_checked} entries, head={check.last_hash[:16]}...)")
    return EXIT_OK if check.valid else EXIT_CHECK_FAILED


if __name__ == "__main__":
    raise SystemExit(main())
