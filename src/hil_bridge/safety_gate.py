"""Fail-closed safety gate for physical UNO R4 WiFi + LSM6DSOX HIL bench commands."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .protocol import TelemetryFrame


class DecisionCode(str, Enum):
    OK = "OK"
    SERIAL_DISCONNECTED = "SERIAL_DISCONNECTED"
    NO_TELEMETRY = "NO_TELEMETRY"
    STALE_TELEMETRY = "STALE_TELEMETRY"
    CORRUPT_TELEMETRY = "CORRUPT_TELEMETRY"
    NON_FINITE_COMMAND = "NON_FINITE_COMMAND"
    ENVELOPE_OUT_OF_BOUNDS = "ENVELOPE_OUT_OF_BOUNDS"
    ESTOP_ACTIVE = "ESTOP_ACTIVE"
    WATCHDOG_ACTIVE = "WATCHDOG_ACTIVE"
    LOW_BATTERY = "LOW_BATTERY"
    ATTITUDE_LIMIT_EXCEEDED = "ATTITUDE_LIMIT_EXCEEDED"
    IMU_SHOCK_DETECTED = "IMU_SHOCK_DETECTED"
    IMU_DISCONNECTED = "IMU_DISCONNECTED"
    NOT_ARMED = "NOT_ARMED"
    HEARTBEAT_HOLD = "HEARTBEAT_HOLD"
    OPERATOR_CONFIRMATION_REQUIRED = "OPERATOR_CONFIRMATION_REQUIRED"
    UNKNOWN_COMMAND = "UNKNOWN_COMMAND"


@dataclass(frozen=True)
class SafetyConfig:
    min_servo_deg: float = 15.0
    max_servo_deg: float = 165.0
    safe_servo_deg: int = 0
    min_batt_v: float = 14.0
    max_roll_deg: float = 35.0
    max_pitch_deg: float = 35.0
    max_accel_g: float = 2.20
    max_gyro_dps: float = 250.0
    # Freshness limits. The snapshot as a whole, ATTITUDE (20 Hz) and SCALED_IMU (10 Hz) use
    # max_telemetry_age_s. HEARTBEAT (2 Hz) and SYS_STATUS (5 Hz) are sent less often, so each
    # has its own limit of about 2.5 and 3 periods.
    max_telemetry_age_s: float = 0.500
    max_heartbeat_age_s: float = 1.250
    max_sys_status_age_s: float = 0.600
    # After a link opens, how long the host keeps sending heartbeats before any telemetry
    # has arrived. Past this the host counts as blind (see BenchController).
    startup_telemetry_grace_s: float = 2.000
    require_imu: bool = False


@dataclass(frozen=True)
class SafetyDecision:
    allowed: bool
    code: DecisionCode
    reason: str
    command: str
    sanitized_wire_cmd: str | None = None
    requires_safe_return: bool = False


class SafetyGate:
    """Deterministic fail-closed gate that validates every actuator command before serial TX."""

    def __init__(self, config: SafetyConfig | None = None) -> None:
        self.config = config or SafetyConfig()

    def _check_telemetry_validity(
        self,
        telemetry: TelemetryFrame | None,
        *,
        now_monotonic: float,
        connected: bool,
        command_label: str,
    ) -> SafetyDecision | None:
        if not connected:
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.SERIAL_DISCONNECTED,
                reason="Serial link is disconnected (fail-closed).",
                command=command_label,
            )
        if telemetry is None:
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.NO_TELEMETRY,
                reason="No valid telemetry frame received yet.",
                command=command_label,
            )
        if not all(
            math.isfinite(x)
            for x in (
                telemetry.batt_v,
                telemetry.roll_deg,
                telemetry.pitch_deg,
                telemetry.accel_g,
                telemetry.gyro_dps,
                telemetry.host_rx_monotonic,
            )
        ):
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.CORRUPT_TELEMETRY,
                reason="Non-finite telemetry value detected.",
                command=command_label,
                requires_safe_return=True,
            )
        age_s = now_monotonic - telemetry.host_rx_monotonic
        if not (0.0 <= age_s <= self.config.max_telemetry_age_s):
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.STALE_TELEMETRY,
                reason=(
                    f"Telemetry is stale ({age_s * 1000.0:.0f} ms > "
                    f"{self.config.max_telemetry_age_s * 1000.0:.0f} ms)."
                ),
                command=command_label,
                requires_safe_return=True,
            )
        # A fresh snapshot is not enough: each message a rule reads must itself be fresh.
        # ATTITUDE alone keeps the snapshot young while the E-Stop and battery fields age.
        for source, fields, rx_monotonic, limit_s in (
            ("HEARTBEAT", "armed, E-Stop, watchdog", telemetry.hb_rx_monotonic, self.config.max_heartbeat_age_s),
            ("SYS_STATUS", "battery, IMU health", telemetry.sys_rx_monotonic, self.config.max_sys_status_age_s),
            ("ATTITUDE", "roll, pitch", telemetry.att_rx_monotonic, self.config.max_telemetry_age_s),
            ("SCALED_IMU", "shock, vibration", telemetry.imu_rx_monotonic, self.config.max_telemetry_age_s),
        ):
            source_age_s = now_monotonic - rx_monotonic
            if not (0.0 <= source_age_s <= limit_s):
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.STALE_TELEMETRY,
                    reason=(
                        f"{source} ({fields}) is stale ({source_age_s * 1000.0:.0f} ms > "
                        f"{limit_s * 1000.0:.0f} ms)."
                    ),
                    command=command_label,
                    requires_safe_return=True,
                )
        return None

    def _check_environment_envelope(
        self,
        telemetry: TelemetryFrame,
        *,
        command_label: str,
        imu_seen_healthy: bool,
    ) -> SafetyDecision | None:
        if telemetry.estop:
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.ESTOP_ACTIVE,
                reason="Physical E-Stop is latched on hardware.",
                command=command_label,
                requires_safe_return=True,
            )
        if telemetry.watchdog:
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.WATCHDOG_ACTIVE,
                reason="Hardware watchdog safe state is active; send PING or DISARM first.",
                command=command_label,
                requires_safe_return=True,
            )
        if telemetry.batt_v < self.config.min_batt_v:
            return SafetyDecision(
                allowed=False,
                code=DecisionCode.LOW_BATTERY,
                reason=f"Battery voltage {telemetry.batt_v:.2f} V is below {self.config.min_batt_v:.2f} V cutoff.",
                command=command_label,
                requires_safe_return=True,
            )

        if not telemetry.imu_ok:
            if self.config.require_imu or imu_seen_healthy:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.IMU_DISCONNECTED,
                    reason="LSM6DSOX IMU link lost (imu_ok=0); failing closed.",
                    command=command_label,
                    requires_safe_return=True,
                )
        else:
            if abs(telemetry.roll_deg) > self.config.max_roll_deg or abs(telemetry.pitch_deg) > self.config.max_pitch_deg:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.ATTITUDE_LIMIT_EXCEEDED,
                    reason=(
                        f"Attitude tilt exceeded envelope (roll={telemetry.roll_deg:+.1f} deg, "
                        f"pitch={telemetry.pitch_deg:+.1f} deg; limit +/-{self.config.max_roll_deg:.0f} deg)."
                    ),
                    command=command_label,
                    requires_safe_return=True,
                )
            if telemetry.accel_g > self.config.max_accel_g or telemetry.gyro_dps > self.config.max_gyro_dps:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.IMU_SHOCK_DETECTED,
                    reason=(
                        f"IMU shock/vibration spike (accel={telemetry.accel_g:.2f} g > {self.config.max_accel_g:.2f} g "
                        f"or gyro={telemetry.gyro_dps:.1f} dps > {self.config.max_gyro_dps:.0f} dps)."
                    ),
                    command=command_label,
                    requires_safe_return=True,
                )

        return None

    def evaluate_command(
        self,
        cmd_name: str,
        *,
        value: object = None,
        telemetry: TelemetryFrame | None,
        now_monotonic: float,
        connected: bool,
        imu_seen_healthy: bool = False,
        operator_confirmed: bool = False,
        heartbeat_hold: bool = False,
    ) -> SafetyDecision:
        """Decide one command.

        ``operator_confirmed`` says a person at the bench asked for this command. RESET_ESTOP
        is refused without it, so no caller can clear the E-Stop latch by default.
        ``heartbeat_hold`` says the host is blind and is letting the firmware watchdog trip.
        Only DISARM is sent then, because any other frame would feed the watchdog.
        """
        name = cmd_name.strip().upper()
        command_label = f"{name} {value}" if value is not None else name
        hold_denial = SafetyDecision(
            allowed=False,
            code=DecisionCode.HEARTBEAT_HOLD,
            reason=f"{name} withheld: telemetry is not fresh, so the host sends nothing that feeds the watchdog.",
            command=command_label,
        )

        if name in ("PING", "DIAG", "DISARM", "RESET_ESTOP"):
            if not connected:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.SERIAL_DISCONNECTED,
                    reason="Serial link is disconnected.",
                    command=command_label,
                )
            if name == "DISARM":
                return SafetyDecision(
                    allowed=True,
                    code=DecisionCode.OK,
                    reason="DISARM permitted as safe control command.",
                    command=command_label,
                    sanitized_wire_cmd=name,
                )
            if name == "RESET_ESTOP" and not operator_confirmed:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.OPERATOR_CONFIRMATION_REQUIRED,
                    reason="RESET_ESTOP clears the E-Stop latch and needs operator_confirmed=True from a person at the bench.",
                    command=command_label,
                )
            if heartbeat_hold:
                return hold_denial
            if telemetry is not None:
                link_err = self._check_telemetry_validity(
                    telemetry,
                    now_monotonic=now_monotonic,
                    connected=connected,
                    command_label=command_label,
                )
                if link_err is not None:
                    return link_err
            if name == "RESET_ESTOP":
                return SafetyDecision(
                    allowed=True,
                    code=DecisionCode.OK,
                    reason="RESET_ESTOP permitted: operator confirmation supplied.",
                    command=command_label,
                    sanitized_wire_cmd=name,
                )
            return SafetyDecision(
                allowed=True,
                code=DecisionCode.OK,
                reason=f"{name} permitted as safe control command.",
                command=command_label,
                sanitized_wire_cmd=name,
            )

        if name == "SET_SERVO":
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.NON_FINITE_COMMAND,
                    reason=f"Servo target must be a finite number, got {value!r}.",
                    command=command_label,
                )
            angle_f = float(value)
            if not math.isfinite(angle_f):
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.NON_FINITE_COMMAND,
                    reason=f"Non-finite servo target rejected before serial TX: {value!r}.",
                    command=command_label,
                )
            if angle_f < self.config.min_servo_deg or angle_f > self.config.max_servo_deg:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.ENVELOPE_OUT_OF_BOUNDS,
                    reason=(
                        f"Servo angle {angle_f:.1f} deg outside safe envelope "
                        f"[{self.config.min_servo_deg:.0f}, {self.config.max_servo_deg:.0f}] deg."
                    ),
                    command=command_label,
                )

            link_err = self._check_telemetry_validity(
                telemetry,
                now_monotonic=now_monotonic,
                connected=connected,
                command_label=command_label,
            )
            if link_err is not None:
                return link_err
            assert telemetry is not None

            env_err = self._check_environment_envelope(
                telemetry,
                command_label=command_label,
                imu_seen_healthy=imu_seen_healthy,
            )
            if env_err is not None:
                return env_err

            if not telemetry.armed:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.NOT_ARMED,
                    reason="Bench is disarmed; ARM before commanding servo movement.",
                    command=command_label,
                )
            if heartbeat_hold:
                return hold_denial

            angle_int = round(angle_f)
            return SafetyDecision(
                allowed=True,
                code=DecisionCode.OK,
                reason=f"SET_SERVO {angle_int} deg passed all safety checks.",
                command=command_label,
                sanitized_wire_cmd=f"SET_SERVO {angle_int}",
            )

        if name == "ARM":
            link_err = self._check_telemetry_validity(
                telemetry,
                now_monotonic=now_monotonic,
                connected=connected,
                command_label=command_label,
            )
            if link_err is not None:
                return link_err
            assert telemetry is not None

            env_err = self._check_environment_envelope(
                telemetry,
                command_label=command_label,
                imu_seen_healthy=imu_seen_healthy,
            )
            if env_err is not None:
                return env_err
            if heartbeat_hold:
                return hold_denial

            return SafetyDecision(
                allowed=True,
                code=DecisionCode.OK,
                reason="ARM permitted; telemetry fresh and all limits nominal.",
                command=command_label,
                sanitized_wire_cmd="ARM",
            )

        return SafetyDecision(
            allowed=False,
            code=DecisionCode.UNKNOWN_COMMAND,
            reason=f"Unknown command rejected fail-closed: {name!r}.",
            command=command_label,
        )

    def check_runtime_health(
        self,
        telemetry: TelemetryFrame | None,
        *,
        now_monotonic: float,
        connected: bool,
        imu_seen_healthy: bool = False,
    ) -> SafetyDecision:
        """Check ongoing health during operation to trigger automatic safe return on mid-run faults."""
        link_err = self._check_telemetry_validity(
            telemetry,
            now_monotonic=now_monotonic,
            connected=connected,
            command_label="HEALTH_CHECK",
        )
        if link_err is not None:
            return link_err
        assert telemetry is not None

        env_err = self._check_environment_envelope(
            telemetry,
            command_label="HEALTH_CHECK",
            imu_seen_healthy=imu_seen_healthy,
        )
        if env_err is not None:
            return env_err

        return SafetyDecision(
            allowed=True,
            code=DecisionCode.OK,
            reason="Bench telemetry nominal.",
            command="HEALTH_CHECK",
        )
