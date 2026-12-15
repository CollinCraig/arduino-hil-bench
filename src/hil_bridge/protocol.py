"""Native MAVLink v1 encoding, decoding, and telemetry assembly using pymavlink."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from pymavlink.dialects.v10 import ardupilotmega as mavlink1

RAD_TO_DEG = 180.0 / math.pi
DEG_TO_RAD = math.pi / 180.0

CUSTOM_MODE_NORMAL = 0
CUSTOM_MODE_WATCHDOG = 98
CUSTOM_MODE_ESTOP = 99

MAV_RESULT_NAMES: dict[int, str] = {
    mavlink1.MAV_RESULT_ACCEPTED: "ACCEPTED",
    mavlink1.MAV_RESULT_TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED",
    mavlink1.MAV_RESULT_DENIED: "DENIED",
    mavlink1.MAV_RESULT_UNSUPPORTED: "UNSUPPORTED",
    mavlink1.MAV_RESULT_FAILED: "FAILED",
}


class ProtocolError(ValueError):
    """Raised when a MAVLink frame is corrupt or contains invalid data."""


@dataclass(frozen=True)
class TelemetryFrame:
    t_ms: int
    batt_v: float
    imu_ok: bool
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    accel_g: float
    gyro_dps: float
    estop: bool
    watchdog: bool
    servo_deg: int
    servo_pwm_us: int
    armed: bool
    seq: int
    host_rx_monotonic: float
    # Host receive time of the message each group of fields came from. A frame built without
    # them reads as infinitely old, so the safety gate fails closed.
    hb_rx_monotonic: float = -math.inf    # HEARTBEAT: armed, estop, watchdog
    sys_rx_monotonic: float = -math.inf   # SYS_STATUS: batt_v, imu_ok
    att_rx_monotonic: float = -math.inf   # ATTITUDE: roll, pitch, yaw
    imu_rx_monotonic: float = -math.inf   # SCALED_IMU: accel_g, gyro_dps

    def to_audit_dict(self) -> dict[str, object]:
        return {
            "t_ms": self.t_ms,
            "batt_v": round(self.batt_v, 3),
            "imu_ok": self.imu_ok,
            "roll_deg": round(self.roll_deg, 2),
            "pitch_deg": round(self.pitch_deg, 2),
            "yaw_deg": round(self.yaw_deg, 2),
            "accel_g": round(self.accel_g, 3),
            "gyro_dps": round(self.gyro_dps, 2),
            "estop": self.estop,
            "watchdog": self.watchdog,
            "servo_deg": self.servo_deg,
            "servo_pwm_us": self.servo_pwm_us,
            "armed": self.armed,
            "seq": self.seq,
        }


@dataclass(frozen=True)
class AckFrame:
    command: int
    result: int
    result_name: str
    host_rx_monotonic: float


@dataclass(frozen=True)
class StatusTextFrame:
    severity: int
    text: str
    host_rx_monotonic: float


def angle_to_pwm_us(deg: float) -> int:
    clamped = max(0.0, min(180.0, float(deg)))
    return 1000 + round((clamped * 1000.0) / 180.0)


def pwm_us_to_angle(pwm_us: int) -> int:
    clamped = max(1000, min(2000, int(pwm_us)))
    return round(((clamped - 1000) * 180.0) / 1000.0)


def new_mavlink_codec(*, src_system: int = 255, src_component: int = 190) -> mavlink1.MAVLink:
    """Create a stateful MAVLink v1 codec (default GCS sysid=255, compid=190)."""
    return mavlink1.MAVLink(None, srcSystem=src_system, srcComponent=src_component)


def encode_gcs_heartbeat(codec: mavlink1.MAVLink) -> bytes:
    msg = mavlink1.MAVLink_heartbeat_message(
        type=mavlink1.MAV_TYPE_GCS,
        autopilot=mavlink1.MAV_AUTOPILOT_INVALID,
        base_mode=0,
        custom_mode=0,
        system_status=mavlink1.MAV_STATE_ACTIVE,
        mavlink_version=3,
    )
    return bytes(msg.pack(codec))


def encode_command_long(
    codec: mavlink1.MAVLink,
    command: int,
    *,
    param1: float = 0.0,
    param2: float = 0.0,
    param3: float = 0.0,
    param4: float = 0.0,
    param5: float = 0.0,
    param6: float = 0.0,
    param7: float = 0.0,
    target_system: int = 1,
    target_component: int = 1,
    confirmation: int = 0,
) -> bytes:
    """Pack a COMMAND_LONG. A NaN or infinite parameter is refused here, before any byte exists."""
    params = (param1, param2, param3, param4, param5, param6, param7)
    for index, value in enumerate(params, start=1):
        if not math.isfinite(float(value)):
            raise ProtocolError(f"COMMAND_LONG param{index} must be finite, got {value!r}")
    msg = mavlink1.MAVLink_command_long_message(
        target_system=target_system,
        target_component=target_component,
        command=command,
        confirmation=confirmation,
        param1=float(param1),
        param2=float(param2),
        param3=float(param3),
        param4=float(param4),
        param5=float(param5),
        param6=float(param6),
        param7=float(param7),
    )
    return bytes(msg.pack(codec))


class MavlinkTelemetryAssembler:
    """Incremental MAVLink v1 stream parser producing typed TelemetryFrame snapshots.

    A snapshot is issued once HEARTBEAT, SYS_STATUS, ATTITUDE and SCALED_IMU have each been
    received on this link, and it carries the receive time of each source so the safety gate
    can require every field it reads to be fresh.
    """

    def __init__(self) -> None:
        self.bad_frame_count: int = 0
        self.msg_counts: dict[str, int] = {}
        self._seq: int = 0
        self.reset_link()

    def reset_link(self) -> None:
        """Forget parser state and per-source freshness. Call when the link is (re)opened."""
        self._parser = mavlink1.MAVLink(None)
        self._parser.robust_parsing = True

        self._hb_rx: float = -math.inf
        self._sys_rx: float = -math.inf
        self._att_rx: float = -math.inf
        self._imu_rx: float = -math.inf

        self._t_ms: int = 0
        self._batt_v: float = 0.0
        self._imu_ok: bool = False
        self._roll_deg: float = 0.0
        self._pitch_deg: float = 0.0
        self._yaw_deg: float = 0.0
        self._accel_g: float = 0.0
        self._gyro_dps: float = 0.0
        self._estop: bool = False
        self._watchdog: bool = False
        self._servo_pwm_us: int = 1000
        self._servo_deg: int = 0
        self._armed: bool = False

    def feed(
        self,
        data: bytes,
        *,
        now_monotonic: float | None = None,
    ) -> tuple[TelemetryFrame | None, list[AckFrame], list[StatusTextFrame], list[str]]:
        """Parse incoming MAVLink v1 bytes. Returns (latest_telemetry, acks, statustexts, errors)."""
        if now_monotonic is None:
            now_monotonic = time.monotonic()

        acks: list[AckFrame] = []
        statuses: list[StatusTextFrame] = []
        errors: list[str] = []
        updated_telemetry = False

        for b in data:
            try:
                msg = self._parser.parse_char(bytes((b,)))
            except Exception as exc:  # noqa: BLE001 - any parser failure is one rejected frame
                self.bad_frame_count += 1
                errors.append(f"MAVLink parse error: {exc}")
                continue

            if msg is None:
                continue

            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                self.bad_frame_count += 1
                reason = getattr(msg, "reason", "corrupt MAVLink frame")
                errors.append(str(reason))
                continue

            self.msg_counts[mtype] = self.msg_counts.get(mtype, 0) + 1

            if mtype == "HEARTBEAT":
                self._hb_rx = now_monotonic
                self._armed = bool(msg.base_mode & mavlink1.MAV_MODE_FLAG_SAFETY_ARMED)
                self._estop = (msg.custom_mode == CUSTOM_MODE_ESTOP) or (
                    msg.system_status == mavlink1.MAV_STATE_EMERGENCY
                )
                self._watchdog = (msg.custom_mode == CUSTOM_MODE_WATCHDOG) or (
                    msg.system_status == mavlink1.MAV_STATE_CRITICAL
                )
                updated_telemetry = True

            elif mtype == "SYS_STATUS":
                self._sys_rx = now_monotonic
                self._batt_v = float(msg.voltage_battery) / 1000.0
                self._imu_ok = (int(msg.onboard_control_sensors_health) & 0x03) == 0x03
                updated_telemetry = True

            elif mtype == "ATTITUDE":
                vals = (msg.roll, msg.pitch, msg.yaw, msg.rollspeed, msg.pitchspeed, msg.yawspeed)
                if not all(math.isfinite(float(v)) for v in vals):
                    self.bad_frame_count += 1
                    errors.append("non-finite ATTITUDE field rejected")
                    continue
                self._att_rx = now_monotonic
                self._t_ms = int(msg.time_boot_ms)
                self._roll_deg = float(msg.roll) * RAD_TO_DEG
                self._pitch_deg = float(msg.pitch) * RAD_TO_DEG
                self._yaw_deg = float(msg.yaw) * RAD_TO_DEG
                updated_telemetry = True

            elif mtype == "SCALED_IMU":
                ax = float(msg.xacc) / 1000.0
                ay = float(msg.yacc) / 1000.0
                az = float(msg.zacc) / 1000.0
                gx = float(msg.xgyro) / 1000.0
                gy = float(msg.ygyro) / 1000.0
                gz = float(msg.zgyro) / 1000.0
                self._accel_g = math.sqrt(ax * ax + ay * ay + az * az)
                self._gyro_dps = math.sqrt(gx * gx + gy * gy + gz * gz) * RAD_TO_DEG
                self._imu_rx = now_monotonic
                updated_telemetry = True

            elif mtype == "SERVO_OUTPUT_RAW":
                pwm = int(msg.servo1_raw)
                if 800 <= pwm <= 2200:
                    self._servo_pwm_us = pwm
                    self._servo_deg = pwm_us_to_angle(pwm)
                    updated_telemetry = True

            elif mtype == "COMMAND_ACK":
                res = int(msg.result)
                acks.append(
                    AckFrame(
                        command=int(msg.command),
                        result=res,
                        result_name=MAV_RESULT_NAMES.get(res, f"RESULT_{res}"),
                        host_rx_monotonic=now_monotonic,
                    )
                )

            elif mtype == "STATUSTEXT":
                raw_text = msg.text
                if isinstance(raw_text, bytes):
                    txt = raw_text.decode("ascii", errors="replace").rstrip("\x00").strip()
                else:
                    txt = str(raw_text).rstrip("\x00").strip()
                statuses.append(
                    StatusTextFrame(
                        severity=int(msg.severity),
                        text=txt,
                        host_rx_monotonic=now_monotonic,
                    )
                )

        all_sources_seen = min(self._hb_rx, self._sys_rx, self._att_rx, self._imu_rx) > -math.inf
        if updated_telemetry and all_sources_seen:
            self._seq += 1
            snapshot = TelemetryFrame(
                t_ms=self._t_ms,
                batt_v=self._batt_v,
                imu_ok=self._imu_ok,
                roll_deg=self._roll_deg,
                pitch_deg=self._pitch_deg,
                yaw_deg=self._yaw_deg,
                accel_g=self._accel_g,
                gyro_dps=self._gyro_dps,
                estop=self._estop,
                watchdog=self._watchdog,
                servo_deg=self._servo_deg,
                servo_pwm_us=self._servo_pwm_us,
                armed=self._armed,
                seq=self._seq,
                host_rx_monotonic=now_monotonic,
                hb_rx_monotonic=self._hb_rx,
                sys_rx_monotonic=self._sys_rx,
                att_rx_monotonic=self._att_rx,
                imu_rx_monotonic=self._imu_rx,
            )
            return snapshot, acks, statuses, errors

        return None, acks, statuses, errors
