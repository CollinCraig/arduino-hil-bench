"""Real pyserial and deterministic VirtualMavlinkBench transports speaking native MAVLink v1."""

from __future__ import annotations

import math
import struct
import time
from abc import ABC, abstractmethod
from collections.abc import Callable

from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from . import firmware_model as fw
from .protocol import (
    CUSTOM_MODE_ESTOP,
    CUSTOM_MODE_NORMAL,
    CUSTOM_MODE_WATCHDOG,
    DEG_TO_RAD,
    new_mavlink_codec,
)

try:
    import serial
    from serial import SerialException
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]

    class SerialException(OSError):  # type: ignore[no-redef]
        """Fallback SerialException when pyserial is not installed."""


class TransportDisconnectedError(SerialException):
    """Raised when the serial transport drops (e.g., USB-C cable yank or port error)."""


class MavlinkTransport(ABC):
    """Byte-stream transport shared by physical UNO R4 WiFi serial and VirtualMavlinkBench."""

    @property
    @abstractmethod
    def port_label(self) -> str:
        """Human-readable port label for HUD and logs."""

    @abstractmethod
    def connect(self) -> None:
        """Open or re-open the transport."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close the transport cleanly."""

    @abstractmethod
    def is_connected(self) -> bool:
        """Return True when the transport link is open."""

    @abstractmethod
    def read_bytes(self, max_bytes: int = 512) -> bytes:
        """Read available raw MAVLink bytes without blocking indefinitely."""

    @abstractmethod
    def write_bytes(self, data: bytes) -> None:
        """Write raw MAVLink frame bytes."""


class SerialMavlinkTransport(MavlinkTransport):
    """Real pyserial MAVLink v1 transport for Arduino UNO R4 WiFi."""

    def __init__(
        self,
        port: str,
        *,
        baudrate: int = 115200,
        read_timeout_s: float = 0.02,
        write_timeout_s: float = 0.25,
        boot_settle_s: float = 0.4,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.read_timeout_s = read_timeout_s
        self.write_timeout_s = write_timeout_s
        self.boot_settle_s = boot_settle_s
        self._ser: object | None = None
        self._connected = False

    @property
    def port_label(self) -> str:
        return f"MAVLink v1 {self.port} @ {self.baudrate}"

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is required for real serial connections.")
        self.disconnect()
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.read_timeout_s,
                write_timeout=self.write_timeout_s,
            )
            if self.boot_settle_s > 0:
                time.sleep(self.boot_settle_s)
            ser.reset_input_buffer()
            self._ser = ser
            self._connected = True
        except (SerialException, OSError) as exc:
            self._ser = None
            self._connected = False
            raise TransportDisconnectedError(f"Failed to open {self.port}: {exc}") from exc

    def disconnect(self) -> None:
        self._connected = False
        if self._ser is not None:
            try:
                self._ser.close()  # type: ignore[attr-defined]
            except Exception:  # noqa: BLE001 - closing a dead port must never raise
                pass
            self._ser = None

    def is_connected(self) -> bool:
        return self._connected and self._ser is not None

    def read_bytes(self, max_bytes: int = 512) -> bytes:
        if not self.is_connected():
            raise TransportDisconnectedError(f"{self.port} is disconnected")
        try:
            waiting = int(getattr(self._ser, "in_waiting", 0) or 0)
            to_read = min(max_bytes, waiting) if waiting > 0 else min(max_bytes, 64)
            chunk: bytes = self._ser.read(to_read)  # type: ignore[attr-defined]
            return chunk
        except (SerialException, OSError) as exc:
            self.disconnect()
            raise TransportDisconnectedError(f"Serial read error on {self.port}: {exc}") from exc

    def write_bytes(self, data: bytes) -> None:
        if not self.is_connected():
            raise TransportDisconnectedError(f"{self.port} is disconnected")
        try:
            self._ser.write(data)  # type: ignore[attr-defined]
            self._ser.flush()  # type: ignore[attr-defined]
        except (SerialException, OSError) as exc:
            self.disconnect()
            raise TransportDisconnectedError(f"Serial write error on {self.port}: {exc}") from exc


class VirtualMavlinkBench(MavlinkTransport):
    """Deterministic in-memory MAVLink v1 Arduino UNO R4 WiFi + LSM6DSOX simulator.

    The inbound side (frame parser, command rules, E-Stop latch, watchdog) mirrors
    firmware/hil_bench/hil_core.h through ``firmware_model``; ``hil_bridge.parity`` checks
    the two against each other. The outbound side packs telemetry with pymavlink.
    """

    TELEMETRY_PERIOD_S = 0.050
    WATCHDOG_TIMEOUT_S = fw.WATCHDOG_TIMEOUT_MS / 1000.0
    SAFE_ANGLE = fw.SAFE_ANGLE

    def __init__(
        self,
        *,
        clock: Callable[[], float] | None = None,
        initial_batt_v: float = 15.60,
        initial_imu_ok: bool = True,
        initial_roll_deg: float = 0.4,
        initial_pitch_deg: float = -0.3,
        initial_accel_g: float = 1.00,
        initial_gyro_dps: float = 0.5,
        boot_ms: int = 0,
    ) -> None:
        self._clock = clock or time.monotonic
        self._boot_t = self._clock()
        self._boot_ms = boot_ms & fw.U32_MASK
        self._last_host_rx_ms = self._boot_ms
        self._last_emit_t = self._boot_t - self.TELEMETRY_PERIOD_S

        self._tx_codec = new_mavlink_codec(src_system=1, src_component=1)
        self._rx_parser = fw.FirmwareRxParser()

        self.batt_v = initial_batt_v
        self.imu_ok = initial_imu_ok
        self.roll_deg = initial_roll_deg if initial_imu_ok else 0.0
        self.pitch_deg = initial_pitch_deg if initial_imu_ok else 0.0
        self.yaw_deg = 0.0
        self.accel_g = initial_accel_g if initial_imu_ok else 0.0
        self.gyro_dps = initial_gyro_dps if initial_imu_ok else 0.0

        self.estop_button_held = False
        self.estop_latched = False
        self.watchdog_tripped = False
        self.armed = False
        self.servo_deg = self.SAFE_ANGLE

        self._cable_attached = True
        self._connected = False
        self._rx_buf = bytearray()
        self._muted_all = False
        self._muted_types: frozenset[str] = frozenset()
        self.tx_history: list[bytes] = []

    @property
    def port_label(self) -> str:
        return "VIRTUAL-MAVLINK-UNO-R4 (SIM)"

    @property
    def rx_frames_ok(self) -> int:
        """CRC-valid HEARTBEAT and COMMAND_LONG frames the simulated firmware has received."""
        return self._rx_parser.frames_ok

    @property
    def rx_crc_errors(self) -> int:
        return self._rx_parser.crc_errors

    def connect(self) -> None:
        if not self._cable_attached:
            raise TransportDisconnectedError("Virtual USB-C cable is unplugged")
        now = self._clock()
        self._connected = True
        self._step_firmware(now)
        self._emit_telemetry_bundle(now)

    def disconnect(self) -> None:
        self._connected = False

    def is_connected(self) -> bool:
        return self._connected and self._cable_attached

    # --- Physical fault injection helpers ---

    def press_estop(self) -> None:
        now = self._clock()
        self.estop_button_held = True
        newly = not self.estop_latched
        self.estop_latched = True
        self.armed = False
        self.servo_deg = self.SAFE_ANGLE
        if self.is_connected():
            if newly:
                self._queue_statustext(mavlink1.MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED: SERVO SAFE 0 DEG")
            self._emit_telemetry_bundle(now)

    def release_estop(self) -> None:
        self.estop_button_held = False

    def set_battery_voltage(self, volts: float) -> None:
        self.batt_v = volts
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    def set_attitude(self, roll_deg: float, pitch_deg: float) -> None:
        self.roll_deg = roll_deg
        self.pitch_deg = pitch_deg
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    def inject_shock(self, *, accel_g: float = 2.85, gyro_dps: float = 310.0) -> None:
        self.accel_g = accel_g
        self.gyro_dps = gyro_dps
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    def clear_shock(self) -> None:
        self.accel_g = 1.00 if self.imu_ok else 0.0
        self.gyro_dps = 0.5 if self.imu_ok else 0.0
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    def set_imu_connected(self, connected: bool) -> None:
        self.imu_ok = connected
        if not connected:
            self.roll_deg = 0.0
            self.pitch_deg = 0.0
            self.accel_g = 0.0
            self.gyro_dps = 0.0
            if self.is_connected():
                self._queue_statustext(mavlink1.MAV_SEVERITY_CRITICAL, "IMU DISCONNECTED: LSM6DSOX I2C LOST")
        else:
            self.accel_g = 1.00
            self.gyro_dps = 0.5
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    def yank_cable(self) -> None:
        self._cable_attached = False
        self._connected = False
        self._rx_buf.clear()

    def plug_cable(self) -> None:
        self._cable_attached = True
        self._step_firmware(self._clock())

    def inject_corrupt_bytes(self, raw: bytes) -> None:
        self._rx_buf.extend(raw)

    def mute_outbound(self, *msg_types: str) -> None:
        """Drop device-to-host messages while host-to-device bytes still arrive.

        With no argument every message is dropped: the receive line has failed and the host
        is blind. With names (``"HEARTBEAT"``, ``"SYS_STATUS"``, ...) only those are dropped.
        """
        if msg_types:
            self._muted_types = frozenset(msg_types)
            self._muted_all = False
        else:
            self._muted_types = frozenset()
            self._muted_all = True

    def unmute_outbound(self) -> None:
        self._muted_all = False
        self._muted_types = frozenset()

    def emit_telemetry_now(self) -> None:
        """Queue one full telemetry bundle for the current state."""
        if self.is_connected():
            self._emit_telemetry_bundle(self._clock())

    # --- Internal MAVLink v1 emitters ---

    def _queue_msg(self, msg: object) -> None:
        if self._muted_all or msg.get_type() in self._muted_types:  # type: ignore[attr-defined]
            return
        self._rx_buf.extend(msg.pack(self._tx_codec))  # type: ignore[attr-defined]

    def _queue_statustext(self, severity: int, text: str) -> None:
        encoded = text.encode("ascii", errors="replace")[:50]
        self._queue_msg(mavlink1.MAVLink_statustext_message(severity=severity, text=encoded))

    def _queue_ack(self, command: int, result: int) -> None:
        self._queue_msg(mavlink1.MAVLink_command_ack_message(command=command, result=result))

    def _now_ms(self, now: float) -> int:
        """Firmware millis(): whole milliseconds since boot, wrapping at 2**32 like the MCU."""
        return (self._boot_ms + round((now - self._boot_t) * 1000.0)) & fw.U32_MASK

    def _enforce_estop(self) -> None:
        if self.estop_button_held:
            self.estop_latched = True
            self.armed = False
            self.servo_deg = self.SAFE_ANGLE

    def _step_firmware(self, now: float) -> None:
        self._enforce_estop()

        elapsed_ms = (self._now_ms(now) - self._last_host_rx_ms) & fw.U32_MASK
        if not self.watchdog_tripped and elapsed_ms >= fw.WATCHDOG_TIMEOUT_MS:
            self.watchdog_tripped = True
            self.armed = False
            self.servo_deg = self.SAFE_ANGLE
            if self.is_connected():
                self._queue_statustext(mavlink1.MAV_SEVERITY_CRITICAL, "WATCHDOG SAFE: HOST TIMEOUT 1500MS")

    def _emit_telemetry_bundle(self, now: float) -> None:
        self._step_firmware(now)
        boot_ms = self._now_ms(now)
        boot_us = (boot_ms * 1000) & fw.U32_MASK

        custom_mode = CUSTOM_MODE_NORMAL
        sys_status = mavlink1.MAV_STATE_ACTIVE if self.armed else mavlink1.MAV_STATE_STANDBY
        if self.estop_latched:
            custom_mode = CUSTOM_MODE_ESTOP
            sys_status = mavlink1.MAV_STATE_EMERGENCY
        elif self.watchdog_tripped:
            custom_mode = CUSTOM_MODE_WATCHDOG
            sys_status = mavlink1.MAV_STATE_CRITICAL

        base_mode = 0x81 if self.armed else 0x01
        self._queue_msg(
            mavlink1.MAVLink_heartbeat_message(
                type=mavlink1.MAV_TYPE_QUADROTOR,
                autopilot=mavlink1.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode=base_mode,
                custom_mode=custom_mode,
                system_status=sys_status,
                mavlink_version=3,
            )
        )

        mv = max(0, min(65535, round(self.batt_v * 1000.0)))
        health = (0x03 if self.imu_ok else 0) | (0x02000000 if (not self.estop_latched and not self.watchdog_tripped) else 0)
        self._queue_msg(
            mavlink1.MAVLink_sys_status_message(
                onboard_control_sensors_present=0x02000003,
                onboard_control_sensors_enabled=0x02000003,
                onboard_control_sensors_health=health,
                load=150,
                voltage_battery=mv,
                current_battery=-1,
                battery_remaining=fw.battery_remaining_pct(mv),
                drop_rate_comm=0,
                errors_comm=0,
                errors_count1=0,
                errors_count2=0,
                errors_count3=0,
                errors_count4=0,
            )
        )

        self._queue_msg(
            mavlink1.MAVLink_attitude_message(
                time_boot_ms=boot_ms,
                roll=(self.roll_deg if self.imu_ok else 0.0) * DEG_TO_RAD,
                pitch=(self.pitch_deg if self.imu_ok else 0.0) * DEG_TO_RAD,
                yaw=(self.yaw_deg if self.imu_ok else 0.0) * DEG_TO_RAD,
                rollspeed=0.0,
                pitchspeed=0.0,
                yawspeed=0.0,
            )
        )

        zacc_mg = round((self.accel_g if self.imu_ok else 0.0) * 1000.0)
        xgyro_mrads = round((self.gyro_dps if self.imu_ok else 0.0) * DEG_TO_RAD * 1000.0)
        self._queue_msg(
            mavlink1.MAVLink_scaled_imu_message(
                time_boot_ms=boot_ms,
                xacc=0,
                yacc=0,
                zacc=max(-32768, min(32767, zacc_mg)),
                xgyro=max(-32768, min(32767, xgyro_mrads)),
                ygyro=0,
                zgyro=0,
                xmag=0,
                ymag=0,
                zmag=0,
            )
        )

        self._queue_msg(
            mavlink1.MAVLink_servo_output_raw_message(
                time_usec=boot_us,
                port=0,
                servo1_raw=fw.angle_to_pwm_us(self.servo_deg),
                servo2_raw=0,
                servo3_raw=0,
                servo4_raw=0,
                servo5_raw=0,
                servo6_raw=0,
                servo7_raw=0,
                servo8_raw=0,
            )
        )
        self._last_emit_t = now

    def read_bytes(self, max_bytes: int = 512) -> bytes:
        if not self.is_connected():
            raise TransportDisconnectedError("Virtual USB-C link is disconnected")
        now = self._clock()
        self._step_firmware(now)
        if now - self._last_emit_t >= self.TELEMETRY_PERIOD_S:
            self._emit_telemetry_bundle(now)
        if not self._rx_buf:
            return b""
        out = bytes(self._rx_buf[:max_bytes])
        del self._rx_buf[:max_bytes]
        return out

    def write_bytes(self, data: bytes) -> None:
        if not self.is_connected():
            raise TransportDisconnectedError("Virtual USB-C link is disconnected")
        now = self._clock()
        self._step_firmware(now)
        self.tx_history.append(bytes(data))

        for b in data:
            frame = self._rx_parser.feed_byte(b)
            if frame is None:
                continue
            self._handle_frame(frame[0], frame[1], now)
            self._enforce_estop()

    def _handle_frame(self, msgid: int, payload: bytes, now: float) -> None:
        """hil_core_handle_frame(): only a well-formed HEARTBEAT or COMMAND_LONG feeds the watchdog."""
        if msgid == fw.MSG_ID_HEARTBEAT and len(payload) == fw.HEARTBEAT_LEN:
            self._last_host_rx_ms = self._now_ms(now)
            if self.watchdog_tripped:
                self.watchdog_tripped = False
                self._emit_telemetry_bundle(now)
            return

        if msgid == fw.MSG_ID_COMMAND_LONG and len(payload) == fw.COMMAND_LONG_LEN:
            self._last_host_rx_ms = self._now_ms(now)
            p1, p2 = struct.unpack_from("<ff", payload, 0)
            (cmd,) = struct.unpack_from("<H", payload, 28)
            self._handle_command(cmd, p1, p2, now)

    def _handle_command(self, cmd: int, p1: float, p2: float, now: float) -> None:
        """hil_core_handle_command(): param1 must be exactly 0 or 1 where it selects an action."""
        if cmd == fw.MAV_CMD_COMPONENT_ARM_DISARM:
            self._enforce_estop()
            if not (p1 == 0.0 or p1 == 1.0):  # also true for NaN and infinity
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                return
            if p1 == 0.0:
                self.watchdog_tripped = False
                self.armed = False
                self.servo_deg = self.SAFE_ANGLE
                self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
                self._emit_telemetry_bundle(now)
                return
            if self.estop_latched:
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                self._queue_statustext(mavlink1.MAV_SEVERITY_WARNING, "ARM DENIED: ESTOP LATCHED")
                return
            if self.watchdog_tripped:
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                self._queue_statustext(mavlink1.MAV_SEVERITY_WARNING, "ARM DENIED: WATCHDOG SAFE")
                return
            self.armed = True
            self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
            self._emit_telemetry_bundle(now)
            return

        if cmd == fw.MAV_CMD_DO_SET_SERVO:
            self._enforce_estop()
            if self.estop_latched or self.watchdog_tripped:
                self.servo_deg = self.SAFE_ANGLE
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                return
            if not self.armed:
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                return
            if not (math.isfinite(p1) and math.isfinite(p2)) or p1 != 1.0:
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                return
            self.servo_deg = fw.pwm_us_to_angle(p2)
            self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
            self._emit_telemetry_bundle(now)
            return

        if cmd == fw.MAV_CMD_DO_FLIGHTTERMINATION:
            if not (p1 == 0.0 or p1 == 1.0):  # also true for NaN and infinity
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                return
            if p1 == 1.0:
                self.estop_latched = True
                self.armed = False
                self.servo_deg = self.SAFE_ANGLE
                self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
                self._queue_statustext(mavlink1.MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED BY COMMAND")
                self._emit_telemetry_bundle(now)
                return
            if self.estop_button_held:
                self.estop_latched = True
                self.armed = False
                self.servo_deg = self.SAFE_ANGLE
                self._queue_ack(cmd, mavlink1.MAV_RESULT_DENIED)
                self._queue_statustext(mavlink1.MAV_SEVERITY_WARNING, "ESTOP RESET BLOCKED: BUTTON HELD")
                self._emit_telemetry_bundle(now)
                return
            self.estop_latched = False
            self.watchdog_tripped = False
            self.armed = False
            self.servo_deg = self.SAFE_ANGLE
            self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
            self._queue_statustext(mavlink1.MAV_SEVERITY_INFO, "ESTOP CLEARED")
            self._emit_telemetry_bundle(now)
            return

        if cmd == fw.MAV_CMD_REQUEST_MESSAGE:
            bus = "Wire" if self.imu_ok else "NONE"
            addr = "0x6A" if self.imu_ok else "0x00"
            raw_a0 = max(0, min(1023, round((self.batt_v - 12.80) / 4.00 * 1023.0)))
            d2 = "LOW" if self.estop_button_held else "HIGH"
            self._queue_ack(cmd, mavlink1.MAV_RESULT_ACCEPTED)
            self._queue_statustext(mavlink1.MAV_SEVERITY_INFO, f"DIAG bus={bus} addr={addr} a0={raw_a0} d2={d2}")
            return

        self._queue_ack(cmd, mavlink1.MAV_RESULT_UNSUPPORTED)


# Compatibility aliases
ArduinoTransport = MavlinkTransport
SerialArduinoTransport = SerialMavlinkTransport
VirtualArduinoTransport = VirtualMavlinkBench
