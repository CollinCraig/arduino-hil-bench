"""High-level MAVLink v1 HIL bench controller coordinating transport, safety gate, and audit log."""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from collections.abc import Callable

from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from .audit import AuditLogger
from .protocol import (
    AckFrame,
    MavlinkTelemetryAssembler,
    StatusTextFrame,
    TelemetryFrame,
    angle_to_pwm_us,
    encode_command_long,
    encode_gcs_heartbeat,
    new_mavlink_codec,
)
from .safety_gate import DecisionCode, SafetyConfig, SafetyDecision, SafetyGate
from .transport import MavlinkTransport, TransportDisconnectedError

_AUTO_SAFE_RETURN_CODES = (
    DecisionCode.LOW_BATTERY,
    DecisionCode.ATTITUDE_LIMIT_EXCEEDED,
    DecisionCode.IMU_SHOCK_DETECTED,
    DecisionCode.IMU_DISCONNECTED,
)
# The host cannot see the bench: what it last knew (armed or not) may be out of date.
_LINK_BLIND_CODES = (
    DecisionCode.STALE_TELEMETRY,
    DecisionCode.CORRUPT_TELEMETRY,
)


@dataclass(frozen=True)
class EventRecord:
    ts_monotonic: float
    decision: str
    code: str
    command: str
    reason: str


class BenchController:
    """Orchestrates native MAVLink v1 I/O, fail-closed gating, heartbeats, reconnects, and audit logging.

    Heartbeat hold: the firmware disarms on its own after 1500 ms without a host frame. When
    telemetry goes stale or corrupt, or never arrives after the link opens, the host cannot
    see the bench, so it sends one DISARM, records it, and then sends no heartbeat at all.
    If the DISARM was lost too, the firmware watchdog trips. Heartbeats resume once fresh
    HEARTBEAT, SYS_STATUS, ATTITUDE and SCALED_IMU have all been received again.
    """

    def __init__(
        self,
        transport: MavlinkTransport,
        *,
        config: SafetyConfig | None = None,
        audit_logger: AuditLogger | None = None,
        clock: Callable[[], float] | None = None,
        heartbeat_interval_s: float = 0.250,
    ) -> None:
        self.transport = transport
        self.gate = SafetyGate(config)
        self.audit = audit_logger
        self._clock = clock or time.monotonic
        self.heartbeat_interval_s = heartbeat_interval_s

        self._tx_codec = new_mavlink_codec(src_system=255, src_component=190)
        self.assembler = MavlinkTelemetryAssembler()

        self.latest_telemetry: TelemetryFrame | None = None
        self.last_ack: AckFrame | None = None
        self.last_statustext: StatusTextFrame | None = None
        self.recent_statustexts: deque[StatusTextFrame] = deque(maxlen=8)
        self.imu_seen_healthy: bool = False
        self.reconnect_attempts: int = 0
        self.last_heartbeat_t: float = 0.0
        self.recent_events: deque[EventRecord] = deque(maxlen=12)

        self._last_fault_code: DecisionCode | None = None
        self._heartbeat_hold: bool = False
        self._link_up_t: float = self._clock()

    @property
    def bad_frame_count(self) -> int:
        return self.assembler.bad_frame_count

    @property
    def heartbeat_hold(self) -> bool:
        """True while host heartbeats are withheld because the host cannot see the bench."""
        return self._heartbeat_hold

    def _telemetry_snapshot(self) -> dict[str, object] | None:
        if self.latest_telemetry is None:
            return None
        return self.latest_telemetry.to_audit_dict()

    def _record_event(
        self,
        *,
        event_type: str,
        decision: str,
        code: str,
        command: str,
        reason: str,
    ) -> None:
        self.recent_events.append(
            EventRecord(
                ts_monotonic=self._clock(),
                decision=decision,
                code=code,
                command=command,
                reason=reason,
            )
        )
        if self.audit is not None:
            self.audit.append(
                event_type=event_type,
                command=command,
                decision=decision,
                code=code,
                reason=reason,
                telemetry=self._telemetry_snapshot(),
            )

    def _encode_wire_command(self, sanitized_wire_cmd: str) -> bytes:
        parts = sanitized_wire_cmd.split()
        name = parts[0].upper()
        if name == "PING":
            return encode_gcs_heartbeat(self._tx_codec)
        if name == "ARM":
            return encode_command_long(
                self._tx_codec,
                mavlink1.MAV_CMD_COMPONENT_ARM_DISARM,
                param1=1.0,
            )
        if name == "DISARM":
            return encode_command_long(
                self._tx_codec,
                mavlink1.MAV_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,
            )
        if name == "SET_SERVO":
            deg = float(parts[1])
            pwm_us = angle_to_pwm_us(deg)
            return encode_command_long(
                self._tx_codec,
                mavlink1.MAV_CMD_DO_SET_SERVO,
                param1=1.0,
                param2=float(pwm_us),
            )
        if name == "RESET_ESTOP":
            return encode_command_long(
                self._tx_codec,
                mavlink1.MAV_CMD_DO_FLIGHTTERMINATION,
                param1=0.0,
            )
        if name == "DIAG":
            return encode_command_long(
                self._tx_codec,
                mavlink1.MAV_CMD_REQUEST_MESSAGE,
                param1=float(mavlink1.MAVLINK_MSG_ID_STATUSTEXT),
            )
        raise ValueError(f"Unsupported MAVLink command mapping: {sanitized_wire_cmd!r}")

    def connect(self) -> bool:
        """Connect to the MAVLink v1 transport and send a GCS HEARTBEAT."""
        try:
            self.transport.connect()
        except TransportDisconnectedError as exc:
            self._record_event(
                event_type="LINK",
                decision="FAULT",
                code=DecisionCode.SERIAL_DISCONNECTED.value,
                command="CONNECT",
                reason=str(exc),
            )
            return False

        # A new link session: nothing received before it says anything about the bench now.
        self._last_fault_code = None
        self._heartbeat_hold = False
        self._link_up_t = self._clock()
        self.latest_telemetry = None
        self.assembler.reset_link()
        self._record_event(
            event_type="LINK",
            decision="STATE",
            code=DecisionCode.OK.value,
            command="CONNECT",
            reason=f"Connected to {self.transport.port_label}.",
        )
        self.send_heartbeat(force=True)
        self.poll_once()
        return True

    def attempt_reconnect(self) -> bool:
        """Attempt clean recovery after a USB-C cable yank or serial error."""
        self.reconnect_attempts += 1
        ok = self.connect()
        if ok:
            self._record_event(
                event_type="LINK",
                decision="STATE",
                code=DecisionCode.OK.value,
                command="RECONNECT",
                reason=f"Recovered MAVLink v1 link on attempt {self.reconnect_attempts}; watchdog cleared.",
            )
        return ok

    def disconnect(self) -> None:
        self.transport.disconnect()

    def _handle_disconnect(self, command: str, exc: Exception) -> None:
        self.transport.disconnect()
        if self._last_fault_code != DecisionCode.SERIAL_DISCONNECTED:
            self._last_fault_code = DecisionCode.SERIAL_DISCONNECTED
            self._record_event(
                event_type="FAULT",
                decision="FAULT",
                code=DecisionCode.SERIAL_DISCONNECTED.value,
                command=command,
                reason=f"Serial link lost (fail-closed): {exc}",
            )

    def poll_once(self, *, max_reads: int = 8) -> int:
        """Drain pending MAVLink v1 bytes, update telemetry, and enforce runtime safety cutoffs."""
        if not self.transport.is_connected():
            return 0

        bytes_total = 0
        for _ in range(max_reads):
            try:
                chunk = self.transport.read_bytes(512)
            except TransportDisconnectedError as exc:
                self._handle_disconnect("POLL", exc)
                break

            if not chunk:
                break

            bytes_total += len(chunk)
            now = self._clock()
            snapshot, acks, statuses, errors = self.assembler.feed(chunk, now_monotonic=now)

            if snapshot is not None:
                self.latest_telemetry = snapshot
                if snapshot.imu_ok:
                    self.imu_seen_healthy = True

            for err in errors:
                self._record_event(
                    event_type="PROTOCOL",
                    decision="FAULT",
                    code="BAD_FRAME",
                    command="MAVLINK_RX",
                    reason=f"Rejected corrupt MAVLink v1 bytes: {err}",
                )

            for ack in acks:
                self.last_ack = ack
                if ack.result != mavlink1.MAV_RESULT_ACCEPTED:
                    self._record_event(
                        event_type="FIRMWARE",
                        decision="DENY",
                        code=ack.result_name,
                        command=f"MAV_CMD_{ack.command}",
                        reason=f"Hardware MAVLink COMMAND_ACK rejected cmd {ack.command}: {ack.result_name}",
                    )

            for st in statuses:
                self.last_statustext = st
                self.recent_statustexts.append(st)
                self._record_event(
                    event_type="STATUSTEXT",
                    decision="STATE",
                    code=f"SEV_{st.severity}",
                    command="STATUSTEXT",
                    reason=st.text,
                )

        self.enforce_runtime_health()
        return bytes_total

    def _blind_decision(self, health: SafetyDecision, now: float) -> SafetyDecision | None:
        """The reason the host counts as blind, or None when it can see the bench."""
        if health.code in _LINK_BLIND_CODES:
            return health
        if health.code == DecisionCode.NO_TELEMETRY:
            waited_s = now - self._link_up_t
            if waited_s > self.gate.config.startup_telemetry_grace_s:
                return SafetyDecision(
                    allowed=False,
                    code=DecisionCode.NO_TELEMETRY,
                    reason=f"No telemetry {waited_s * 1000.0:.0f} ms after the link opened.",
                    command=health.command,
                    requires_safe_return=True,
                )
        return None

    def _enter_heartbeat_hold(self, cause: SafetyDecision) -> None:
        """Host is blind: send DISARM once, then stop feeding the firmware watchdog."""
        if self._heartbeat_hold or not self.transport.is_connected():
            return
        self._heartbeat_hold = True
        self._send_safe_return(cause.code.value, cause.reason)
        self._record_event(
            event_type="LINK",
            decision="FAULT",
            code=cause.code.value,
            command="HEARTBEAT_HOLD",
            reason=f"Host heartbeats withheld so the firmware watchdog trips: {cause.reason}",
        )

    def _release_heartbeat_hold(self) -> None:
        if not self._heartbeat_hold:
            return
        self._heartbeat_hold = False
        self._record_event(
            event_type="LINK",
            decision="STATE",
            code=DecisionCode.OK.value,
            command="HEARTBEAT_RESUME",
            reason="Fresh HEARTBEAT, SYS_STATUS, ATTITUDE and SCALED_IMU received; host heartbeats resume.",
        )

    def _check_health(self, now: float) -> SafetyDecision:
        return self.gate.check_runtime_health(
            self.latest_telemetry,
            now_monotonic=now,
            connected=self.transport.is_connected(),
            imu_seen_healthy=self.imu_seen_healthy,
        )

    def enforce_runtime_health(self) -> SafetyDecision:
        """Trigger automatic MAVLink DISARM safe return if battery, IMU tilt/shock/drop, or E-Stop trips.

        Stale or corrupt telemetry starts the heartbeat hold described on the class.
        """
        now = self._clock()
        health = self._check_health(now)
        if health.allowed:
            self._last_fault_code = None
            self._release_heartbeat_hold()
            return health

        blind = self._blind_decision(health, now)
        if blind is not None:
            health = blind
        if health.code != self._last_fault_code:
            self._last_fault_code = health.code
            self._record_event(
                event_type="FAULT",
                decision="FAULT",
                code=health.code.value,
                command="HEALTH_CHECK",
                reason=health.reason,
            )

        if blind is not None:
            self._enter_heartbeat_hold(blind)
            return health
        if health.code not in (DecisionCode.NO_TELEMETRY, DecisionCode.SERIAL_DISCONNECTED):
            # Telemetry is fresh again, even if it reports a fault: the host can see the bench.
            self._release_heartbeat_hold()

        if (
            health.requires_safe_return
            and self.transport.is_connected()
            and self.latest_telemetry is not None
            and self.latest_telemetry.armed
            and health.code in _AUTO_SAFE_RETURN_CODES
        ):
            self._send_safe_return(health.code.value, health.reason)

        return health

    def _send_safe_return(self, fault_code: str, fault_reason: str) -> None:
        packet = self._encode_wire_command("DISARM")
        try:
            self.transport.write_bytes(packet)
        except TransportDisconnectedError as exc:
            self._handle_disconnect("AUTO_DISARM", exc)
            return
        self._record_event(
            event_type="SAFE_RETURN",
            decision="STATE",
            code=fault_code,
            command="DISARM",
            reason=f"Auto MAVLink DISARM (0 deg / 1000 us) triggered: {fault_reason}",
        )
        try:
            chunk = self.transport.read_bytes(512)
            if chunk:
                snap, acks, statuses, _ = self.assembler.feed(chunk, now_monotonic=self._clock())
                if snap is not None:
                    self.latest_telemetry = snap
                if acks:
                    self.last_ack = acks[-1]
                for st in statuses:
                    self.last_statustext = st
                    self.recent_statustexts.append(st)
        except TransportDisconnectedError:
            pass

    def send_heartbeat(self, *, force: bool = False) -> bool:
        """Send periodic MAVLink v1 GCS HEARTBEAT to satisfy the 1500 ms hardware watchdog.

        ``force`` skips the interval check only. No heartbeat is sent while the host is
        blind (heartbeat hold), so the firmware watchdog can trip.
        """
        if not self.transport.is_connected():
            return False
        now = self._clock()
        if not self._heartbeat_hold:
            # The link may have gone blind since the last poll: look before feeding the watchdog.
            blind = self._blind_decision(self._check_health(now), now)
            if blind is not None:
                self.enforce_runtime_health()
        if self._heartbeat_hold:
            return False
        if not force and (now - self.last_heartbeat_t) < self.heartbeat_interval_s:
            return False
        try:
            self.transport.write_bytes(encode_gcs_heartbeat(self._tx_codec))
        except TransportDisconnectedError as exc:
            self._handle_disconnect("HEARTBEAT", exc)
            return False
        self.last_heartbeat_t = now
        return True

    def execute_command(
        self,
        cmd_name: str,
        value: object = None,
        *,
        operator_confirmed: bool = False,
    ) -> SafetyDecision:
        """Evaluate a command through the fail-closed SafetyGate and transmit MAVLink v1 only if allowed.

        ``operator_confirmed`` must be True for RESET_ESTOP. Pass it only when a person at the
        bench asked for the reset; automated callers leave it False and are refused.
        """
        now = self._clock()
        connected = self.transport.is_connected()
        # The link may have gone blind since the last poll. Decide on what the host knew when
        # the command was asked for, then start the heartbeat hold.
        blind = self._blind_decision(self._check_health(now), now) if connected else None
        decision = self.gate.evaluate_command(
            cmd_name,
            value=value,
            telemetry=self.latest_telemetry,
            now_monotonic=now,
            connected=connected,
            imu_seen_healthy=self.imu_seen_healthy,
            operator_confirmed=operator_confirmed,
            heartbeat_hold=self._heartbeat_hold or blind is not None,
        )
        if blind is not None:
            self.enforce_runtime_health()

        if not decision.allowed:
            self._record_event(
                event_type="COMMAND",
                decision="DENY",
                code=decision.code.value,
                command=decision.command,
                reason=decision.reason,
            )
            if decision.code in _LINK_BLIND_CODES:
                self._enter_heartbeat_hold(decision)
            elif (
                decision.requires_safe_return
                and self.transport.is_connected()
                and self.latest_telemetry is not None
                and self.latest_telemetry.armed
                and decision.code in _AUTO_SAFE_RETURN_CODES
            ):
                self._send_safe_return(decision.code.value, decision.reason)
            return decision

        assert decision.sanitized_wire_cmd is not None
        packet = self._encode_wire_command(decision.sanitized_wire_cmd)
        try:
            self.transport.write_bytes(packet)
        except TransportDisconnectedError as exc:
            self._handle_disconnect(decision.command, exc)
            failed = SafetyDecision(
                allowed=False,
                code=DecisionCode.SERIAL_DISCONNECTED,
                reason=f"Serial write failed during {decision.command}: {exc}",
                command=decision.command,
            )
            self._record_event(
                event_type="COMMAND",
                decision="DENY",
                code=failed.code.value,
                command=failed.command,
                reason=failed.reason,
            )
            return failed

        self.last_heartbeat_t = self._clock()
        self._record_event(
            event_type="COMMAND",
            decision="ALLOW",
            code=decision.code.value,
            command=decision.command,
            reason=decision.reason,
        )
        return decision

    def arm(self) -> SafetyDecision:
        return self.execute_command("ARM")

    def disarm(self) -> SafetyDecision:
        return self.execute_command("DISARM")

    def set_servo(self, angle_deg: object) -> SafetyDecision:
        return self.execute_command("SET_SERVO", angle_deg)

    def reset_estop(self, *, operator_confirmed: bool = False) -> SafetyDecision:
        """Clear the E-Stop latch. Refused unless a person at the bench confirmed it."""
        return self.execute_command("RESET_ESTOP", operator_confirmed=operator_confirmed)

    def request_diag(self) -> SafetyDecision:
        return self.execute_command("DIAG")

    def telemetry_age_ms(self) -> float | None:
        if self.latest_telemetry is None:
            return None
        return max(0.0, (self._clock() - self.latest_telemetry.host_rx_monotonic) * 1000.0)
