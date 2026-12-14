"""Native MAVLink v1 host safety gate, serial bridge, VirtualMavlinkBench, and HUD."""

from .audit import AuditEntry, AuditLogger, AuditVerificationResult, verify_audit_chain
from .controller import BenchController
from .protocol import (
    AckFrame,
    MavlinkTelemetryAssembler,
    ProtocolError,
    StatusTextFrame,
    TelemetryFrame,
    angle_to_pwm_us,
    encode_command_long,
    encode_gcs_heartbeat,
    new_mavlink_codec,
    pwm_us_to_angle,
)
from .safety_gate import DecisionCode, SafetyConfig, SafetyDecision, SafetyGate
from .transport import (
    ArduinoTransport,
    MavlinkTransport,
    SerialArduinoTransport,
    SerialMavlinkTransport,
    TransportDisconnectedError,
    VirtualArduinoTransport,
    VirtualMavlinkBench,
)

__all__ = [
    "AckFrame",
    "ArduinoTransport",
    "AuditEntry",
    "AuditLogger",
    "AuditVerificationResult",
    "BenchController",
    "DecisionCode",
    "MavlinkTelemetryAssembler",
    "MavlinkTransport",
    "ProtocolError",
    "SafetyConfig",
    "SafetyDecision",
    "SafetyGate",
    "SerialArduinoTransport",
    "SerialMavlinkTransport",
    "StatusTextFrame",
    "TelemetryFrame",
    "TransportDisconnectedError",
    "VirtualArduinoTransport",
    "VirtualMavlinkBench",
    "angle_to_pwm_us",
    "encode_command_long",
    "encode_gcs_heartbeat",
    "new_mavlink_codec",
    "pwm_us_to_angle",
    "verify_audit_chain",
]