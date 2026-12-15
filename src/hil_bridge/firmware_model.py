"""Python mirror of the firmware core (firmware/hil_bench/hil_core.h).

Constants, the X.25 CRC, the receive state machine and the integer conversions are written
to behave exactly like the C code. ``VirtualMavlinkBench`` is built on them, and the parity
test (``hil_bridge.parity``) runs the C core on a PC against that model.
"""

from __future__ import annotations

import math
import struct

MAV_STX_V1 = 0xFE
RX_PAYLOAD_MAX = 64

MSG_ID_HEARTBEAT = 0
MSG_ID_SYS_STATUS = 1
MSG_ID_SERVO_OUTPUT_RAW = 36
MSG_ID_COMMAND_LONG = 76
MSG_ID_COMMAND_ACK = 77
MSG_ID_STATUSTEXT = 253

CRC_EXTRA: dict[int, int] = {
    MSG_ID_HEARTBEAT: 50,
    MSG_ID_SYS_STATUS: 124,
    MSG_ID_SERVO_OUTPUT_RAW: 222,
    MSG_ID_COMMAND_LONG: 152,
    MSG_ID_COMMAND_ACK: 143,
    MSG_ID_STATUSTEXT: 83,
}
# The firmware checks the CRC of these two inbound messages and ignores every other id.
RX_MSG_IDS = (MSG_ID_HEARTBEAT, MSG_ID_COMMAND_LONG)

HEARTBEAT_LEN = 9
COMMAND_LONG_LEN = 33

MAV_CMD_DO_SET_SERVO = 183
MAV_CMD_DO_FLIGHTTERMINATION = 185
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_REQUEST_MESSAGE = 512

WATCHDOG_TIMEOUT_MS = 1500
SAFE_ANGLE = 0
SERVO_PWM_MIN_US = 1000
SERVO_PWM_MAX_US = 2000
BATT_MIN_MV = 12800
BATT_SPAN_MV = 4000

U32_MASK = 0xFFFFFFFF


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    """MAVLink X.25 CRC-16, the same arithmetic as hil_crc_accumulate()."""
    for byte in data:
        tmp = (byte ^ (crc & 0xFF)) & 0xFF
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def build_frame(
    msgid: int,
    payload: bytes,
    *,
    seq: int = 0,
    sysid: int = 255,
    compid: int = 190,
    crc_extra: int | None = None,
) -> bytes:
    """Frame a payload as MAVLink v1 without checking that the payload suits the message."""
    if len(payload) > 255:
        raise ValueError("MAVLink v1 payload is limited to 255 bytes")
    if crc_extra is None:
        crc_extra = CRC_EXTRA.get(msgid, 0)
    body = bytes((len(payload), seq & 0xFF, sysid & 0xFF, compid & 0xFF, msgid & 0xFF)) + bytes(payload)
    crc = x25_crc(body + bytes((crc_extra,)))
    return bytes((MAV_STX_V1,)) + body + bytes((crc & 0xFF, crc >> 8))


def pack_command_long(command: int, param1: float = 0.0, param2: float = 0.0) -> bytes:
    """COMMAND_LONG payload in wire order. Non-finite params are packed as given."""
    return struct.pack("<7fHBBB", param1, param2, 0.0, 0.0, 0.0, 0.0, 0.0, command & 0xFFFF, 1, 1, 0)


def pwm_us_to_angle(pwm_us: float) -> int:
    """hil_pwm_us_to_angle(): clamp, round half up to a whole microsecond, integer map to degrees."""
    clamped = min(max(pwm_us, float(SERVO_PWM_MIN_US)), float(SERVO_PWM_MAX_US))
    whole_us = math.floor(clamped + 0.5)
    return ((whole_us - SERVO_PWM_MIN_US) * 180 + 500) // 1000


def angle_to_pwm_us(deg: int) -> int:
    """hil_angle_to_pwm_us()."""
    clamped = min(max(int(deg), 0), 180)
    return SERVO_PWM_MIN_US + (clamped * 1000 + 90) // 180


def batt_raw_to_mv(raw: int) -> int:
    """hil_batt_raw_to_mv(): 10-bit potentiometer reading to simulated pack millivolts."""
    clamped = min(max(int(raw), 0), 1023)
    return BATT_MIN_MV + (clamped * BATT_SPAN_MV + 511) // 1023


def battery_remaining_pct(batt_mv: int) -> int:
    """battery_remaining as hil_core_send_sys_status() computes it."""
    return min(max((batt_mv - BATT_MIN_MV) * 100 // BATT_SPAN_MV, 0), 100)


class FirmwareRxParser:
    """Byte-for-byte mirror of hil_core_rx_byte(): no resync inside a frame, no length tolerance."""

    _WAIT_STX, _LEN, _SEQ, _SYSID, _COMPID, _MSGID, _PAYLOAD, _CRC_LO, _CRC_HI = range(9)

    def __init__(self) -> None:
        self._state = self._WAIT_STX
        self._len = 0
        self._header = bytearray()
        self._payload = bytearray()
        self._crc_lo = 0
        self.frames_ok = 0
        self.crc_errors = 0

    def feed_byte(self, byte: int) -> tuple[int, bytes] | None:
        """Consume one byte. Returns (msgid, payload) when a CRC-valid HEARTBEAT or COMMAND_LONG ends."""
        state = self._state
        if state == self._WAIT_STX:
            if byte == MAV_STX_V1:
                self._state = self._LEN
            return None
        if state == self._LEN:
            self._len = byte
            self._header = bytearray((byte,))
            self._state = self._WAIT_STX if byte > RX_PAYLOAD_MAX else self._SEQ
            return None
        if state in (self._SEQ, self._SYSID, self._COMPID):
            self._header.append(byte)
            self._state = state + 1
            return None
        if state == self._MSGID:
            self._header.append(byte)
            self._payload = bytearray()
            self._state = self._PAYLOAD if self._len > 0 else self._CRC_LO
            return None
        if state == self._PAYLOAD:
            self._payload.append(byte)
            if len(self._payload) >= self._len:
                self._state = self._CRC_LO
            return None
        if state == self._CRC_LO:
            self._crc_lo = byte
            self._state = self._CRC_HI
            return None

        self._state = self._WAIT_STX
        msgid = self._header[4]
        if msgid not in RX_MSG_IDS:
            return None
        expected = x25_crc(bytes(self._header) + bytes(self._payload) + bytes((CRC_EXTRA[msgid],)))
        if expected != (self._crc_lo | (byte << 8)):
            self.crc_errors += 1
            return None
        self.frames_ok += 1
        return msgid, bytes(self._payload)
