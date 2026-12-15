"""Firmware parity: firmware/hil_bench/hil_core.h, compiled on this machine, against VirtualMavlinkBench.

The tests that build the C harness need a C compiler (cc, gcc, clang, or gcc inside WSL on
Windows). Without one they are skipped, unless HIL_REQUIRE_COMPILER=1 is set (CI sets it),
in which case a missing compiler is a failure.
"""

from __future__ import annotations

import os
import random
import re
import shutil
import struct
from pathlib import Path

import pytest
from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from hil_bridge import firmware_model as fw
from hil_bridge import parity

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware"
CORE_HEADER = FIRMWARE / "hil_bench" / "hil_core.h"
REQUIRE_COMPILER = os.environ.get("HIL_REQUIRE_COMPILER") == "1"


def _compiler(cxx: bool) -> parity.Compiler:
    compiler = parity.find_compiler(cxx=cxx)
    if compiler is None:
        message = "no C++ compiler on this machine" if cxx else "no C compiler on this machine"
        if REQUIRE_COMPILER:
            pytest.fail(message + " and HIL_REQUIRE_COMPILER=1 is set")
        pytest.skip(message)
    return compiler


@pytest.fixture(scope="module")
def c_compiler() -> parity.Compiler:
    return _compiler(cxx=False)


@pytest.fixture(scope="module")
def cxx_compiler() -> parity.Compiler:
    return _compiler(cxx=True)


# ----------------------------------------------------------------- Python mirror, no compiler needed
def _core_defines() -> dict[str, int]:
    defines: dict[str, int] = {}
    for name, value in re.findall(r"^#define\s+HIL_(\w+)\s+(.+?)\s*(?:/\*.*)?$", CORE_HEADER.read_text(encoding="utf-8"),
                                  re.MULTILINE):
        number = re.search(r"0x[0-9A-Fa-f]+|\d+", re.sub(r"\(\w+_t\)", "", value))   # drop casts like (uint32_t)
        if number:
            defines[name] = int(number.group(0), 0)
    return defines


def test_python_mirror_constants_match_the_core_header():
    defines = _core_defines()
    assert defines["MAV_STX_V1"] == fw.MAV_STX_V1
    assert defines["RX_PAYLOAD_MAX"] == fw.RX_PAYLOAD_MAX
    assert defines["WATCHDOG_TIMEOUT_MS"] == fw.WATCHDOG_TIMEOUT_MS
    assert defines["SAFE_ANGLE"] == fw.SAFE_ANGLE
    assert (defines["SERVO_PWM_MIN_US"], defines["SERVO_PWM_MAX_US"]) == (fw.SERVO_PWM_MIN_US, fw.SERVO_PWM_MAX_US)
    assert (defines["BATT_MIN_MV"], defines["BATT_SPAN_MV"]) == (fw.BATT_MIN_MV, fw.BATT_SPAN_MV)
    assert (defines["HEARTBEAT_LEN"], defines["COMMAND_LONG_LEN"]) == (fw.HEARTBEAT_LEN, fw.COMMAND_LONG_LEN)
    for name in ("HEARTBEAT", "SYS_STATUS", "SERVO_OUTPUT_RAW", "COMMAND_LONG", "COMMAND_ACK", "STATUSTEXT"):
        msgid = getattr(fw, f"MSG_ID_{name}")
        assert defines[f"MSG_ID_{name}"] == msgid
        assert defines[f"CRC_EXTRA_{name}"] == fw.CRC_EXTRA[msgid]
    for name in ("DO_SET_SERVO", "DO_FLIGHTTERMINATION", "COMPONENT_ARM_DISARM", "REQUEST_MESSAGE"):
        assert defines[f"MAV_CMD_{name}"] == getattr(fw, f"MAV_CMD_{name}")


def test_crc_extra_and_lengths_match_pymavlink():
    for msgid, crc_extra in fw.CRC_EXTRA.items():
        message_class = mavlink1.mavlink_map[msgid]
        assert message_class.crc_extra == crc_extra, message_class.msgname
    codec = mavlink1.MAVLink(None)
    heartbeat = codec.heartbeat_encode(6, 8, 0, 0, 4).pack(codec)
    command = codec.command_long_encode(1, 1, 400, 0, 1.0, 0, 0, 0, 0, 0, 0).pack(codec)
    assert (heartbeat[1], command[1]) == (fw.HEARTBEAT_LEN, fw.COMMAND_LONG_LEN)


def test_frame_builder_is_byte_identical_to_pymavlink():
    codec = mavlink1.MAVLink(None, srcSystem=255, srcComponent=190)
    codec.seq = 41
    reference = codec.command_long_encode(1, 1, mavlink1.MAV_CMD_DO_SET_SERVO, 0, 1.0, 1750.0, 0, 0, 0, 0, 0).pack(codec)
    built = fw.build_frame(fw.MSG_ID_COMMAND_LONG, fw.pack_command_long(fw.MAV_CMD_DO_SET_SERVO, 1.0, 1750.0),
                           seq=41, sysid=255, compid=190)
    assert built == reference

    rng = random.Random(7)
    decoder = mavlink1.MAVLink(None)
    for _ in range(200):
        command = rng.choice((183, 185, 400, 512))
        frame = fw.build_frame(fw.MSG_ID_COMMAND_LONG,
                               fw.pack_command_long(command, rng.uniform(-5, 5), rng.uniform(0, 3000)),
                               seq=rng.randrange(256))
        message = decoder.decode(bytearray(frame))
        assert message.get_type() == "COMMAND_LONG" and message.command == command


def test_python_rx_parser_accepts_good_frames_and_counts_bad_crc():
    parser = fw.FirmwareRxParser()
    good = fw.build_frame(fw.MSG_ID_COMMAND_LONG, fw.pack_command_long(fw.MAV_CMD_COMPONENT_ARM_DISARM, 1.0), seq=3)
    bad = bytearray(good)
    bad[10] ^= 0x40
    seen = [frame for byte in b"\x00\x07" + bytes(bad) + good for frame in [parser.feed_byte(byte)] if frame]
    assert seen == [(fw.MSG_ID_COMMAND_LONG, good[6:-2])]
    assert parser.frames_ok == 1
    assert parser.crc_errors == 1


def test_pwm_and_battery_conversions_hold_their_edges():
    assert [fw.pwm_us_to_angle(us) for us in (-1e9, 999, 1000, 1500, 2000, 2001, 1e9)] == [0, 0, 0, 90, 180, 180, 180]
    assert all(fw.pwm_us_to_angle(fw.angle_to_pwm_us(deg)) == deg for deg in range(181))
    assert (fw.batt_raw_to_mv(0), fw.batt_raw_to_mv(1023)) == (12800, 16800)
    assert all(fw.batt_raw_to_mv(raw) <= fw.batt_raw_to_mv(raw + 1) for raw in range(1023))


def test_session_script_is_deterministic_and_seed_dependent():
    first = parity.build_session(5, 150)
    again = parity.build_session(5, 150)
    other = parity.build_session(6, 150)
    assert first.script == again.script
    assert [o.state for o in first.expected] == [o.state for o in again.expected]
    assert first.script != other.script
    assert len(first.script) == len(first.expected) == len(first.labels)


def test_directed_steps_reach_every_state_and_reply():
    """The fixed part of every session, before any random step, already covers each rule."""
    session = parity.build_session(1, 0)
    states = [o.state for o in session.expected]
    acks = {(struct.unpack_from("<HB", payload)) for o in session.expected for msgid, payload in o.events
            if msgid == fw.MSG_ID_COMMAND_ACK}
    texts = {payload[1:].rstrip(b"\0").decode("ascii") for o in session.expected for msgid, payload in o.events
             if msgid == fw.MSG_ID_STATUSTEXT}

    assert any(armed for armed, *_ in states)
    assert any(estop for _, estop, *_ in states)
    assert any(watchdog for _, _, watchdog, *_ in states)
    assert {state[3] for state in states} == set(range(181)), "every servo angle is commanded at least once"
    assert max(state[6] for state in states) > 0, "at least one frame is rejected for its CRC"
    for command in (183, 185, 400):
        assert {(command, 0), (command, 2)} <= acks, f"command {command} is both accepted and denied"
    assert (512, 0) in acks and (176, 3) in acks
    assert any("ESTOP" in text for text in texts) and any("WATCHDOG" in text for text in texts)

    boot_ms = int(session.script[0].split()[1])
    clock_values = [int(line.split()[1]) for line in session.script if line.startswith("T ")]
    assert min(clock_values) < boot_ms, "the clock wraps past 2**32 ms inside the session"


# -------------------------------------------------------------------- compiled core against the model
@pytest.mark.parametrize("seed", [1, 2])
def test_compiled_c_core_matches_the_virtual_bench(c_compiler, seed):
    result = parity.run_parity(seed=seed, ops=800, compiler=c_compiler)
    assert result.mismatches == []
    assert result.ok
    assert result.steps_compared > 9000
    assert result.frames_checked > result.steps_compared
    assert result.accepted_frames > 1000
    assert result.crc_rejected_frames > 0


def test_compiled_cxx_core_matches_the_virtual_bench(cxx_compiler):
    """The sketch compiles the header as C++; the harness build as C++11 must agree as well."""
    result = parity.run_parity(seed=3, ops=400, compiler=cxx_compiler, cxx=True)
    assert result.mismatches == []
    assert result.ok


# Each entry is one firmware bug of the kind this suite exists to catch: (text in hil_core.h, replacement).
PLANTED_BUGS = {
    "NaN arms (param1 < 0.5 rule)": (
        "    if (!(p1 == 0.0f || p1 == 1.0f)) {       /* also true for NaN and infinity */\n"
        "      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);\n"
        "      return;\n"
        "    }\n"
        "    if (p1 == 0.0f) {\n"
        "      c->watchdog_tripped = false;",
        "    if (p1 < 0.5f) {\n      c->watchdog_tripped = false;",
    ),
    "RESET_ESTOP sends no COMMAND_ACK": (
        "    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);\n"
        '    hil_core_send_status_text(c, HIL_MAV_SEVERITY_INFO, "ESTOP CLEARED");',
        '    hil_core_send_status_text(c, HIL_MAV_SEVERITY_INFO, "ESTOP CLEARED");',
    ),
    "DIAG sends no COMMAND_ACK": (
        "    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);\n    hil_core_send_diag(c);",
        "    hil_core_send_diag(c);",
    ),
    "watchdog trips one millisecond late": (">= HIL_WATCHDOG_TIMEOUT_MS) {", "> HIL_WATCHDOG_TIMEOUT_MS) {"),
    "malformed frame feeds the watchdog": (
        "  if (msgid == HIL_MSG_ID_HEARTBEAT && len == HIL_HEARTBEAT_LEN) {\n    c->last_host_rx_ms = now_ms;",
        "  c->last_host_rx_ms = now_ms;\n  if (msgid == HIL_MSG_ID_HEARTBEAT && len == HIL_HEARTBEAT_LEN) {",
    ),
    "reset clears the latch while the button is held": (
        "    if (hil_hal_estop_active()) {\n      c->estop_latched = true;",
        "    if (false) {\n      c->estop_latched = true;",
    ),
    "non-finite PWM accepted": (
        "if (!hil_f32_is_finite(p1) || !hil_f32_is_finite(p2) || p1 != 1.0f) {",
        "if (p1 != 1.0f) {",
    ),
    "PWM truncated instead of rounded": ("us = lroundf(pwm_us);", "us = (long)pwm_us;"),
    "wrong CRC_EXTRA for COMMAND_ACK": (
        "#define HIL_CRC_EXTRA_COMMAND_ACK       143",
        "#define HIL_CRC_EXTRA_COMMAND_ACK       144",
    ),
}


def test_planted_bug_patterns_still_match_the_core_header():
    """Runs without a compiler: a refactor that moves this code must update the planted bugs too."""
    source = CORE_HEADER.read_text(encoding="utf-8")
    for name, (old, _new) in PLANTED_BUGS.items():
        assert source.count(old) == 1, name


@pytest.mark.parametrize("name", list(PLANTED_BUGS))
def test_parity_run_catches_a_planted_firmware_bug(c_compiler, tmp_path, name):
    old, new = PLANTED_BUGS[name]
    mutated = tmp_path / "firmware"
    shutil.copytree(FIRMWARE, mutated)
    header = mutated / "hil_bench" / "hil_core.h"
    source = header.read_text(encoding="utf-8")
    assert source.count(old) == 1
    header.write_text(source.replace(old, new), encoding="utf-8", newline="\n")
    try:
        result = parity.run_parity(seed=1, ops=0, firmware_dir=mutated, compiler=c_compiler)
    except parity.ParityError as exc:
        assert "pymavlink rejected" in str(exc)     # a frame with a bad CRC never gets as far as a comparison
        return
    assert not result.ok
    assert result.mismatches, f"the parity run did not notice: {name}"


def test_missing_sources_and_broken_build_are_errors_not_passes(c_compiler, tmp_path):
    with pytest.raises(parity.ParityError, match="firmware sources not found"):
        parity.run_parity(seed=1, ops=0, firmware_dir=tmp_path / "nowhere", compiler=c_compiler)

    broken = tmp_path / "firmware"
    shutil.copytree(FIRMWARE, broken)
    header = broken / "hil_bench" / "hil_core.h"
    header.write_text(header.read_text(encoding="utf-8") + "\nthis is not C\n", encoding="utf-8", newline="\n")
    with pytest.raises(parity.ParityError, match="harness build failed"):
        parity.run_parity(seed=1, ops=0, firmware_dir=broken, compiler=c_compiler)


def test_a_result_with_no_compared_steps_is_not_ok():
    assert not parity.ParityResult(seed=1, ops=0).ok
