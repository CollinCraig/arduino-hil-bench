"""Differential parity test: the firmware core compiled on this machine against VirtualMavlinkBench.

``firmware/host_test/hil_core_harness.c`` compiles ``firmware/hil_bench/hil_core.h``, the file
the sketch itself runs, and replays a script. This module generates a seeded script of host
frames (valid, malformed, corrupt, random noise), E-Stop presses, clock steps and sensor
changes, applies the same steps to ``VirtualMavlinkBench``, and compares after every step:

* the COMMAND_ACK and STATUSTEXT payloads each side sent, in order;
* armed, E-Stop latch, watchdog and servo angle, and the receive counters;
* the HEARTBEAT, SYS_STATUS and SERVO_OUTPUT_RAW payloads for the resulting state.

Each session starts with directed steps (every command with every edge value of param1 in
every safety state, the watchdog edge, every PWM value) and continues with a random walk.

Every frame the C core writes is also decoded by pymavlink, which checks its framing and CRC.
"""

from __future__ import annotations

import math
import os
import random
import shutil
import struct
import subprocess
import tempfile
import uuid
from dataclasses import dataclass, field
from pathlib import Path

from pymavlink.dialects.v10 import ardupilotmega as mavlink1

from . import firmware_model as fw
from .transport import VirtualMavlinkBench

HARNESS_SOURCE = "host_test/hil_core_harness.c"
CORE_INCLUDE_DIR = "hil_bench"
C_FLAGS = ("-std=c99", "-Wall", "-Wextra", "-Werror", "-O1")
CXX_FLAGS = ("-x", "c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-O1")
WSL_DISTRO_ENV = "HIL_WSL_DISTRO"
MAX_CHUNK_BYTES = 400

_EVENT_MSG_IDS = (fw.MSG_ID_COMMAND_ACK, fw.MSG_ID_STATUSTEXT)
_SNAPSHOT_MSG_IDS = (fw.MSG_ID_HEARTBEAT, fw.MSG_ID_SYS_STATUS, fw.MSG_ID_SERVO_OUTPUT_RAW)

# param1 values that sit on or next to every branch the firmware takes.
_P1_VALUES = (
    0.0, 1.0, -0.0, 0.5, 0.49999997, 0.50000006, 0.99999994, 1.0000001, 2.0, -1.0, 1e-45, 3.4e38,
    math.nan, math.inf, -math.inf,
)
_P2_VALUES = (
    1000.0, 1500.0, 2000.0, 1250.0, 1750.0, 999.0, 2001.0, 0.0, -1.0, 1002.5, 1025.0, 1499.5, 1500.5,
    1e9, math.nan, math.inf, -math.inf,
)
_COMMANDS = (
    fw.MAV_CMD_COMPONENT_ARM_DISARM, fw.MAV_CMD_DO_SET_SERVO, fw.MAV_CMD_DO_FLIGHTTERMINATION,
    fw.MAV_CMD_REQUEST_MESSAGE,
)
_TIME_STEPS_MS = (1, 5, 49, 50, 250, 499, 500, 1000, 1499, 1500, 1501, 3000)


class ParityError(RuntimeError):
    """The parity run could not be carried out (no sources, build failure, harness crash)."""


@dataclass(frozen=True)
class Compiler:
    argv: tuple[str, ...]   # command prefix: ("cc",) natively, ("wsl.exe", ...) through WSL
    kind: str               # "native" or "wsl"
    name: str               # the compiler the prefix runs


@dataclass
class ParityResult:
    seed: int
    ops: int
    steps_compared: int = 0
    frames_checked: int = 0
    accepted_frames: int = 0
    crc_rejected_frames: int = 0
    mismatches: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.mismatches and self.steps_compared > 0

    def to_dict(self) -> dict[str, object]:
        return {
            "seed": self.seed,
            "ops": self.ops,
            "steps_compared": self.steps_compared,
            "frames_checked": self.frames_checked,
            "accepted_frames": self.accepted_frames,
            "crc_rejected_frames": self.crc_rejected_frames,
            "mismatches": list(self.mismatches),
            "ok": self.ok,
        }


@dataclass
class _Observation:
    events: list[tuple[int, bytes]]
    snapshot: dict[int, bytes]
    state: tuple[int, ...]


def default_firmware_dir() -> Path:
    """The firmware folder of a source checkout (the package itself does not ship C sources)."""
    return Path(__file__).resolve().parents[2] / "firmware"


def find_compiler(*, cxx: bool = False) -> Compiler | None:
    """A C (or C++) compiler, or None. On Windows without one, gcc inside WSL is used."""
    names = ("c++", "g++", "clang++") if cxx else ("cc", "gcc", "clang")
    for name in names:
        if shutil.which(name):
            return Compiler((name,), "native", name)
    if os.name == "nt" and shutil.which("wsl.exe"):
        distro = os.environ.get(WSL_DISTRO_ENV)
        prefix = ("wsl.exe", "-d", distro) if distro else ("wsl.exe",)
        name = "g++" if cxx else "gcc"
        try:
            probe = subprocess.run([*prefix, "--exec", name, "--version"], capture_output=True, timeout=60)
        except (OSError, subprocess.TimeoutExpired):
            return None
        if probe.returncode == 0:
            return Compiler(prefix, "wsl", name)
    return None


def run_harness(script: list[str], *, firmware_dir: Path | None = None, compiler: Compiler | None = None,
                cxx: bool = False) -> list[str]:
    """Build the harness, feed it the script, and return its output lines."""
    root = Path(firmware_dir) if firmware_dir is not None else default_firmware_dir()
    if not (root / HARNESS_SOURCE).is_file() or not (root / CORE_INCLUDE_DIR / "hil_core.h").is_file():
        raise ParityError(f"firmware sources not found under {root.name}/ (need a source checkout)")
    compiler = compiler or find_compiler(cxx=cxx)
    if compiler is None:
        raise ParityError("no C compiler found (cc, gcc, clang, or gcc inside WSL)")
    flags = [*(CXX_FLAGS if cxx else C_FLAGS), "-I", CORE_INCLUDE_DIR]
    text = "\n".join(script) + "\n"

    try:
        if compiler.kind == "native":
            with tempfile.TemporaryDirectory(prefix="hil-core-harness-") as tmp:
                binary = Path(tmp) / ("hil_core_harness.exe" if os.name == "nt" else "hil_core_harness")
                build = subprocess.run([*compiler.argv, *flags, "-o", str(binary), HARNESS_SOURCE, "-lm"],
                                       cwd=root, capture_output=True, text=True, timeout=180)
                if build.returncode != 0:
                    raise ParityError(f"harness build failed: {build.stderr.strip()[:2000]}")
                run = subprocess.run([str(binary)], input=text, capture_output=True, text=True, timeout=300)
        else:
            binary_path = f"/tmp/hil-core-harness-{uuid.uuid4().hex[:12]}"
            base = [*compiler.argv, "--cd", str(root), "--exec"]
            try:
                build = subprocess.run([*base, compiler.name, *flags, "-o", binary_path, HARNESS_SOURCE, "-lm"],
                                       capture_output=True, text=True, timeout=240)
                if build.returncode != 0:
                    raise ParityError(f"harness build failed: {build.stderr.strip()[:2000]}")
                run = subprocess.run([*compiler.argv, "--exec", binary_path], input=text, capture_output=True,
                                     text=True, timeout=300)
            finally:
                subprocess.run([*compiler.argv, "--exec", "rm", "-f", binary_path], capture_output=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise ParityError(f"could not run the harness: {exc}") from exc
    if run.returncode != 0:
        raise ParityError(f"harness exited with status {run.returncode}: {run.stderr.strip()[:2000]}")
    return [line.strip() for line in run.stdout.splitlines() if line.strip()]


class _Clock:
    def __init__(self) -> None:
        self.ms = 0

    def __call__(self) -> float:
        return self.ms / 1000.0


class _Session:
    """Applies each step to the Python model and writes the same step down for the C harness."""

    def __init__(self, boot_ms: int) -> None:
        self.clock = _Clock()
        self.boot_ms = boot_ms & fw.U32_MASK
        self.bench = VirtualMavlinkBench(clock=self.clock, boot_ms=self.boot_ms)
        self.bench.connect()
        self._drain()
        self.script: list[str] = [f"B {self.boot_ms}"]
        self.expected: list[_Observation] = [self._observe([])]
        self.labels: list[str] = ["boot"]
        self._seq = 0

    # -- frame builders -------------------------------------------------------------------
    def next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def heartbeat(self) -> bytes:
        payload = struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3)   # GCS heartbeat
        return fw.build_frame(fw.MSG_ID_HEARTBEAT, payload, seq=self.next_seq())

    def command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> bytes:
        return fw.build_frame(fw.MSG_ID_COMMAND_LONG, fw.pack_command_long(command, param1, param2),
                              seq=self.next_seq())

    # -- steps ----------------------------------------------------------------------------
    def advance(self, delta_ms: int) -> None:
        self.clock.ms += delta_ms
        self._step(f"T {(self.boot_ms + self.clock.ms) & fw.U32_MASK}", f"advance {delta_ms} ms")

    def receive(self, data: bytes, label: str) -> None:
        for start in range(0, len(data), MAX_CHUNK_BYTES):
            chunk = data[start:start + MAX_CHUNK_BYTES]
            self.bench.write_bytes(chunk)
            self._step(f"R {chunk.hex()}", label)

    def estop_button(self, held: bool) -> None:
        if held:
            self.bench.press_estop()
        else:
            self.bench.release_estop()
        self._step(f"P {int(held)}", "press E-Stop" if held else "release E-Stop")

    def battery_raw(self, raw: int) -> None:
        self.bench.set_battery_voltage(fw.batt_raw_to_mv(raw) / 1000.0)
        self._step(f"V {raw}", f"battery ADC {raw}")

    def imu_present(self, present: bool) -> None:
        self.bench.set_imu_connected(present)
        self._drain()   # the IMU-lost STATUSTEXT comes from the sketch's IMU driver, not the core
        self._step(f"I {int(present)}", f"IMU present={int(present)}")

    def _step(self, line: str, label: str) -> None:
        events = [(msgid, payload) for msgid, payload in self._drain() if msgid in _EVENT_MSG_IDS]
        self.script.append(line)
        self.labels.append(label)
        self.expected.append(self._observe(events))
        self.script.append("S")
        self.labels.append(label + " (state)")
        self.expected.append(self._observe([]))

    def _observe(self, events: list[tuple[int, bytes]]) -> _Observation:
        bench = self.bench
        bench.emit_telemetry_now()
        snapshot = {msgid: payload for msgid, payload in self._drain() if msgid in _SNAPSHOT_MSG_IDS}
        state = (int(bench.armed), int(bench.estop_latched), int(bench.watchdog_tripped), bench.servo_deg,
                 bench.servo_deg, bench.rx_frames_ok, bench.rx_crc_errors)
        return _Observation(events=events, snapshot=snapshot, state=state)

    def _drain(self) -> list[tuple[int, bytes]]:
        """Everything the model has queued for the host, as (msgid, payload) in order."""
        raw = bytearray()
        while True:
            chunk = self.bench.read_bytes(4096)
            if not chunk:
                break
            raw.extend(chunk)
        frames: list[tuple[int, bytes]] = []
        i = 0
        while i < len(raw):
            length = raw[i + 1]
            frames.append((raw[i + 5], bytes(raw[i + 6:i + 6 + length])))
            i += length + 8
        return frames


def _random_bytes(rng: random.Random, count: int) -> bytes:
    """Noise with extra 0xFE bytes, so false frame starts are common."""
    return bytes(fw.MAV_STX_V1 if rng.random() < 0.15 else rng.randrange(256) for _ in range(count))


def _random_host_bytes(rng: random.Random, session: _Session) -> tuple[bytes, str]:
    roll = rng.random()
    if roll < 0.22:
        return session.heartbeat(), "HEARTBEAT"
    if roll < 0.62:
        command = rng.choice(_COMMANDS)
        param1 = rng.choice(_P1_VALUES) if rng.random() < 0.8 else rng.uniform(-2.0, 3.0)
        param2 = rng.choice(_P2_VALUES) if rng.random() < 0.5 else rng.uniform(900.0, 2100.0)
        if rng.random() < 0.5:
            param1 = rng.choice((0.0, 1.0))        # keep the common, well-formed case common
        return session.command(command, param1, param2), f"COMMAND_LONG {command} p1={param1!r} p2={param2!r}"
    if roll < 0.68:
        command = rng.choice((176, 300, 511, 65535))
        return session.command(command, rng.choice(_P1_VALUES)), f"COMMAND_LONG {command} (unsupported)"
    if roll < 0.76:
        frame = bytearray(rng.choice((session.heartbeat, lambda: session.command(rng.choice(_COMMANDS), 1.0)))())
        frame[rng.randrange(1, len(frame))] ^= 1 << rng.randrange(8)
        return bytes(frame), "frame with one flipped bit"
    if roll < 0.83:
        msgid = rng.choice((fw.MSG_ID_HEARTBEAT, fw.MSG_ID_COMMAND_LONG))
        length = rng.choice((0, 1, 8, 10, 32, 34, 64))
        return (fw.build_frame(msgid, _random_bytes(rng, length), seq=session.next_seq()),
                f"msgid {msgid} with wrong length {length}")
    if roll < 0.88:
        msgid = rng.choice((1, 30, 33, 77, 253, 255))
        return (fw.build_frame(msgid, _random_bytes(rng, rng.randrange(0, 65)), seq=session.next_seq()),
                f"msgid {msgid} (not handled by the firmware)")
    if roll < 0.92:
        frame = rng.choice((session.heartbeat(), session.command(rng.choice(_COMMANDS), 1.0, 1500.0)))
        return frame[:rng.randrange(1, len(frame))], "truncated frame"
    if roll < 0.95:
        return bytes((fw.MAV_STX_V1, rng.randrange(65, 256))) + _random_bytes(rng, rng.randrange(0, 12)), \
            "frame start with an oversized length"
    return _random_bytes(rng, rng.randrange(1, 40)), "noise"


def _guided_step(rng: random.Random, session: _Session) -> None:
    """Steer toward the armed state and move the servo, so a random walk does not sit in E-Stop."""
    bench = session.bench
    if bench.estop_button_held:
        session.estop_button(False)
    elif bench.estop_latched:
        session.receive(session.command(fw.MAV_CMD_DO_FLIGHTTERMINATION, 0.0), "guided RESET_ESTOP")
    elif bench.watchdog_tripped:
        session.receive(session.heartbeat(), "guided HEARTBEAT")
    elif not bench.armed:
        session.receive(session.command(fw.MAV_CMD_COMPONENT_ARM_DISARM, 1.0), "guided ARM")
    else:
        roll = rng.random()
        if roll < 0.35:
            pwm = float(rng.randrange(1000, 2001))
        elif roll < 0.60:
            pwm = rng.randrange(2000, 4001) / 2.0          # whole and half microseconds
        elif roll < 0.85:
            pwm = rng.uniform(950.0, 2050.0)
        else:
            pwm = rng.choice(_P2_VALUES)
        channel = 1.0 if rng.random() < 0.9 else rng.choice(_P1_VALUES)
        session.receive(session.command(fw.MAV_CMD_DO_SET_SERVO, channel, pwm), f"guided SET_SERVO {channel!r} {pwm!r}")


def _enter_state(session: _Session, state: str) -> None:
    """Bring both sides to a named state from wherever they are."""
    if session.bench.estop_button_held:
        session.estop_button(False)
    session.receive(session.command(fw.MAV_CMD_DO_FLIGHTTERMINATION, 0.0), "setup RESET_ESTOP")
    session.receive(session.heartbeat(), "setup HEARTBEAT")
    session.receive(session.command(fw.MAV_CMD_COMPONENT_ARM_DISARM, 0.0), "setup DISARM")
    if state == "disarmed":
        return
    session.receive(session.command(fw.MAV_CMD_COMPONENT_ARM_DISARM, 1.0), "setup ARM")
    session.receive(session.command(fw.MAV_CMD_DO_SET_SERVO, 1.0, 1500.0), "setup SET_SERVO 1500")
    if state == "estop_by_command":
        session.receive(session.command(fw.MAV_CMD_DO_FLIGHTTERMINATION, 1.0), "setup terminate")
    elif state == "button_held":
        session.estop_button(True)
    elif state == "watchdog":
        session.advance(fw.WATCHDOG_TIMEOUT_MS)


def _directed_steps(session: _Session) -> None:
    """Fixed steps that reach every command rule in every safety state at least once."""
    for state in ("disarmed", "armed", "estop_by_command", "button_held", "watchdog"):
        for command in (*_COMMANDS, 176):
            for param1 in _P1_VALUES:
                _enter_state(session, state)
                session.receive(session.command(command, param1, 1250.0), f"{state}: {command} p1={param1!r}")

    # Watchdog edge: 1499 ms of silence is fine, 1500 ms trips.
    _enter_state(session, "armed")
    session.advance(fw.WATCHDOG_TIMEOUT_MS - 1)
    session.advance(1)
    # Malformed, corrupt and foreign frames are not host activity: the watchdog still trips.
    _enter_state(session, "armed")
    for index in range(8):
        session.advance(200)
        junk = (
            fw.build_frame(fw.MSG_ID_HEARTBEAT, bytes(8), seq=session.next_seq()),
            fw.build_frame(fw.MSG_ID_COMMAND_LONG, bytes(32), seq=session.next_seq()),
            fw.build_frame(30, bytes(28), seq=session.next_seq()),
            session.heartbeat()[:-1] + b"\x00",
        )[index % 4]
        session.receive(junk, "frame that must not feed the watchdog")

    # A host HEARTBEAT, and nothing less, clears the watchdog flag.
    _enter_state(session, "watchdog")
    session.receive(session.heartbeat(), "HEARTBEAT after a watchdog trip")
    # Payload length limit of the receive buffer: 64 is parsed, 65 is dropped at the length byte.
    for length in (63, 64, 65):
        session.receive(fw.build_frame(fw.MSG_ID_HEARTBEAT, bytes(length), seq=session.next_seq()),
                        f"HEARTBEAT id with {length} payload bytes")
        session.receive(session.heartbeat(), "HEARTBEAT after an odd-length frame")

    # Non-finite and out-of-range PWM while armed: denied or clamped, never undefined.
    for param2 in _P2_VALUES:
        _enter_state(session, "armed")
        session.receive(session.command(fw.MAV_CMD_DO_SET_SERVO, 1.0, param2), f"armed: SET_SERVO p2={param2!r}")

    # Every whole-microsecond PWM value, then the half steps around each rounding edge.
    _enter_state(session, "armed")
    for pwm_us in range(990, 2011):
        session.receive(session.command(fw.MAV_CMD_DO_SET_SERVO, 1.0, float(pwm_us)), f"SET_SERVO {pwm_us} us")
    for pwm_half_us in range(1995, 4010, 7):
        session.receive(session.command(fw.MAV_CMD_DO_SET_SERVO, 1.0, pwm_half_us / 2.0),
                        f"SET_SERVO {pwm_half_us / 2.0} us")

    # Battery scale end to end, with the DIAG text that prints the raw reading.
    for raw in (0, 1, 2, 255, 306, 307, 511, 512, 716, 1022, 1023):
        session.battery_raw(raw)
        session.receive(session.command(fw.MAV_CMD_REQUEST_MESSAGE, 253.0), f"DIAG at ADC {raw}")
    session.battery_raw(716)


def build_session(seed: int, ops: int) -> _Session:
    """Directed steps, then a seeded random walk of ``ops`` steps, all applied to the Python model."""
    rng = random.Random(seed)
    # Boot just below 2**32 ms so every run crosses the millis() rollover.
    session = _Session(fw.U32_MASK - rng.randrange(500, 20_000))
    session.battery_raw(716)
    _directed_steps(session)
    for _ in range(ops):
        roll = rng.random()
        if roll < 0.42:
            _guided_step(rng, session)
        elif roll < 0.58:
            session.advance(rng.randrange(1, 400) if rng.random() < 0.6 else rng.choice(_TIME_STEPS_MS))
            if rng.random() < 0.6:
                session.receive(session.heartbeat(), "HEARTBEAT")
        elif roll < 0.90:
            data, label = _random_host_bytes(rng, session)
            if rng.random() < 0.25:
                extra, extra_label = _random_host_bytes(rng, session)
                data, label = data + extra, f"{label} + {extra_label}"
            if len(data) > 2 and rng.random() < 0.2:
                cut = rng.randrange(1, len(data))
                session.receive(data[:cut], label + " (first part)")
                if rng.random() < 0.5:
                    session.advance(rng.choice((1, 5, 50)))
                session.receive(data[cut:], label + " (second part)")
            else:
                session.receive(data, label)
        elif roll < 0.94:
            session.estop_button(not session.bench.estop_button_held)
        elif roll < 0.97:
            session.battery_raw(rng.choice((0, 1, 306, 307, 511, 716, 1022, 1023, rng.randrange(0, 1024))))
        else:
            session.imu_present(not session.bench.imu_ok)
    return session


def _decode_core_frame(hex_frame: str, decoder: mavlink1.MAVLink) -> tuple[int, bytes]:
    """Check a frame from the C core with pymavlink (framing, length, CRC) and return (msgid, payload)."""
    frame = bytes.fromhex(hex_frame)
    try:
        message = decoder.decode(bytearray(frame))
    except Exception as exc:  # pymavlink raises its own MAVError
        raise ParityError(f"pymavlink rejected a frame from the C core ({exc}): {hex_frame}") from exc
    if frame[0] != fw.MAV_STX_V1 or frame[3:5] != b"\x01\x01" or message.get_msgId() != frame[5]:
        raise ParityError(f"unexpected frame header from the C core: {hex_frame}")
    return frame[5], frame[6:-2]


def _comparable(msgid: int, payload: bytes) -> bytes:
    # SERVO_OUTPUT_RAW starts with time_usec, which the two sides stamp differently.
    return payload[4:] if msgid == fw.MSG_ID_SERVO_OUTPUT_RAW else payload


def compare(session: _Session, lines: list[str], result: ParityResult, *, max_mismatches: int = 10) -> None:
    """Compare the harness output with what the Python model did, step by step."""
    decoder = mavlink1.MAVLink(None)
    frames: list[tuple[int, bytes]] = []
    step = 0
    for line in lines:
        kind, _, rest = line.partition(" ")
        if kind == "F":
            frames.append(_decode_core_frame(rest, decoder))
            result.frames_checked += 1
            continue
        if kind != "E":
            raise ParityError(f"unexpected harness output: {line[:120]}")
        if step >= len(session.expected):
            raise ParityError("the harness reported more steps than the script has")
        want = session.expected[step]
        where = f"step {step} [{session.script[step]}] ({session.labels[step]})"
        state = tuple(int(part) for part in rest.split())
        got_events = [(m, p) for m, p in frames if m in _EVENT_MSG_IDS]
        got_snapshot = {m: p for m, p in frames if m in _SNAPSHOT_MSG_IDS}
        if session.script[step] == "S":
            for msgid in _SNAPSHOT_MSG_IDS:
                if msgid not in got_snapshot or msgid not in want.snapshot:
                    result.mismatches.append(f"{where}: telemetry message {msgid} missing on one side")
                elif _comparable(msgid, got_snapshot[msgid]) != _comparable(msgid, want.snapshot[msgid]):
                    result.mismatches.append(
                        f"{where}: message {msgid} payload differs: firmware {got_snapshot[msgid].hex()} "
                        f"model {want.snapshot[msgid].hex()}")
        elif got_events != want.events:
            result.mismatches.append(
                f"{where}: ACK/STATUSTEXT differ: firmware {[(m, p.hex()) for m, p in got_events]} "
                f"model {[(m, p.hex()) for m, p in want.events]}")
        if state != want.state:
            result.mismatches.append(
                f"{where}: state (armed, estop, watchdog, servo, servo_written, frames_ok, crc_errors) differs: "
                f"firmware {state} model {want.state}")
        result.steps_compared += 1
        frames = []
        step += 1
        if len(result.mismatches) >= max_mismatches:
            return
    if step != len(session.expected):
        raise ParityError(f"the harness reported {step} steps, the script has {len(session.expected)}")
    result.accepted_frames = session.bench.rx_frames_ok
    result.crc_rejected_frames = session.bench.rx_crc_errors


def run_parity(*, seed: int = 1, ops: int = 2000, firmware_dir: Path | None = None,
               compiler: Compiler | None = None, cxx: bool = False) -> ParityResult:
    """Run one seeded differential session. Raises ParityError when it cannot be carried out."""
    session = build_session(seed, ops)
    lines = run_harness(session.script, firmware_dir=firmware_dir, compiler=compiler, cxx=cxx)
    result = ParityResult(seed=seed, ops=ops)
    compare(session, lines, result)
    return result
