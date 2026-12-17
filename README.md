# arduino-hil-bench

[![CI](https://github.com/CollinCraig/arduino-hil-bench/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/arduino-hil-bench/actions/workflows/ci.yml)

![arduino-hil-bench hardware, fail-closed safety gate, and PC parity overview](docs/assets/arduino-hil-bench-preview.png)

A physical USB-C **MAVLink v1 MCU/IMU telemetry and command-validation bench** built on an **Arduino UNO R4 WiFi** (Renesas RA4M1) and **Adafruit LSM6DSOX 6-DoF IMU**, paired with a Python fail-closed safety gate, SHA-256 hash-chained audit logger, terminal HUD, an offline `VirtualMavlinkBench` for CI, and a parity test that compiles the firmware's own C core on a PC and compares it step by step with that virtual bench.

> **Scope & Honesty Note:** This is an open-loop physical microcontroller + IMU telemetry and command-validation bench, not a closed-loop flight-controller HIL simulator with plant dynamics, and it has not flown on an aircraft. GitHub Actions CI runs offline tests against `VirtualMavlinkBench`, the firmware parity test (the core in `hil_core.h` built with gcc), and SHA-256 audit-chain verification on the recorded bench logs; hardware-in-the-loop serial runs require physical bench hardware. The recorded logs under `logs/` were captured with firmware 0.1.0. The 0.2.0 firmware compiles for the UNO R4 WiFi and its core passes the parity test, but it has not yet been flashed and re-run on the physical bench.

## Hardware & Protocol Architecture

```text
+-----------------------------------+      USB-C Serial (115200 baud)      +------------------------------------+
|  Arduino UNO R4 WiFi (RA4M1)      | <==== Native MAVLink v1 (0xFE) ====> |  Python Host (hil_bridge)          |
|  - LSM6DSOX 6-DoF IMU (100kHz I2C)|      HEARTBEAT, SYS_STATUS,          |  - SerialMavlinkTransport (no 1200)|
|  - A0 10k pot (4S voltage sim)    |      ATTITUDE, SCALED_IMU,           |  - Fail-closed SafetyGate          |
|  - D2 hardware E-Stop IRQ latch   |      SERVO_OUTPUT_RAW,               |  - SHA-256 hash-chained JSONL log  |
|  - D10 SG90 servo + 1500ms WDT    |      COMMAND_ACK, STATUSTEXT         |  - Live terminal HUD / offline sim |
+-----------------------------------+                                      +------------------------------------+
```

- **Firmware (`firmware/hil_bench/`):** `hil_bench.ino` is the Arduino side (pins, IMU, LEDs, matrix, timing). The MAVLink v1 frame parser, the command rules and the safety state live in `hil_core.h`, plain C99/C++11 with no Arduino dependency, so the file the board runs is the file the PC parity test runs. Uses built-in `Wire.h`, `Servo.h`, and `Arduino_LED_Matrix.h` only (zero third-party runtime dependencies). Speaks MAVLink v1 (`0xFE`, `115200` baud, ArduPilot Quadrotor framing; v1 keeps packet overhead minimal on an embedded MCU without signing/extension overhead).
- **Host stack (`src/hil_bridge/`):** Enforces battery cutoff (`< 14.00 V`), attitude tilt bounds (`+/- 35 deg`), servo envelope (`[15, 165] deg`), finite-input checks (`NaN`/`inf` rejected pre-TX), per-message telemetry freshness, hardware watchdog state, and append-only SHA-256 audit logging.

## Three Physical Hardware Faults Found & Fixed

### 1. Why Opening the Serial Port Reset the Board (1200-Baud BOSSA DFU Touch)
Opening the UNO R4 WiFi with `pymavlink.mavutil.mavlink_connection(..., baud=115200)` unexpectedly kicked the board into BOSSA DFU bootloader mode because `mavutil.mavserial` touches the port at `1200` baud during setup. `SerialMavlinkTransport` bypasses `mavutil.mavserial`, opens `pyserial` directly at `115200` baud, and feeds raw bytes into `pymavlink.dialects.v10.ardupilotmega.MAVLink` cleanly without triggering bootloader reset.

### 2. Renesas RA4M1 I2C Bus Hang (Repeated-Start Workaround)
Standard library register reads using I2C repeated-start conditions hung the UNO R4 WiFi I2C bus during continuous IMU polling. Replacing library reads with direct `TwoWire` `100 kHz` register transactions using explicit STOP conditions (`endTransmission(true)`) eliminated the hang and auto-probes both `Wire` (`A4`/`A5`) and `Wire1` (Qwiic) at `0x6A` / `0x6B`.

### 3. UNO R4 WiFi USB-Bridge TX FIFO Overrun
Back-to-back MAVLink telemetry bursts overran the UNO R4 WiFi ESP32-S3 USB-serial bridge TX FIFO, corrupting frames on the host parser. Adding non-blocking `6 ms` inter-packet TX pacing eliminated framing errors during live `115200`-baud verification runs (`scripts/live_hardware_test.py` asserts `BAD_DATA == 0` over each live capture window).

## Fail-Closed Rules Added in 0.2.0

| Rule | What it does |
| :--- | :--- |
| **Blind host stops feeding the watchdog** | When telemetry goes stale, turns corrupt, or never arrives after connect, the host sends one `DISARM`, then withholds `HEARTBEAT` and every other command (heartbeat hold). With nothing left to refresh it, the firmware's `1500 ms` watchdog trips on its own, even if that `DISARM` was lost. Heartbeats resume only once fresh, valid telemetry is back. Before 0.2.0 the host kept sending heartbeats while blind, so the watchdog never fired. |
| **Freshness per message** | A command needs a recent `HEARTBEAT` (armed, E-Stop and watchdog state, `1250 ms`), `SYS_STATUS` (battery, `600 ms`), `ATTITUDE` and `SCALED_IMU` (`500 ms`). A fresh `ATTITUDE` on top of old E-Stop or battery state no longer passes. |
| **Exact `param1`, finite values only** | Firmware and virtual bench accept `param1` of exactly `1` or `0` for `ARM_DISARM` and `DO_FLIGHTTERMINATION` and answer anything else, including `NaN` and infinity, with `COMMAND_ACK DENIED` and no state change. `DO_SET_SERVO` needs `param1 == 1` and a finite PWM. The host encoder refuses to pack a non-finite parameter at all. |
| **E-Stop reset needs a person** | `reset_estop()` is refused before any byte is sent unless the caller passes `operator_confirmed=True`. The HUD `[r]` key works only with `--operator`. The firmware still refuses the reset while the button is held. |
| **Every command is answered** | Each well-formed `COMMAND_LONG` gets a `COMMAND_ACK`, including the E-Stop reset and `DIAG` (which had none), and `UNSUPPORTED` for unknown commands. Only a well-formed, CRC-valid `HEARTBEAT` or `COMMAND_LONG` counts as host activity for the watchdog. |
| **Audit log survives bad input and power loss** | `NaN` and infinity are written as `null`, never as a non-standard JSON token. A line cut off by a crash is moved to `<log>.torn` and recorded in the chain; a log with a damaged entry is refused instead of extended. Appends are serialized across processes with a file lock. `--expect-tip` and `--min-entries` catch a log whose end was cut off, which a chain check alone cannot see. |

## Firmware Parity Test (Host-Compiled)

`VirtualMavlinkBench` is only useful in CI if it behaves like the firmware. The parity test checks that on every run:

1. `firmware/host_test/hil_core_harness.c` includes the same `hil_core.h` the sketch uses and is built on the PC (`gcc -std=c99 -Wall -Wextra -Werror`, and again as C++11, the language the sketch is compiled in).
2. `hil_bridge.parity` generates a seeded script: every command with every edge value of `param1` in every safety state, the watchdog at `1499` and `1500 ms`, every PWM value from `990` to `2010 us`, frames with flipped bits, wrong lengths and foreign ids, random noise, E-Stop presses and clock steps across the 32-bit `millis()` rollover.
3. The same script is applied to the compiled core and to `VirtualMavlinkBench`. After every step the test compares the `COMMAND_ACK` and `STATUSTEXT` payloads, the armed, E-Stop and watchdog state, the servo angle, the frame counters, and the `HEARTBEAT`, `SYS_STATUS` and `SERVO_OUTPUT_RAW` payloads.
4. Every frame the C core writes is also decoded by `pymavlink`, which checks its framing and CRC.

```bash
hil-bench parity            # four seeds, C99 build
hil-bench parity --cxx      # the same, built as C++11
```

The test suite also plants nine firmware bugs in a scratch copy of `hil_core.h` (for example: `NaN` arms the bench, the reset sends no ACK, the watchdog trips one millisecond late, a malformed frame feeds the watchdog) and requires the parity run to catch each one. The compiler is `cc`, `gcc` or `clang` from the `PATH`; on Windows without one, `gcc` inside WSL is used. With no compiler the result is exit code `4` (nothing checked), never a pass.

What it does not cover: the Arduino side of the sketch (IMU driver, pin timing, the interrupt, LED matrix) and the electrical behaviour of the board. Those still need the physical bench.

## Command Line (`hil-bench`)

| Command | Purpose |
| :--- | :--- |
| `hil-bench selftest` | 17 offline checks with stable ids against the virtual bench (a few seconds, no hardware). |
| `hil-bench verify-audit [LOG...] [--expect-tip SHA256] [--min-entries N]` | Verify hash-chained audit logs. With no arguments: the two recorded logs. |
| `hil-bench parity [--seed N] [--ops N] [--cxx]` | Firmware core against the virtual bench. |
| `hil-bench version` | Version, protocol, result schemas and exit codes. |

Every command takes `--json` and then prints exactly one JSON object on stdout:

```json
{"schema": "hil-bench.verify-audit/1", "ok": true, "exit_code": 0, "data": {"logs": []}, "error": null}
```

| Exit code | Meaning |
| :--- | :--- |
| `0` | The check ran and passed. |
| `1` | A check ran and found a fault (invalid audit chain, parity mismatch, failed self-test). |
| `2` | Bad arguments or unusable input (missing file, no firmware sources). |
| `3` | The tool itself failed (harness build error, unexpected exception). |
| `4` | Nothing could be checked (no C compiler, an empty log, no telemetry). |

`python -m hil_bridge ...` is the same program, and `python -m hil_bridge.hud --sim --once --json` prints one HUD frame as JSON.

## Hardware Proof Receipt (Recorded Bench Logs)

Three separate physical bench captures from December 4, 2026 (Windows host, `COM3` at `115200` baud) are committed byte-identical under `logs/`:

1. **`logs/baseline_imu_mavlink_horizon_15s.csv`** (300 physical IMU telemetry samples over 15 seconds from the live LSM6DSOX).
2. **`logs/live_mavlink_audit.jsonl`** (16 SHA-256 hash-chained entries from a live `scripts/live_hardware_test.py` MAVLink v1 run: **4 `ALLOW`**, **6 scripted `DENY`** rejections catching low battery, attitude tilt, out-of-bounds servo targets `200`/`-5`, and non-finite `NaN`/`inf` targets before serial TX, **3 `FAULT`**, **3 `STATE`** including autonomous `WATCHDOG SAFE: HOST TIMEOUT 1500MS`).
3. **`logs/live_hardware_audit.jsonl`** (9 SHA-256 hash-chained entries from a separate serial protocol test run, including a rejected corrupt serial frame):

```json
{"code":"BAD_FRAME","command":"RX","decision":"FAULT","entry_hash":"974b9d8401904bdeaf644a26efe870499df617a91d4dab2577f3bcfe591ecc0d","event_type":"PROTOCOL","prev_hash":"31c7fa769781d4246362d3f1a750586a8c19a2dd3498648f62efe98552d3b8c4","reason":"Rejected corrupt serial frame: checksum mismatch: expected CF, computed AF","seq":2,"telemetry":null,"ts_utc":"2026-12-04T21:43:33.388+00:00"}
```

Verify both recorded audit chains and run the full offline suite in one command:

```bash
pytest -v && python scripts/verify_audit_chain.py
```

These logs are the 0.1.0 firmware's record and stay byte-identical: the test suite and CI pin their entry counts and final hashes. `scripts/live_hardware_test.py` rewrites `logs/live_mavlink_audit.jsonl` by default, so record a new run with `--audit-log` pointing at a new file.

## Quickstart

```bash
# Install editable package + pytest and ruff
pip install -e ".[dev]"

# Run the offline suite (138 tests, no hardware needed; the parity tests need a C compiler)
pytest -v

# Self-test, firmware parity and lint
hil-bench selftest
hil-bench parity
ruff check .

# Verify SHA-256 hash chains on committed hardware logs
python scripts/verify_audit_chain.py

# Run live hardware test suite (replace COM3 with /dev/ttyACM0 on Linux or /dev/cu.usbmodem* on macOS)
python scripts/live_hardware_test.py --port COM3 --audit-log logs/my_live_run.jsonl

# Run live terminal HUD on hardware or offline simulator
python -m hil_bridge.hud --port COM3
python -m hil_bridge.hud --port COM3 --operator   # a person is at the bench: [r] may clear the E-Stop latch
python -m hil_bridge.hud --sim
python -m hil_bridge.hud --sim --demo
```

See [WIRING-GUIDE.md](WIRING-GUIDE.md) for the pin map, BOM, and `arduino-cli` flash instructions.

## Hardware BOM & Environment Notes

- **MCU:** Arduino UNO R4 WiFi (`arduino:renesas_uno:unor4wifi`)
- **IMU:** Adafruit LSM6DSOX 6-DoF IMU (I2C `0x6A` / `0x6B`)
- **Peripherals:** 10k potentiometer (`A0`), momentary E-Stop button (`D2`), SG90 micro servo (`D10`), status LEDs with `680 ohm` current-limiting resistors (`D8`, `D9` to respect the RA4M1 8 mA per-pin sink/source limit)
- **Host:** Python 3.11+, `pyserial`, `pymavlink` (tested on Windows 11 with `COM3`; Linux/macOS serial device paths supported via `--port`). The parity test needs a C compiler (`gcc` or `clang`; on Windows, `gcc` inside WSL).

## License

MIT License. See [LICENSE](LICENSE).
