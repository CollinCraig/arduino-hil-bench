# arduino-hil-bench

[![CI](https://github.com/CollinCraig/arduino-hil-bench/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/arduino-hil-bench/actions/workflows/ci.yml)

A physical USB-C **MAVLink v1 MCU/IMU telemetry and command-validation bench** built on an **Arduino UNO R4 WiFi** (Renesas RA4M1) and **Adafruit LSM6DSOX 6-DoF IMU**, paired with a Python fail-closed safety gate, SHA-256 hash-chained audit logger, terminal HUD, and an offline `VirtualMavlinkBench` for CI.

> **Scope & Honesty Note:** This is an open-loop physical microcontroller + IMU telemetry and command-validation bench, not a closed-loop flight-controller HIL simulator with plant dynamics, and it has not flown on an aircraft. GitHub Actions CI runs offline tests against `VirtualMavlinkBench` plus SHA-256 audit-chain verification on the recorded bench logs; hardware-in-the-loop serial runs require physical bench hardware.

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

- **Firmware (`firmware/hil_bench/hil_bench.ino`):** Uses built-in `Wire.h`, `Servo.h`, and `Arduino_LED_Matrix.h` only (zero third-party runtime dependencies). Speaks MAVLink v1 (`0xFE`, `115200` baud, ArduPilot Quadrotor framing; v1 keeps packet overhead minimal on an embedded MCU without signing/extension overhead).
- **Host stack (`src/hil_bridge/`):** Enforces battery cutoff (`< 14.00 V`), attitude tilt bounds (`+/- 35 deg`), servo envelope (`[15, 165] deg`), finite-input checks (`NaN`/`inf` rejected pre-TX), hardware watchdog state, and append-only SHA-256 audit logging.

## Three Physical Hardware Faults Found & Fixed

### 1. Why Opening the Serial Port Reset the Board (1200-Baud BOSSA DFU Touch)
Opening the UNO R4 WiFi with `pymavlink.mavutil.mavlink_connection(..., baud=115200)` unexpectedly kicked the board into BOSSA DFU bootloader mode because `mavutil.mavserial` touches the port at `1200` baud during setup. `SerialMavlinkTransport` bypasses `mavutil.mavserial`, opens `pyserial` directly at `115200` baud, and feeds raw bytes into `pymavlink.dialects.v10.ardupilotmega.MAVLink` cleanly without triggering bootloader reset.

### 2. Renesas RA4M1 I2C Bus Hang (Repeated-Start Workaround)
Standard library register reads using I2C repeated-start conditions hung the UNO R4 WiFi I2C bus during continuous IMU polling. Replacing library reads with direct `TwoWire` `100 kHz` register transactions using explicit STOP conditions (`endTransmission(true)`) eliminated the hang and auto-probes both `Wire` (`A4`/`A5`) and `Wire1` (Qwiic) at `0x6A` / `0x6B`.

### 3. UNO R4 WiFi USB-Bridge TX FIFO Overrun
Back-to-back MAVLink telemetry bursts overran the UNO R4 WiFi ESP32-S3 USB-serial bridge TX FIFO, corrupting frames on the host parser. Adding non-blocking `6 ms` inter-packet TX pacing eliminated framing errors during live `115200`-baud verification runs (`scripts/live_hardware_test.py` asserts `BAD_DATA == 0` over each live capture window).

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

## Quickstart

```bash
# Install editable package + pytest
pip install -e . pytest

# Run offline VirtualMavlinkBench suite (15 tests, no hardware needed)
pytest -v

# Verify SHA-256 hash chains on committed hardware logs
python scripts/verify_audit_chain.py

# Run live hardware test suite (replace COM3 with /dev/ttyACM0 on Linux or /dev/cu.usbmodem* on macOS)
python scripts/live_hardware_test.py --port COM3

# Run live terminal HUD on hardware or offline simulator
python -m hil_bridge.hud --port COM3
python -m hil_bridge.hud --sim
python -m hil_bridge.hud --sim --demo
```

See [WIRING-GUIDE.md](WIRING-GUIDE.md) for the pin map, BOM, and `arduino-cli` flash instructions.

## Hardware BOM & Environment Notes

- **MCU:** Arduino UNO R4 WiFi (`arduino:renesas_uno:unor4wifi`)
- **IMU:** Adafruit LSM6DSOX 6-DoF IMU (I2C `0x6A` / `0x6B`)
- **Peripherals:** 10k potentiometer (`A0`), momentary E-Stop button (`D2`), SG90 micro servo (`D10`), status LEDs with `680 ohm` current-limiting resistors (`D8`, `D9` to respect the RA4M1 8 mA per-pin sink/source limit)
- **Host:** Python 3.10+, `pyserial`, `pymavlink` (tested on Windows 11 with `COM3`; Linux/macOS serial device paths supported via `--port`)

## License

MIT License. See [LICENSE](LICENSE).
