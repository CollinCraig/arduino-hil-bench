# Wiring Guide: Native MAVLink v1 Arduino UNO R4 WiFi + LSM6DSOX Bench

Wire a 5 V USB-C **native MAVLink v1** telemetry and command-validation bench on an **Arduino UNO R4 WiFi** (`arduino:renesas_uno:unor4wifi`) and **Adafruit LSM6DSOX 6-DoF IMU**. The firmware speaks standard MAVLink v1 (`0xFE`, ArduPilot Quadrotor, `115200` baud), so `pymavlink`, `hil_bridge`, and Mission Planner can parse telemetry directly over USB serial.

## 1. Native MAVLink v1 Messages Supported

**Outbound (UNO R4 WiFi -> Host):**
- `HEARTBEAT` (`id=0`, `2 Hz`): arming flag (`MAV_MODE_FLAG_SAFETY_ARMED`), `custom_mode` (`0` normal, `98` watchdog, `99` E-Stop), `MAV_STATE_*`.
- `SYS_STATUS` (`id=1`, `5 Hz`): `voltage_battery` (mV from `A0` pot, `12.80..16.80 V`) and IMU health bitmask.
- `ATTITUDE` (`id=30`, `20 Hz`): 100 Hz complementary-filtered roll/pitch/yaw from the LSM6DSOX.
- `SCALED_IMU` (`id=26`, `10 Hz`): peak-held accel (mg) and gyro (mrad/s) for shock/vibration cutoff detection.
- `SERVO_OUTPUT_RAW` (`id=36`, `10 Hz`): servo PWM (`1000..2000 us` mapped to `0..180 deg`, `1000 us` = `0 deg` safe neutral).
- `COMMAND_ACK` (`id=77`) and `STATUSTEXT` (`id=253`): command acknowledgments and fault/diagnostic alerts (`ESTOP LATCHED`, `WATCHDOG SAFE`, `DIAG bus=...`).

**Inbound (Host -> UNO R4 WiFi):**
- `HEARTBEAT` (`id=0`): host keepalive refreshing the `1500 ms` autonomous hardware watchdog. Only a CRC-valid `HEARTBEAT` (9 payload bytes) or `COMMAND_LONG` (33 payload bytes) counts as host activity; malformed and foreign frames do not.
- `COMMAND_LONG` (`id=76`). Every well-formed command is answered with a `COMMAND_ACK` (`ACCEPTED`, `DENIED`, or `UNSUPPORTED` for an unknown command). `param1` must be exactly `1` or `0` where listed; any other value, including `NaN` and infinity, is `DENIED` with no state change:
  - `MAV_CMD_COMPONENT_ARM_DISARM (400)`: `param1=1` ARM, `param1=0` DISARM (`0 deg` / `1000 us`).
  - `MAV_CMD_DO_SET_SERVO (183)`: `param1=1` (ch 1), `param2=1000..2000 us` (finite; values outside the range are clamped). Denied while disarmed, E-Stop latched or watchdog tripped.
  - `MAV_CMD_DO_FLIGHTTERMINATION (185)`: `param1=1` latch E-Stop, `param1=0` reset E-Stop (succeeds only when `D2` is released `HIGH`; the bench stays disarmed afterwards). The Python host sends the reset only with operator confirmation (`reset_estop(operator_confirmed=True)`, HUD `--operator`).
  - `MAV_CMD_REQUEST_MESSAGE (512)`: `COMMAND_ACK ACCEPTED`, then a `STATUSTEXT` diagnostic dump (`bus`, `addr`, raw `A0`, `D2`).

The parser, these command rules and the safety state are in `firmware/hil_bench/hil_core.h`. `hil-bench parity` compiles that file on a PC and compares it with `VirtualMavlinkBench` (see the README).

## 2. Pin Map (Shield-Compatible 1-to-1)

| UNO R4 WiFi Pin | Component | Wiring | Behavior |
| :--- | :--- | :--- | :--- |
| `3.3V` / `GND` / `A4 (SDA)` / `A5 (SCL)` *(or Qwiic `Wire1`)* | Adafruit LSM6DSOX 6-DoF IMU | `3.3V`, `GND`, `SDA -> A4`, `SCL -> A5` (or Qwiic) | Direct STOP-safe `100 kHz` I2C (`+-4g`, `+-500 dps`). Cutoff at `|roll| > 35 deg`, `|pitch| > 35 deg`, `accel > 2.20 g`, `gyro > 250 dps`, or mid-run I2C drop. |
| `D2` | E-Stop pushbutton | `D2` to `GND` (`INPUT_PULLUP`) | Hardware interrupt latch. Snaps servo to `0 deg` (`1000 us`), turns Red LED solid, draws bordered `X` on 12x8 matrix, emits `STATUSTEXT`. |
| `A0` | 10k potentiometer | Outer legs to `5V` and `GND`; wiper to `A0` | Maps 10-bit ADC (`0..1023`) to `SYS_STATUS.voltage_battery` (`12.80..16.80 V`). Cutoff `< 14.00 V`. |
| `D10` | SG90 micro servo | Signal to `D10`, `5V`, `GND` | Driven by `MAV_CMD_DO_SET_SERVO` (`15..165 deg` host envelope, `0 deg` / `1000 us` safe neutral). |
| `D8` (+ `D13`) | Red fault LED | `D8 -> 680 ohm -> LED (+) -> (-) -> GND` | Solid = E-Stop latched or tilt/shock fault. Blinking (`250 ms`) = `1500 ms` watchdog timeout. |
| `D9` | Green armed LED | `D9 -> 680 ohm -> LED (+) -> (-) -> GND` | Solid = armed and healthy. OFF = disarmed or faulted. |
| Built-in 12x8 Matrix | UNO R4 WiFi LED Matrix | Built-in | Shows `OK` (armed), level bar (standby), `TILT`, `WDT`, or bordered `X` (E-Stop). |

> **UNO R4 WiFi + `pymavlink` note:** Do not open the UNO R4 WiFi via `pymavlink.mavutil.mavlink_connection(..., baud=115200)`, because `mavutil.mavserial` opens at `1200` baud first and resets the UNO R4 into BOSSA DFU mode. Open directly at `115200` baud (`SerialMavlinkTransport`) and feed bytes into `pymavlink.dialects.v10.ardupilotmega.MAVLink`.

> **Power check:** Verify `3.3V` and `5V` rails to `GND` with a multimeter before connecting peripherals. Add a `100 uF` decoupling capacitor across `5V` and `GND` if rapid SG90 sweeps dip the USB rail.

## 3. Compile, Flash & Run

```bash
# Compile & upload native MAVLink v1 firmware (replace COM3 with /dev/ttyACM0 on Linux)
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi firmware/hil_bench
arduino-cli upload -p COM3 --fqbn arduino:renesas_uno:unor4wifi firmware/hil_bench

# Check the firmware core on the PC before flashing (needs gcc or clang)
hil-bench parity

# Run automated live hardware verification (writes a new audit log; the recorded ones stay as they are)
python scripts/live_hardware_test.py --port COM3 --audit-log logs/my_live_run.jsonl

# Launch live terminal HUD or offline VirtualMavlinkBench simulator
# (add --operator when a person is at the bench and may clear the E-Stop latch with [r])
python -m hil_bridge.hud --port COM3
python -m hil_bridge.hud --sim
python -m hil_bridge.hud --sim --demo
```
