/*
 * sitl-mcp-guard Native MAVLink v1 Physical HIL Safety Bench Firmware
 * Target: Arduino UNO R4 WiFi (arduino:renesas_uno:unor4wifi, Renesas RA4M1)
 * Dependencies: Built-in Wire.h, Servo.h, and Arduino_LED_Matrix.h only
 *
 * The MAVLink v1 frame parser, the command logic and the safety state live in hil_core.h.
 * That file has no Arduino dependency: firmware/host_test/hil_core_harness.c compiles it on
 * a PC, and the test suite compares it with the Python VirtualMavlinkBench. This sketch
 * owns the hardware: pins, servo, IMU, LEDs, and the paced telemetry sender.
 *
 * 100% Real MAVLink v1 Wire Protocol (115200 baud, sysid=1, compid=1, ArduPilot Quadrotor):
 *  Outbound telemetry (compatible with pymavlink, sitl-mcp-guard, and Mission Planner):
 *   - HEARTBEAT (id 0, 2 Hz): arming flag, custom_mode, MAV_STATE_ACTIVE/STANDBY/CRITICAL/EMERGENCY
 *   - SYS_STATUS (id 1, 5 Hz): 4S LiPo voltage_battery (mV) from A0 pot + IMU health bitmask
 *   - SCALED_IMU (id 26, 10 Hz): peak-held accel (mg) and gyro (mrad/s) for shock/vib detection
 *   - ATTITUDE (id 30, 20 Hz): real 100 Hz complementary-filtered roll/pitch/yaw from LSM6DSOX
 *   - SERVO_OUTPUT_RAW (id 36, 10 Hz): live physical servo PWM (1000..2000 us -> 0..180 deg)
 *   - COMMAND_ACK (id 77): accept/deny ack for every well-formed COMMAND_LONG
 *   - STATUSTEXT (id 253): live alerts on E-Stop latch, watchdog timeout, reset, and DIAG
 *
 *  Inbound MAVLink v1 commands (X.25 CRC-16 + CRC_EXTRA verified):
 *   - HEARTBEAT (id 0): host keepalive refreshing 1500 ms hardware watchdog
 *   - COMMAND_LONG (id 76), param1 must be exactly the value shown, anything else
 *     (including NaN and infinity) is answered with MAV_RESULT_DENIED:
 *       * MAV_CMD_COMPONENT_ARM_DISARM (400): param1=1 ARM, param1=0 DISARM (0 deg)
 *       * MAV_CMD_DO_SET_SERVO (183): param1=1 (ch1), param2=PWM us (1000..2000)
 *       * MAV_CMD_DO_FLIGHTTERMINATION (185): param1=1 latch E-Stop, param1=0 RESET_ESTOP (if D2 HIGH)
 *       * MAV_CMD_REQUEST_MESSAGE (512): emit STATUSTEXT DIAG (I2C bus, addr, raw A0, D2)
 *
 * Hardware notes:
 *  - Direct TwoWire register reads with explicit STOP (endTransmission(true)) at 100 kHz
 *    avoid the UNO R4 repeated-start freeze seen with Adafruit_LSM6DS.
 *  - Auto-probes Wire (A4/A5 STEMMA QT) then Wire1 (UNO R4 Qwiic) at 0x6A and 0x6B.
 *  - Shield-compatible pinout: D2 E-Stop, A0 10k pot, D10 SG90 servo, D8/D9 LEDs, 12x8 Matrix.
 */

#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#include "hil_core.h"

/* ===================== Feature & Board Toggles ===================== */
#define ENABLE_LSM6DSOX       1       // Set 0 to disable I2C IMU polling completely
#define LSM6DSOX_BUS_MODE     0       // 0 = AUTO (Wire A4/A5 then Wire1 Qwiic), 1 = Wire, 2 = Wire1
#define ENABLE_LED_MATRIX     1       // Built-in 12x8 LED matrix on UNO R4 WiFi

#if ENABLE_LED_MATRIX && defined(ARDUINO_UNOR4_WIFI)
  #include "Arduino_LED_Matrix.h"
  #define USE_R4_LED_MATRIX 1
#else
  #define USE_R4_LED_MATRIX 0
#endif

/* ===================== Configurable Pin Map ===================== */
#define PIN_ESTOP             2       // Pushbutton to GND (INPUT_PULLUP, active-low, IRQ)
#define PIN_POT_BATT          A0      // 10k potentiometer wiper (4S LiPo 12.80 V .. 16.80 V)
#define PIN_LED_RED           8       // Red fault LED (mirrored on LED_BUILTIN D13)
#define PIN_LED_GREEN         9       // Green armed/healthy LED
#define PIN_SERVO             10      // SG90 micro servo signal pin

/* ===================== Timing & Safety Constants ===================== */
#define SERIAL_BAUD           115200UL
#define IMU_SAMPLE_PERIOD_US  10000UL // 100 Hz complementary filter & shock sampling
#define IMU_RETRY_PERIOD_MS   500UL
#define ATTITUDE_PERIOD_MS    50UL    // 20 Hz ATTITUDE (smooth Mission Planner horizon)
#define SCALED_IMU_PERIOD_MS  100UL   // 10 Hz SCALED_IMU
#define SYS_STATUS_PERIOD_MS  200UL   // 5 Hz SYS_STATUS
#define LED_BLINK_PERIOD_MS   250UL
#define TX_PACE_MS            6UL     // Inter-packet gap, see loop()

#define TILT_WARN_DEG         35.0f
#define SHOCK_ACCEL_G         2.20f
#define SHOCK_GYRO_DPS        250.0f

/* ===================== MAVLink v1 Messages Encoded Here ===================== */
// Every other message id, CRC_EXTRA and command constant is in hil_core.h.
static const uint8_t MSG_ID_SCALED_IMU    = 26;
static const uint8_t MSG_ID_ATTITUDE      = 30;
static const uint8_t CRC_EXTRA_SCALED_IMU = 170;
static const uint8_t CRC_EXTRA_ATTITUDE   = 39;

/* ===================== LSM6DSOX Registers & Scales ===================== */
static const uint8_t LSM6DSOX_ADDR_PRIMARY = 0x6A;
static const uint8_t LSM6DSOX_ADDR_ALT     = 0x6B;
static const uint8_t REG_WHO_AM_I          = 0x0F; // Expect 0x6C
static const uint8_t REG_CTRL1_XL          = 0x10; // 0x48 -> 104 Hz, +-4g (0.122 mg/LSB)
static const uint8_t REG_CTRL2_G           = 0x11; // 0x44 -> 104 Hz, +-500 dps (17.50 mdps/LSB)
static const uint8_t REG_CTRL3_C           = 0x12; // 0x44 -> BDU=1, IF_INC=1
static const uint8_t REG_OUTX_L_G          = 0x22; // 12 bytes: Gx,Gy,Gz,Ax,Ay,Az

static const float ACC_SCALE_G     = 0.000122f;
static const float GYRO_SCALE_RAD  = 0.01750f * (3.14159265f / 180.0f);
static const float RAD_TO_DEG_F    = 57.2957795f;
static const float COMP_ALPHA      = 0.96f;

/* ===================== Runtime State ===================== */
static Servo actuatorServo;

#if USE_R4_LED_MATRIX
static ArduinoLEDMatrix ledMatrix;
static uint8_t lastMatrixMode = 0xFF;
#endif

// Safety state (armed, E-Stop latch, watchdog, servo angle), RX parser and TX sequence.
static hil_core_t core;

static volatile bool estopIrqFlag = false;

static TwoWire *activeWire = NULL;
static uint8_t activeImuAddr = LSM6DSOX_ADDR_PRIMARY;
static bool imuOk = false;
static bool filterSeeded = false;

static float rollRad = 0.0f;
static float pitchRad = 0.0f;
static float yawRad = 0.0f;
static float gxRad = 0.0f, gyRad = 0.0f, gzRad = 0.0f;
static float axG = 0.0f, ayG = 0.0f, azG = 0.0f;

static float latestAccelG = 0.0f;
static float latestGyroDps = 0.0f;
static float peakAxG = 0.0f, peakAyG = 0.0f, peakAzG = 0.0f;
static float peakAccelDev = -1.0f;
static float peakGxRad = 0.0f, peakGyRad = 0.0f, peakGzRad = 0.0f;
static float peakGyroMag = -1.0f;

static unsigned long lastImuUs = 0;
static unsigned long lastImuRetryMs = 0;
static unsigned long lastAttMs = 0;
static unsigned long lastScaledImuMs = 0;
static unsigned long lastSysStatusMs = 0;
static unsigned long lastLedToggleMs = 0;
static bool blinkState = false;

/* ===================== Telemetry Encoded By The Sketch ===================== */
static int16_t clampInt16(long v) {
  if (v > 32767L) return 32767;
  if (v < -32768L) return -32768;
  return (int16_t)v;
}

static void sendScaledImu(uint32_t bootMs) {
  float txAx = imuOk ? ((peakAccelDev >= 0.0f) ? peakAxG : axG) : 0.0f;
  float txAy = imuOk ? ((peakAccelDev >= 0.0f) ? peakAyG : ayG) : 0.0f;
  float txAz = imuOk ? ((peakAccelDev >= 0.0f) ? peakAzG : azG) : 0.0f;
  float txGx = imuOk ? ((peakGyroMag >= 0.0f) ? peakGxRad : gxRad) : 0.0f;
  float txGy = imuOk ? ((peakGyroMag >= 0.0f) ? peakGyRad : gyRad) : 0.0f;
  float txGz = imuOk ? ((peakGyroMag >= 0.0f) ? peakGzRad : gzRad) : 0.0f;

  peakAccelDev = -1.0f;
  peakGyroMag = -1.0f;

  int16_t xacc = clampInt16(lroundf(txAx * 1000.0f));
  int16_t yacc = clampInt16(lroundf(txAy * 1000.0f));
  int16_t zacc = clampInt16(lroundf(txAz * 1000.0f));
  int16_t xgyro = clampInt16(lroundf(txGx * 1000.0f));
  int16_t ygyro = clampInt16(lroundf(txGy * 1000.0f));
  int16_t zgyro = clampInt16(lroundf(txGz * 1000.0f));
  int16_t zmag = 0;

  uint8_t buf[22];
  memcpy(buf + 0,  &bootMs, 4);
  memcpy(buf + 4,  &xacc, 2);
  memcpy(buf + 6,  &yacc, 2);
  memcpy(buf + 8,  &zacc, 2);
  memcpy(buf + 10, &xgyro, 2);
  memcpy(buf + 12, &ygyro, 2);
  memcpy(buf + 14, &zgyro, 2);
  memcpy(buf + 16, &zmag, 2);
  memcpy(buf + 18, &zmag, 2);
  memcpy(buf + 20, &zmag, 2);
  hil_core_send_frame(&core, MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU, buf, 22);
}

static void sendAttitude(uint32_t bootMs) {
  float r = imuOk ? rollRad : 0.0f;
  float p = imuOk ? pitchRad : 0.0f;
  float y = imuOk ? yawRad : 0.0f;
  float rs = imuOk ? gxRad : 0.0f;
  float ps = imuOk ? gyRad : 0.0f;
  float ys = imuOk ? gzRad : 0.0f;

  uint8_t buf[28];
  memcpy(buf + 0,  &bootMs, 4);
  memcpy(buf + 4,  &r, 4);
  memcpy(buf + 8,  &p, 4);
  memcpy(buf + 12, &y, 4);
  memcpy(buf + 16, &rs, 4);
  memcpy(buf + 20, &ps, 4);
  memcpy(buf + 24, &ys, 4);
  hil_core_send_frame(&core, MSG_ID_ATTITUDE, CRC_EXTRA_ATTITUDE, buf, 28);
}

/* ===================== 12x8 LED Matrix Bitmaps ===================== */
#if USE_R4_LED_MATRIX
enum MatrixMode : uint8_t {
  MATRIX_IDLE = 0,
  MATRIX_OK   = 1,
  MATRIX_TILT = 2,
  MATRIX_WDT  = 3,
  MATRIX_STOP = 4
};

static void drawMatrixRows(const char *rows[8]) {
  uint8_t bitmap[8][12];
  for (int r = 0; r < 8; ++r) {
    for (int c = 0; c < 12; ++c) {
      bitmap[r][c] = (rows[r][c] == '#') ? 1 : 0;
    }
  }
  ledMatrix.renderBitmap(bitmap, 8, 12);
}

static unsigned long lastHorizonMs = 0;

static void renderHorizonMatrix(float roll, float pitch, bool showArmedCorner) {
  uint8_t bitmap[8][12];
  memset(bitmap, 0, sizeof(bitmap));
  float slope = tanf(constrain(roll, -1.1f, 1.1f));
  float pitchOffset = constrain(pitch * 3.5f, -3.5f, 3.5f);
  for (int x = 0; x < 12; ++x) {
    float fx = (float)x - 5.5f;
    int y = (int)roundf(3.5f + pitchOffset + slope * fx * 0.55f);
    if (y >= 0 && y < 8) {
      bitmap[y][x] = 1;
    }
  }
  if (showArmedCorner) {
    bitmap[0][0] = 1;
    bitmap[0][11] = 1;
  }
  ledMatrix.renderBitmap(bitmap, 8, 12);
}

static void updateLedMatrix(bool tiltFault, unsigned long nowMs) {
  uint8_t mode = MATRIX_IDLE;
  if (core.estop_latched) {
    mode = MATRIX_STOP;
  } else if (core.watchdog_tripped) {
    mode = MATRIX_WDT;
  } else if (tiltFault) {
    mode = MATRIX_TILT;
  } else if (core.armed) {
    mode = MATRIX_OK;
  }

  // When healthy and LSM6DSOX is live, render Collin's live 20 Hz tilting artificial horizon
  if ((mode == MATRIX_OK || mode == MATRIX_IDLE) && imuOk) {
    if (lastMatrixMode != mode || (nowMs - lastHorizonMs >= ATTITUDE_PERIOD_MS)) {
      lastMatrixMode = mode;
      lastHorizonMs = nowMs;
      renderHorizonMatrix(rollRad, pitchRad, mode == MATRIX_OK);
    }
    return;
  }

  if (mode == lastMatrixMode) {
    return;
  }
  lastMatrixMode = mode;

  if (mode == MATRIX_STOP) {
    const char *rows[8] = {
      "############",
      "#..........#",
      "#..#....#..#",
      "#...#..#...#",
      "#....##....#",
      "#...#..#...#",
      "#..#....#..#",
      "############"
    };
    drawMatrixRows(rows);
  } else if (mode == MATRIX_WDT) {
    const char *rows[8] = {
      "............",
      "#...#.##.###",
      "#...#.#.#.#.",
      "#.#.#.#.#.#.",
      "#.#.#.#.#.#.",
      "##.##.##..#.",
      "............",
      "############"
    };
    drawMatrixRows(rows);
  } else if (mode == MATRIX_TILT) {
    const char *rows[8] = {
      "............",
      "###.#.#..###",
      ".#..#.#...#.",
      ".#..#.#...#.",
      ".#..#.#...#.",
      ".#..#.###.#.",
      "............",
      "############"
    };
    drawMatrixRows(rows);
  } else if (mode == MATRIX_OK) {
    const char *rows[8] = {
      "............",
      "..###..#..#.",
      ".#...#.#.#..",
      ".#...#.##...",
      ".#...#.#.#..",
      "..###..#..#.",
      "............",
      "............"
    };
    drawMatrixRows(rows);
  } else {
    const char *rows[8] = {
      "............",
      "............",
      "............",
      "..########..",
      "............",
      "............",
      "............",
      "............"
    };
    drawMatrixRows(rows);
  }
}
#endif

/* ===================== Safety Actuation & Interrupt ===================== */
void onEstopInterrupt() {
  estopIrqFlag = true;
}

static bool isImuEnvelopeViolated() {
  if (!imuOk) return false;
  float rDeg = fabsf(rollRad * RAD_TO_DEG_F);
  float pDeg = fabsf(pitchRad * RAD_TO_DEG_F);
  return (rDeg > TILT_WARN_DEG) ||
         (pDeg > TILT_WARN_DEG) ||
         (latestAccelG > SHOCK_ACCEL_G) ||
         (latestGyroDps > SHOCK_GYRO_DPS);
}

static void updateStatusOutputs(unsigned long nowMs) {
  bool tiltFault = isImuEnvelopeViolated();

  if (core.estop_latched) {
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(LED_BUILTIN, HIGH);
    digitalWrite(PIN_LED_GREEN, LOW);
  } else if (core.watchdog_tripped) {
    if (nowMs - lastLedToggleMs >= LED_BLINK_PERIOD_MS) {
      lastLedToggleMs = nowMs;
      blinkState = !blinkState;
    }
    digitalWrite(PIN_LED_RED, blinkState ? HIGH : LOW);
    digitalWrite(LED_BUILTIN, blinkState ? HIGH : LOW);
    digitalWrite(PIN_LED_GREEN, LOW);
  } else {
    digitalWrite(PIN_LED_RED, tiltFault ? HIGH : LOW);
    digitalWrite(LED_BUILTIN, tiltFault ? HIGH : LOW);
    digitalWrite(PIN_LED_GREEN, (core.armed && !tiltFault) ? HIGH : LOW);
  }

#if USE_R4_LED_MATRIX
  updateLedMatrix(tiltFault, nowMs);
#endif
}

/* ===================== Hardware Hooks For hil_core.h ===================== */
static bool hil_hal_estop_active(void) {
  noInterrupts();
  bool pressSeen = estopIrqFlag;
  estopIrqFlag = false;
  interrupts();
  return pressSeen || (digitalRead(PIN_ESTOP) == LOW);
}

static void hil_hal_servo_write(int deg) {
  actuatorServo.write(deg);
}

static void hil_hal_serial_write(const uint8_t *data, size_t len) {
  Serial.write(data, len);
}

static void hil_hal_outputs_changed(uint32_t nowMs) {
  updateStatusOutputs(nowMs);
}

static void hil_hal_read_diag(hil_diag_t *diag) {
  diag->bus = "NONE";
#if ENABLE_LSM6DSOX
  if (activeWire == &Wire) {
    diag->bus = "Wire";
  }
  #if (WIRE_INTERFACES_COUNT > 1)
  else if (activeWire == &Wire1) {
    diag->bus = "Wire1";
  }
  #endif
#endif
  diag->imu_addr = imuOk ? activeImuAddr : 0;
  diag->raw_a0 = analogRead(PIN_POT_BATT);
  diag->d2_high = (digitalRead(PIN_ESTOP) == HIGH);
}

/* ===================== LSM6DSOX Direct STOP-Safe I2C Driver ===================== */
#if ENABLE_LSM6DSOX
static bool i2cWriteReg(TwoWire *bus, uint8_t addr, uint8_t reg, uint8_t val) {
  bus->beginTransmission(addr);
  bus->write(reg);
  bus->write(val);
  return bus->endTransmission(true) == 0;
}

static bool probeAndInitBus(TwoWire *bus, uint8_t addr) {
  bus->beginTransmission(addr);
  bus->write(REG_WHO_AM_I);
  if (bus->endTransmission(true) != 0) return false;
  if (bus->requestFrom((int)addr, 1, 1) != 1) return false;
  if (bus->read() != 0x6C) return false;

  // BDU=1, IF_INC=1; Accel 104 Hz +-4g; Gyro 104 Hz +-500 dps
  if (!i2cWriteReg(bus, addr, REG_CTRL3_C, 0x44)) return false;
  if (!i2cWriteReg(bus, addr, REG_CTRL1_XL, 0x48)) return false;
  if (!i2cWriteReg(bus, addr, REG_CTRL2_G, 0x44)) return false;

  activeWire = bus;
  activeImuAddr = addr;
  return true;
}

static bool initImu() {
  const uint8_t addrs[2] = { LSM6DSOX_ADDR_PRIMARY, LSM6DSOX_ADDR_ALT };
#if (LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 1)
  for (uint8_t i = 0; i < 2; ++i) {
    if (probeAndInitBus(&Wire, addrs[i])) return true;
  }
#endif
#if ((LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 2)) && (WIRE_INTERFACES_COUNT > 1)
  for (uint8_t i = 0; i < 2; ++i) {
    if (probeAndInitBus(&Wire1, addrs[i])) return true;
  }
#endif
  activeWire = NULL;
  return false;
}

static bool readImuSample() {
  if (activeWire == NULL) return false;
  activeWire->beginTransmission(activeImuAddr);
  activeWire->write(REG_OUTX_L_G);
  if (activeWire->endTransmission(true) != 0) return false;
  if (activeWire->requestFrom((int)activeImuAddr, 12, 1) != 12) return false;

  uint8_t b[12];
  for (uint8_t i = 0; i < 12; ++i) b[i] = activeWire->read();

  int16_t rgx = (int16_t)(b[0]  | (b[1]  << 8));
  int16_t rgy = (int16_t)(b[2]  | (b[3]  << 8));
  int16_t rgz = (int16_t)(b[4]  | (b[5]  << 8));
  int16_t rax = (int16_t)(b[6]  | (b[7]  << 8));
  int16_t ray = (int16_t)(b[8]  | (b[9]  << 8));
  int16_t raz = (int16_t)(b[10] | (b[11] << 8));

  gxRad = (float)rgx * GYRO_SCALE_RAD;
  gyRad = (float)rgy * GYRO_SCALE_RAD;
  gzRad = (float)rgz * GYRO_SCALE_RAD;
  axG   = (float)rax * ACC_SCALE_G;
  ayG   = (float)ray * ACC_SCALE_G;
  azG   = (float)raz * ACC_SCALE_G;
  return true;
}

static void pollImu(unsigned long nowMs, unsigned long nowUs) {
  if (!imuOk) {
    if (nowMs - lastImuRetryMs >= IMU_RETRY_PERIOD_MS) {
      lastImuRetryMs = nowMs;
      imuOk = initImu();
      filterSeeded = false;
      if (imuOk) {
        hil_core_send_diag(&core);
      } else {
        rollRad = pitchRad = yawRad = 0.0f;
        gxRad = gyRad = gzRad = 0.0f;
        axG = ayG = azG = 0.0f;
        latestAccelG = 0.0f;
        latestGyroDps = 0.0f;
      }
    }
    return;
  }

  unsigned long elapsedUs = nowUs - lastImuUs;
  if (elapsedUs < IMU_SAMPLE_PERIOD_US) return;
  lastImuUs = nowUs;
  float dt = (float)elapsedUs * 1e-6f;
  if (dt > 0.1f) dt = 0.01f;

  if (!readImuSample()) {
    imuOk = false;
    filterSeeded = false;
    activeWire = NULL;
    rollRad = pitchRad = yawRad = 0.0f;
    latestAccelG = 0.0f;
    latestGyroDps = 0.0f;
    hil_core_send_status_text(&core, HIL_MAV_SEVERITY_CRITICAL, "IMU DISCONNECTED: LSM6DSOX I2C LOST");
    return;
  }

  float accelRoll = atan2f(ayG, azG);
  float accelPitch = atan2f(-axG, sqrtf(ayG * ayG + azG * azG));
  if (!filterSeeded) {
    rollRad = accelRoll;
    pitchRad = accelPitch;
    filterSeeded = true;
  } else {
    rollRad  = COMP_ALPHA * (rollRad  + gxRad * dt) + (1.0f - COMP_ALPHA) * accelRoll;
    pitchRad = COMP_ALPHA * (pitchRad + gyRad * dt) + (1.0f - COMP_ALPHA) * accelPitch;
  }
  yawRad += gzRad * dt;
  if (yawRad > 3.14159265f)  yawRad -= 6.28318530f;
  if (yawRad < -3.14159265f) yawRad += 6.28318530f;

  float accelMag = sqrtf(axG * axG + ayG * ayG + azG * azG);
  float gyroMagRad = sqrtf(gxRad * gxRad + gyRad * gyRad + gzRad * gzRad);
  latestAccelG = accelMag;
  latestGyroDps = gyroMagRad * RAD_TO_DEG_F;

  float accelDev = fabsf(accelMag - 1.0f);
  if (accelDev > peakAccelDev) {
    peakAccelDev = accelDev;
    peakAxG = axG;
    peakAyG = ayG;
    peakAzG = azG;
  }
  if (gyroMagRad > peakGyroMag) {
    peakGyroMag = gyroMagRad;
    peakGxRad = gxRad;
    peakGyRad = gyRad;
    peakGzRad = gzRad;
  }
}
#endif

/* ===================== Inbound MAVLink v1 ===================== */
static void pollMavlinkRx(unsigned long nowMs) {
  while (Serial.available() > 0) {
    hil_core_rx_byte(&core, (uint8_t)Serial.read(), (uint32_t)nowMs);
  }
}

/* ===================== Arduino Entry Points ===================== */
void setup() {
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  analogReadResolution(10);

  actuatorServo.attach(PIN_SERVO);
  actuatorServo.write(HIL_SAFE_ANGLE);

  attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), onEstopInterrupt, FALLING);

  Serial.begin(SERIAL_BAUD);
  unsigned long waitStart = millis();
  while (!Serial && (millis() - waitStart < 1500UL)) {}

#if USE_R4_LED_MATRIX
  ledMatrix.begin();
#endif

#if ENABLE_LSM6DSOX
  #if (LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 1)
    Wire.begin();
    Wire.setClock(100000UL);
  #endif
  #if ((LSM6DSOX_BUS_MODE == 0) || (LSM6DSOX_BUS_MODE == 2)) && (WIRE_INTERFACES_COUNT > 1)
    Wire1.begin();
    Wire1.setClock(100000UL);
  #endif
  imuOk = initImu();
#endif

  unsigned long nowMs = millis();
  hil_core_init(&core, (uint32_t)nowMs);
  lastImuRetryMs = nowMs;
  lastImuUs = micros();
  lastAttMs = nowMs;
  lastScaledImuMs = nowMs + 15UL;
  lastSysStatusMs = nowMs + 40UL;
  lastLedToggleMs = nowMs;

  if (digitalRead(PIN_ESTOP) == LOW) {
    core.estop_latched = true;
  }
  updateStatusOutputs(nowMs);
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  hil_core_enforce_estop(&core, (uint32_t)nowMs);
  pollMavlinkRx(nowMs);
#if ENABLE_LSM6DSOX
  pollImu(nowMs, nowUs);
#endif
  hil_core_enforce_watchdog(&core, (uint32_t)nowMs);
  updateStatusOutputs(nowMs);

  // Non-blocking 6 ms inter-packet pace prevents UNO R4 ESP32-S3 TX FIFO overrun.
  // Every frame the core writes (ACK, STATUSTEXT, telemetry) restarts the pace timer.
  if ((uint32_t)((uint32_t)nowMs - core.last_tx_ms) >= TX_PACE_MS) {
    if ((int32_t)((uint32_t)nowMs - core.last_hb_ms) >= (int32_t)HIL_HEARTBEAT_PERIOD_MS) {
      core.last_hb_ms = (uint32_t)nowMs;
      hil_core_send_heartbeat(&core);
    } else if ((long)(nowMs - lastSysStatusMs) >= (long)SYS_STATUS_PERIOD_MS) {
      lastSysStatusMs = nowMs;
      hil_core_send_sys_status(&core, hil_batt_raw_to_mv(analogRead(PIN_POT_BATT)), imuOk);
    } else if ((long)(nowMs - lastAttMs) >= (long)ATTITUDE_PERIOD_MS) {
      lastAttMs = nowMs;
      sendAttitude((uint32_t)nowMs);
    } else if ((long)(nowMs - lastScaledImuMs) >= (long)SCALED_IMU_PERIOD_MS) {
      lastScaledImuMs = nowMs;
      sendScaledImu((uint32_t)nowMs);
    } else if ((int32_t)((uint32_t)nowMs - core.last_servo_ms) >= (int32_t)HIL_SERVO_REPORT_PERIOD_MS) {
      core.last_servo_ms = (uint32_t)nowMs;
      hil_core_send_servo_output_raw(&core, (uint32_t)nowUs);
    }
  }
}
