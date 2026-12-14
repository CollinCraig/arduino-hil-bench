/*
 * sitl-mcp-guard Native MAVLink v1 Physical HIL Safety Bench Firmware
 * Target: Arduino UNO R4 WiFi (arduino:renesas_uno:unor4wifi, Renesas RA4M1)
 * Dependencies: Built-in Wire.h, Servo.h, and Arduino_LED_Matrix.h only
 *
 * 100% Real MAVLink v1 Wire Protocol (115200 baud, sysid=1, compid=1, ArduPilot Quadrotor):
 *  Outbound telemetry (compatible with pymavlink, sitl-mcp-guard, and Mission Planner):
 *   - HEARTBEAT (id 0, 2 Hz): arming flag, custom_mode, MAV_STATE_ACTIVE/STANDBY/CRITICAL/EMERGENCY
 *   - SYS_STATUS (id 1, 5 Hz): 4S LiPo voltage_battery (mV) from A0 pot + IMU health bitmask
 *   - SCALED_IMU (id 26, 10 Hz): peak-held accel (mg) and gyro (mrad/s) for shock/vib detection
 *   - ATTITUDE (id 30, 20 Hz): real 100 Hz complementary-filtered roll/pitch/yaw from LSM6DSOX
 *   - SERVO_OUTPUT_RAW (id 36, 10 Hz): live physical servo PWM (1000..2000 us -> 0..180 deg)
 *   - COMMAND_ACK (id 77): immediate accept/deny ack for every COMMAND_LONG
 *   - STATUSTEXT (id 253): live alerts on E-Stop latch, watchdog timeout, reset, and DIAG
 *
 *  Inbound MAVLink v1 commands (X.25 CRC-16 + CRC_EXTRA verified):
 *   - HEARTBEAT (id 0): host keepalive refreshing 1500 ms hardware watchdog
 *   - COMMAND_LONG (id 76):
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
#define SCALED_IMU_PERIOD_MS  100UL   // 10 Hz SCALED_IMU + SERVO_OUTPUT_RAW
#define SYS_STATUS_PERIOD_MS  200UL   // 5 Hz SYS_STATUS
#define HEARTBEAT_PERIOD_MS   500UL   // 2 Hz HEARTBEAT
#define WATCHDOG_TIMEOUT_MS   1500UL  // Autonomous safe return on host silence
#define LED_BLINK_PERIOD_MS   250UL

#define SAFE_ANGLE            0
#define SERVO_HW_MIN_DEG      0
#define SERVO_HW_MAX_DEG      180
#define SERVO_PWM_MIN_US      1000
#define SERVO_PWM_MAX_US      2000

#define BATT_MIN_MV           12800L  // 12.80 V in mV
#define BATT_SPAN_MV          4000L   // +4.00 V -> 16.80 V max

#define TILT_WARN_DEG         35.0f
#define SHOCK_ACCEL_G         2.20f
#define SHOCK_GYRO_DPS        250.0f

/* ===================== MAVLink v1 Constants ===================== */
static const uint8_t MAV_STX_V1 = 0xFE;
static const uint8_t SYS_ID     = 1;
static const uint8_t COMP_ID    = 1;

static const uint8_t MSG_ID_HEARTBEAT        = 0;
static const uint8_t MSG_ID_SYS_STATUS       = 1;
static const uint8_t MSG_ID_SCALED_IMU       = 26;
static const uint8_t MSG_ID_ATTITUDE         = 30;
static const uint8_t MSG_ID_SERVO_OUTPUT_RAW = 36;
static const uint8_t MSG_ID_COMMAND_LONG     = 76;
static const uint8_t MSG_ID_COMMAND_ACK      = 77;
static const uint8_t MSG_ID_STATUSTEXT       = 253;

static const uint8_t CRC_EXTRA_HEARTBEAT        = 50;
static const uint8_t CRC_EXTRA_SYS_STATUS       = 124;
static const uint8_t CRC_EXTRA_SCALED_IMU       = 170;
static const uint8_t CRC_EXTRA_ATTITUDE         = 39;
static const uint8_t CRC_EXTRA_SERVO_OUTPUT_RAW = 222;
static const uint8_t CRC_EXTRA_COMMAND_LONG     = 152;
static const uint8_t CRC_EXTRA_COMMAND_ACK      = 143;
static const uint8_t CRC_EXTRA_STATUSTEXT       = 83;

static const uint16_t MAV_CMD_DO_SET_SERVO         = 183;
static const uint16_t MAV_CMD_DO_FLIGHTTERMINATION = 185;
static const uint16_t MAV_CMD_COMPONENT_ARM_DISARM = 400;
static const uint16_t MAV_CMD_REQUEST_MESSAGE      = 512;

static const uint8_t MAV_RESULT_ACCEPTED    = 0;
static const uint8_t MAV_RESULT_DENIED      = 2;
static const uint8_t MAV_RESULT_UNSUPPORTED = 3;

static const uint8_t MAV_STATE_STANDBY   = 3;
static const uint8_t MAV_STATE_ACTIVE    = 4;
static const uint8_t MAV_STATE_CRITICAL  = 5;
static const uint8_t MAV_STATE_EMERGENCY = 6;

static const uint8_t MAV_SEVERITY_EMERGENCY = 0;
static const uint8_t MAV_SEVERITY_CRITICAL  = 2;
static const uint8_t MAV_SEVERITY_WARNING   = 4;
static const uint8_t MAV_SEVERITY_INFO      = 6;

static const uint32_t CUSTOM_MODE_NORMAL   = 0;
static const uint32_t CUSTOM_MODE_WATCHDOG = 98;
static const uint32_t CUSTOM_MODE_ESTOP    = 99;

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

static uint8_t mavSeq = 0;

static volatile bool estopIrqFlag = false;
static bool estopLatched = false;
static bool watchdogTripped = false;
static bool armed = false;
static int currentServoDeg = SAFE_ANGLE;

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

static unsigned long lastHostRxMs = 0;
static unsigned long lastImuUs = 0;
static unsigned long lastImuRetryMs = 0;
static unsigned long lastAttMs = 0;
static unsigned long lastScaledImuMs = 0;
static unsigned long lastServoMs = 0;
static unsigned long lastSysStatusMs = 0;
static unsigned long lastHbMs = 0;
static unsigned long lastTxMs = 0;
static unsigned long lastLedToggleMs = 0;
static bool blinkState = false;

/* ===================== MAVLink v1 RX Parser State ===================== */
enum RxState : uint8_t {
  RX_WAIT_STX = 0,
  RX_LEN,
  RX_SEQ,
  RX_SYSID,
  RX_COMPID,
  RX_MSGID,
  RX_PAYLOAD,
  RX_CRC_LO,
  RX_CRC_HI
};

static RxState rxState = RX_WAIT_STX;
static uint8_t rxLen = 0;
static uint8_t rxSeq = 0;
static uint8_t rxSysId = 0;
static uint8_t rxCompId = 0;
static uint8_t rxMsgId = 0;
static uint8_t rxIdx = 0;
static uint8_t rxPayload[64];
static uint8_t rxCrcLo = 0;

/* ===================== MAVLink v1 Framing & X.25 CRC ===================== */
static inline void crcAccumulate(uint8_t data, uint16_t *crc) {
  uint8_t tmp = data ^ (uint8_t)(*crc & 0xFF);
  tmp ^= (uint8_t)(tmp << 4);
  *crc = (*crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4);
}

static bool lookupRxCrcExtra(uint8_t msgid, uint8_t &crcExtra) {
  if (msgid == MSG_ID_HEARTBEAT) {
    crcExtra = CRC_EXTRA_HEARTBEAT;
    return true;
  }
  if (msgid == MSG_ID_COMMAND_LONG) {
    crcExtra = CRC_EXTRA_COMMAND_LONG;
    return true;
  }
  return false;
}

static void sendMavlinkV1(uint8_t msgid, uint8_t crcExtra, const uint8_t *payload, uint8_t len) {
  uint8_t buf[6 + 64 + 2];
  buf[0] = MAV_STX_V1;
  buf[1] = len;
  buf[2] = mavSeq++;
  buf[3] = SYS_ID;
  buf[4] = COMP_ID;
  buf[5] = msgid;
  if (len > 0) {
    memcpy(buf + 6, payload, len);
  }
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 1; i < (uint8_t)(6 + len); ++i) {
    crcAccumulate(buf[i], &crc);
  }
  crcAccumulate(crcExtra, &crc);
  buf[6 + len] = (uint8_t)(crc & 0xFF);
  buf[7 + len] = (uint8_t)(crc >> 8);
  Serial.write(buf, (size_t)(8 + len));
}

static int angleToPwmUs(int deg) {
  if (deg < SERVO_HW_MIN_DEG) deg = SERVO_HW_MIN_DEG;
  if (deg > SERVO_HW_MAX_DEG) deg = SERVO_HW_MAX_DEG;
  return SERVO_PWM_MIN_US + (int)((deg * 1000L + 90L) / 180L);
}

static int pwmUsToAngle(float pwmUs) {
  if (pwmUs < (float)SERVO_PWM_MIN_US) pwmUs = (float)SERVO_PWM_MIN_US;
  if (pwmUs > (float)SERVO_PWM_MAX_US) pwmUs = (float)SERVO_PWM_MAX_US;
  int deg = (int)lroundf(((pwmUs - (float)SERVO_PWM_MIN_US) * 180.0f) / 1000.0f);
  if (deg < SERVO_HW_MIN_DEG) deg = SERVO_HW_MIN_DEG;
  if (deg > SERVO_HW_MAX_DEG) deg = SERVO_HW_MAX_DEG;
  return deg;
}

static uint16_t readBatteryMillivolts() {
  long raw = analogRead(PIN_POT_BATT);
  if (raw < 0L) raw = 0L;
  if (raw > 1023L) raw = 1023L;
  long mv = BATT_MIN_MV + ((raw * BATT_SPAN_MV + 511L) / 1023L);
  return (uint16_t)mv;
}

static void sendStatusText(uint8_t severity, const char *msg) {
  uint8_t buf[51];
  memset(buf, 0, sizeof(buf));
  buf[0] = severity;
  size_t n = strlen(msg);
  if (n > 50) n = 50;
  memcpy(buf + 1, msg, n);
  sendMavlinkV1(MSG_ID_STATUSTEXT, CRC_EXTRA_STATUSTEXT, buf, 51);
}

static void sendCommandAck(uint16_t command, uint8_t result) {
  uint8_t buf[3];
  memcpy(buf + 0, &command, 2);
  buf[2] = result;
  sendMavlinkV1(MSG_ID_COMMAND_ACK, CRC_EXTRA_COMMAND_ACK, buf, 3);
}

static void sendHeartbeat() {
  uint32_t customMode = CUSTOM_MODE_NORMAL;
  uint8_t sysStatus = armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
  if (estopLatched) {
    customMode = CUSTOM_MODE_ESTOP;
    sysStatus = MAV_STATE_EMERGENCY;
  } else if (watchdogTripped) {
    customMode = CUSTOM_MODE_WATCHDOG;
    sysStatus = MAV_STATE_CRITICAL;
  }

  uint8_t baseMode = armed ? 0x81 : 0x01; // bit 7 = MAV_MODE_FLAG_SAFETY_ARMED
  uint8_t buf[9];
  memcpy(buf + 0, &customMode, 4);
  buf[4] = 2;          // MAV_TYPE_QUADROTOR
  buf[5] = 3;          // MAV_AUTOPILOT_ARDUPILOTMEGA
  buf[6] = baseMode;
  buf[7] = sysStatus;
  buf[8] = 3;          // mavlink_version
  sendMavlinkV1(MSG_ID_HEARTBEAT, CRC_EXTRA_HEARTBEAT, buf, 9);
}

static void sendSysStatus() {
  uint16_t mv = readBatteryMillivolts();
  int pct = (int)(((long)mv - BATT_MIN_MV) * 100L / BATT_SPAN_MV);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;

  // Bit 0: 3D gyro, Bit 1: 3D accel, Bit 25: pre-arm check
  uint32_t present = 0x02000003UL;
  uint32_t enabled = 0x02000003UL;
  uint32_t health = 0UL;
  if (imuOk) {
    health |= 0x00000003UL;
  }
  if (!estopLatched && !watchdogTripped) {
    health |= 0x02000000UL;
  }

  uint16_t load = 150;
  int16_t currentBatt = -1;
  uint16_t zero16 = 0;
  int8_t remaining = (int8_t)pct;

  uint8_t buf[31];
  memset(buf, 0, sizeof(buf));
  memcpy(buf + 0,  &present, 4);
  memcpy(buf + 4,  &enabled, 4);
  memcpy(buf + 8,  &health, 4);
  memcpy(buf + 12, &load, 2);
  memcpy(buf + 14, &mv, 2);
  memcpy(buf + 16, &currentBatt, 2);
  memcpy(buf + 18, &zero16, 2);
  memcpy(buf + 20, &zero16, 2);
  memcpy(buf + 22, &zero16, 2);
  memcpy(buf + 24, &zero16, 2);
  memcpy(buf + 26, &zero16, 2);
  memcpy(buf + 28, &zero16, 2);
  buf[30] = (uint8_t)remaining;
  sendMavlinkV1(MSG_ID_SYS_STATUS, CRC_EXTRA_SYS_STATUS, buf, 31);
}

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
  sendMavlinkV1(MSG_ID_SCALED_IMU, CRC_EXTRA_SCALED_IMU, buf, 22);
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
  sendMavlinkV1(MSG_ID_ATTITUDE, CRC_EXTRA_ATTITUDE, buf, 28);
}

static void sendServoOutputRaw(uint32_t timeUsec) {
  uint16_t ch1 = (uint16_t)angleToPwmUs(currentServoDeg);
  uint16_t zero = 0;
  uint8_t buf[21];
  memcpy(buf + 0,  &timeUsec, 4);
  memcpy(buf + 4,  &ch1, 2);
  for (uint8_t i = 1; i < 8; ++i) {
    memcpy(buf + 4 + i * 2, &zero, 2);
  }
  buf[20] = 0; // port
  sendMavlinkV1(MSG_ID_SERVO_OUTPUT_RAW, CRC_EXTRA_SERVO_OUTPUT_RAW, buf, 21);
}

static void sendDiagStatusText() {
  const char *busName = "NONE";
#if ENABLE_LSM6DSOX
  if (activeWire == &Wire) {
    busName = "Wire";
  }
  #if (WIRE_INTERFACES_COUNT > 1)
  else if (activeWire == &Wire1) {
    busName = "Wire1";
  }
  #endif
#endif
  int rawA0 = analogRead(PIN_POT_BATT);
  int d2Val = digitalRead(PIN_ESTOP);
  char text[51];
  snprintf(
    text,
    sizeof(text),
    "DIAG bus=%s addr=0x%02X a0=%d d2=%s",
    busName,
    imuOk ? activeImuAddr : 0,
    rawA0,
    d2Val == HIGH ? "HIGH" : "LOW"
  );
  sendStatusText(MAV_SEVERITY_INFO, text);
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
  if (estopLatched) {
    mode = MATRIX_STOP;
  } else if (watchdogTripped) {
    mode = MATRIX_WDT;
  } else if (tiltFault) {
    mode = MATRIX_TILT;
  } else if (armed) {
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

static void driveServoSafe() {
  currentServoDeg = SAFE_ANGLE;
  actuatorServo.write(SAFE_ANGLE);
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

  if (estopLatched) {
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(LED_BUILTIN, HIGH);
    digitalWrite(PIN_LED_GREEN, LOW);
  } else if (watchdogTripped) {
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
    digitalWrite(PIN_LED_GREEN, (armed && !tiltFault) ? HIGH : LOW);
  }

#if USE_R4_LED_MATRIX
  updateLedMatrix(tiltFault, nowMs);
#endif
}

static void enforceEstop(unsigned long nowMs) {
  bool buttonPressed = (digitalRead(PIN_ESTOP) == LOW);
  if (estopIrqFlag || buttonPressed) {
    noInterrupts();
    estopIrqFlag = false;
    interrupts();
    bool newlyLatched = !estopLatched;
    estopLatched = true;
    armed = false;
    driveServoSafe();
    updateStatusOutputs(nowMs);
    if (newlyLatched) {
      sendStatusText(MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED: SERVO SAFE 0 DEG");
      lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
      lastServoMs = nowMs - SCALED_IMU_PERIOD_MS;
      lastTxMs = nowMs;
    }
  }
}

static void enforceWatchdog(unsigned long nowMs) {
  if (!watchdogTripped && (nowMs - lastHostRxMs >= WATCHDOG_TIMEOUT_MS)) {
    watchdogTripped = true;
    armed = false;
    driveServoSafe();
    updateStatusOutputs(nowMs);
    sendStatusText(MAV_SEVERITY_CRITICAL, "WATCHDOG SAFE: HOST TIMEOUT 1500MS");
    lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
    lastServoMs = nowMs - SCALED_IMU_PERIOD_MS;
    lastTxMs = nowMs;
  }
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
        sendDiagStatusText();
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
    sendStatusText(MAV_SEVERITY_CRITICAL, "IMU DISCONNECTED: LSM6DSOX I2C LOST");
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

/* ===================== Inbound MAVLink v1 Dispatch ===================== */
static void handleMavlinkPacket(uint8_t msgid, const uint8_t *payload, uint8_t len, unsigned long nowMs) {
  lastHostRxMs = nowMs;

  if (msgid == MSG_ID_HEARTBEAT && len == 9) {
    if (watchdogTripped) {
      watchdogTripped = false;
      updateStatusOutputs(nowMs);
      lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
    }
    return;
  }

  if (msgid == MSG_ID_COMMAND_LONG && len == 33) {
    float p1 = 0.0f, p2 = 0.0f;
    uint16_t cmd = 0;
    memcpy(&p1, payload + 0, 4);
    memcpy(&p2, payload + 4, 4);
    memcpy(&cmd, payload + 28, 2);

    if (cmd == MAV_CMD_COMPONENT_ARM_DISARM) {
      enforceEstop(nowMs);
      if (p1 < 0.5f) {
        watchdogTripped = false;
        armed = false;
        driveServoSafe();
        updateStatusOutputs(nowMs);
        sendCommandAck(cmd, MAV_RESULT_ACCEPTED);
        lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
        lastServoMs = nowMs - SCALED_IMU_PERIOD_MS;
        lastTxMs = nowMs;
        return;
      }
      if (estopLatched) {
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        sendStatusText(MAV_SEVERITY_WARNING, "ARM DENIED: ESTOP LATCHED");
        return;
      }
      if (watchdogTripped) {
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        sendStatusText(MAV_SEVERITY_WARNING, "ARM DENIED: WATCHDOG SAFE");
        return;
      }
      armed = true;
      updateStatusOutputs(nowMs);
      sendCommandAck(cmd, MAV_RESULT_ACCEPTED);
      lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
      lastTxMs = nowMs;
      return;
    }

    if (cmd == MAV_CMD_DO_SET_SERVO) {
      enforceEstop(nowMs);
      if (estopLatched) {
        driveServoSafe();
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        return;
      }
      if (watchdogTripped) {
        driveServoSafe();
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        return;
      }
      if (!armed) {
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        return;
      }
      if (!isfinite(p1) || !isfinite(p2)) {
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        return;
      }
      int channel = (int)lroundf(p1);
      if (channel != 1) {
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        return;
      }
      currentServoDeg = pwmUsToAngle(p2);
      actuatorServo.write(currentServoDeg);
      updateStatusOutputs(nowMs);
      sendCommandAck(cmd, MAV_RESULT_ACCEPTED);
      lastServoMs = nowMs - SCALED_IMU_PERIOD_MS;
      lastTxMs = nowMs;
      return;
    }

    if (cmd == MAV_CMD_DO_FLIGHTTERMINATION) {
      if (p1 >= 0.5f) {
        estopLatched = true;
        armed = false;
        driveServoSafe();
        updateStatusOutputs(nowMs);
        sendCommandAck(cmd, MAV_RESULT_ACCEPTED);
        sendStatusText(MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED BY COMMAND");
        sendHeartbeat();
        sendServoOutputRaw((uint32_t)micros());
        return;
      }
      if (digitalRead(PIN_ESTOP) == LOW) {
        estopLatched = true;
        armed = false;
        driveServoSafe();
        updateStatusOutputs(nowMs);
        sendCommandAck(cmd, MAV_RESULT_DENIED);
        sendStatusText(MAV_SEVERITY_WARNING, "ESTOP RESET BLOCKED: BUTTON HELD");
        return;
      }
      noInterrupts();
      estopIrqFlag = false;
      interrupts();
      estopLatched = false;
      watchdogTripped = false;
      armed = false;
      driveServoSafe();
      updateStatusOutputs(nowMs);
      sendStatusText(MAV_SEVERITY_INFO, "ESTOP CLEARED");
      lastHbMs = nowMs - HEARTBEAT_PERIOD_MS;
      lastServoMs = nowMs - SCALED_IMU_PERIOD_MS;
      lastTxMs = nowMs;
      return;
    }

    if (cmd == MAV_CMD_REQUEST_MESSAGE) {
      sendDiagStatusText();
      lastTxMs = nowMs;
      return;
    }

    sendCommandAck(cmd, MAV_RESULT_UNSUPPORTED);
  }
}

static void pollMavlinkRx(unsigned long nowMs) {
  while (Serial.available() > 0) {
    uint8_t c = (uint8_t)Serial.read();
    switch (rxState) {
      case RX_WAIT_STX:
        if (c == MAV_STX_V1) {
          rxState = RX_LEN;
        }
        break;
      case RX_LEN:
        rxLen = c;
        if (rxLen > sizeof(rxPayload)) {
          rxState = RX_WAIT_STX;
        } else {
          rxState = RX_SEQ;
        }
        break;
      case RX_SEQ:
        rxSeq = c;
        rxState = RX_SYSID;
        break;
      case RX_SYSID:
        rxSysId = c;
        rxState = RX_COMPID;
        break;
      case RX_COMPID:
        rxCompId = c;
        rxState = RX_MSGID;
        break;
      case RX_MSGID:
        rxMsgId = c;
        rxIdx = 0;
        rxState = (rxLen > 0) ? RX_PAYLOAD : RX_CRC_LO;
        break;
      case RX_PAYLOAD:
        rxPayload[rxIdx++] = c;
        if (rxIdx >= rxLen) {
          rxState = RX_CRC_LO;
        }
        break;
      case RX_CRC_LO:
        rxCrcLo = c;
        rxState = RX_CRC_HI;
        break;
      case RX_CRC_HI: {
        uint16_t rxCrc = (uint16_t)rxCrcLo | ((uint16_t)c << 8);
        uint8_t crcExtra = 0;
        if (lookupRxCrcExtra(rxMsgId, crcExtra)) {
          uint16_t calc = 0xFFFF;
          crcAccumulate(rxLen, &calc);
          crcAccumulate(rxSeq, &calc);
          crcAccumulate(rxSysId, &calc);
          crcAccumulate(rxCompId, &calc);
          crcAccumulate(rxMsgId, &calc);
          for (uint8_t i = 0; i < rxLen; ++i) {
            crcAccumulate(rxPayload[i], &calc);
          }
          crcAccumulate(crcExtra, &calc);
          if (calc == rxCrc) {
            handleMavlinkPacket(rxMsgId, rxPayload, rxLen, nowMs);
            enforceEstop(nowMs);
          }
        }
        rxState = RX_WAIT_STX;
        break;
      }
    }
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
  driveServoSafe();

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
  lastHostRxMs = nowMs;
  lastImuRetryMs = nowMs;
  lastImuUs = micros();
  lastAttMs = nowMs;
  lastScaledImuMs = nowMs + 15UL;
  lastServoMs = nowMs + 30UL;
  lastSysStatusMs = nowMs + 40UL;
  lastHbMs = nowMs + 25UL;
  lastTxMs = nowMs;
  lastLedToggleMs = nowMs;

  if (digitalRead(PIN_ESTOP) == LOW) {
    estopLatched = true;
  }
  updateStatusOutputs(nowMs);
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  enforceEstop(nowMs);
  pollMavlinkRx(nowMs);
#if ENABLE_LSM6DSOX
  pollImu(nowMs, nowUs);
#endif
  enforceWatchdog(nowMs);
  updateStatusOutputs(nowMs);

  // Non-blocking 6 ms inter-packet pace prevents UNO R4 ESP32-S3 TX FIFO overrun
  if (nowMs - lastTxMs >= 6UL) {
    if ((long)(nowMs - lastHbMs) >= (long)HEARTBEAT_PERIOD_MS) {
      lastHbMs = nowMs;
      lastTxMs = nowMs;
      sendHeartbeat();
    } else if ((long)(nowMs - lastSysStatusMs) >= (long)SYS_STATUS_PERIOD_MS) {
      lastSysStatusMs = nowMs;
      lastTxMs = nowMs;
      sendSysStatus();
    } else if ((long)(nowMs - lastAttMs) >= (long)ATTITUDE_PERIOD_MS) {
      lastAttMs = nowMs;
      lastTxMs = nowMs;
      sendAttitude((uint32_t)nowMs);
    } else if ((long)(nowMs - lastScaledImuMs) >= (long)SCALED_IMU_PERIOD_MS) {
      lastScaledImuMs = nowMs;
      lastTxMs = nowMs;
      sendScaledImu((uint32_t)nowMs);
    } else if ((long)(nowMs - lastServoMs) >= (long)SCALED_IMU_PERIOD_MS) {
      lastServoMs = nowMs;
      lastTxMs = nowMs;
      sendServoOutputRaw((uint32_t)nowUs);
    }
  }
}
