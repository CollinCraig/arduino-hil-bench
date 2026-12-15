/*
 * hil_core.h: MAVLink v1 frame parser, command logic and safety state of the HIL bench.
 *
 * Plain C99 that is also valid C++11, with no Arduino dependency. hil_bench.ino includes
 * this file and supplies the hardware hooks below. firmware/host_test/hil_core_harness.c
 * compiles the very same file on a PC, so a test can compare it, step by step, with the
 * Python model (hil_bridge.transport.VirtualMavlinkBench).
 *
 * Command rules (COMMAND_LONG, every well-formed command is answered with COMMAND_ACK):
 *   MAV_CMD_COMPONENT_ARM_DISARM (400)   param1 == 1 arm, param1 == 0 disarm
 *   MAV_CMD_DO_SET_SERVO (183)           param1 == 1 (channel 1), param2 = PWM microseconds
 *   MAV_CMD_DO_FLIGHTTERMINATION (185)   param1 == 1 latch E-Stop, param1 == 0 reset E-Stop
 *   MAV_CMD_REQUEST_MESSAGE (512)        emit the DIAG STATUSTEXT
 * Any other param1, including NaN and infinity, is answered with MAV_RESULT_DENIED and
 * changes nothing: a malformed value is never read as the more dangerous action.
 */
#ifndef HIL_CORE_H
#define HIL_CORE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ===================== Timing & Safety Constants ===================== */
#define HIL_HEARTBEAT_PERIOD_MS     ((uint32_t)500)   /* 2 Hz HEARTBEAT */
#define HIL_SERVO_REPORT_PERIOD_MS  ((uint32_t)100)   /* 10 Hz SERVO_OUTPUT_RAW */
#define HIL_WATCHDOG_TIMEOUT_MS     ((uint32_t)1500)  /* safe return on host silence */

#define HIL_SAFE_ANGLE        0
#define HIL_SERVO_MIN_DEG     0
#define HIL_SERVO_MAX_DEG     180
#define HIL_SERVO_PWM_MIN_US  1000
#define HIL_SERVO_PWM_MAX_US  2000

#define HIL_BATT_MIN_MV       12800L  /* 12.80 V in mV */
#define HIL_BATT_SPAN_MV      4000L   /* +4.00 V -> 16.80 V max */

/* ===================== MAVLink v1 Constants ===================== */
#define HIL_MAV_STX_V1        0xFE
#define HIL_SYS_ID            1
#define HIL_COMP_ID           1
#define HIL_RX_PAYLOAD_MAX    64
#define HIL_TX_PAYLOAD_MAX    64

#define HIL_MSG_ID_HEARTBEAT         0
#define HIL_MSG_ID_SYS_STATUS        1
#define HIL_MSG_ID_SERVO_OUTPUT_RAW  36
#define HIL_MSG_ID_COMMAND_LONG      76
#define HIL_MSG_ID_COMMAND_ACK       77
#define HIL_MSG_ID_STATUSTEXT        253

#define HIL_CRC_EXTRA_HEARTBEAT         50
#define HIL_CRC_EXTRA_SYS_STATUS        124
#define HIL_CRC_EXTRA_SERVO_OUTPUT_RAW  222
#define HIL_CRC_EXTRA_COMMAND_LONG      152
#define HIL_CRC_EXTRA_COMMAND_ACK       143
#define HIL_CRC_EXTRA_STATUSTEXT        83

#define HIL_HEARTBEAT_LEN      9
#define HIL_COMMAND_LONG_LEN   33

#define HIL_MAV_CMD_DO_SET_SERVO          183
#define HIL_MAV_CMD_DO_FLIGHTTERMINATION  185
#define HIL_MAV_CMD_COMPONENT_ARM_DISARM  400
#define HIL_MAV_CMD_REQUEST_MESSAGE       512

#define HIL_MAV_RESULT_ACCEPTED     0
#define HIL_MAV_RESULT_DENIED       2
#define HIL_MAV_RESULT_UNSUPPORTED  3

#define HIL_MAV_STATE_STANDBY    3
#define HIL_MAV_STATE_ACTIVE     4
#define HIL_MAV_STATE_CRITICAL   5
#define HIL_MAV_STATE_EMERGENCY  6

#define HIL_MAV_SEVERITY_EMERGENCY  0
#define HIL_MAV_SEVERITY_CRITICAL   2
#define HIL_MAV_SEVERITY_WARNING    4
#define HIL_MAV_SEVERITY_INFO       6

#define HIL_CUSTOM_MODE_NORMAL    0UL
#define HIL_CUSTOM_MODE_WATCHDOG  98UL
#define HIL_CUSTOM_MODE_ESTOP     99UL

/* ===================== State ===================== */
enum {
  HIL_RX_WAIT_STX = 0,
  HIL_RX_LEN,
  HIL_RX_SEQ,
  HIL_RX_SYSID,
  HIL_RX_COMPID,
  HIL_RX_MSGID,
  HIL_RX_PAYLOAD,
  HIL_RX_CRC_LO,
  HIL_RX_CRC_HI
};

typedef struct {
  /* Safety state */
  bool estop_latched;
  bool watchdog_tripped;
  bool armed;
  int servo_deg;

  /* Clock. now_ms is refreshed by every entry point that takes a time. */
  uint32_t now_ms;
  uint32_t last_host_rx_ms;
  uint32_t last_hb_ms;      /* paced sender: last HEARTBEAT */
  uint32_t last_servo_ms;   /* paced sender: last SERVO_OUTPUT_RAW */
  uint32_t last_tx_ms;      /* time of the last frame written, for inter-packet pacing */

  /* MAVLink v1 TX and RX */
  uint8_t tx_seq;
  uint8_t rx_state;
  uint8_t rx_len;
  uint8_t rx_seq;
  uint8_t rx_sysid;
  uint8_t rx_compid;
  uint8_t rx_msgid;
  uint8_t rx_idx;
  uint8_t rx_crc_lo;
  uint8_t rx_payload[HIL_RX_PAYLOAD_MAX];
  uint32_t rx_frames_ok;    /* CRC-valid HEARTBEAT and COMMAND_LONG frames */
  uint32_t rx_crc_errors;   /* HEARTBEAT and COMMAND_LONG frames with a bad CRC */
} hil_core_t;

typedef struct {
  const char *bus;    /* "Wire", "Wire1" or "NONE" */
  uint8_t imu_addr;   /* 0 when the IMU does not answer */
  int raw_a0;         /* 10-bit ADC reading of the battery potentiometer */
  bool d2_high;       /* E-Stop input level, HIGH is released */
} hil_diag_t;

/* ===================== Hardware hooks =====================
 * The file that includes this header defines these five functions. */

/* True when the E-Stop button is down now or a press was seen since the last call.
 * The call consumes the pending press. */
static bool hil_hal_estop_active(void);
/* Drive the servo to an angle in degrees (0..180). */
static void hil_hal_servo_write(int deg);
/* Write one complete MAVLink frame to the host. */
static void hil_hal_serial_write(const uint8_t *data, size_t len);
/* The safety state changed: refresh LEDs and any display. */
static void hil_hal_outputs_changed(uint32_t now_ms);
/* Fill in the values printed by the DIAG STATUSTEXT. */
static void hil_hal_read_diag(hil_diag_t *diag);

/* ===================== Small helpers ===================== */
static inline void hil_put_u16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

static inline void hil_put_u32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline uint32_t hil_get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline float hil_get_f32(const uint8_t *p) {
  uint32_t bits = hil_get_u32(p);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

/* Finite test on the bit pattern, so it does not depend on compiler float options. */
static inline bool hil_f32_is_finite(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7F800000UL) != 0x7F800000UL;
}

static inline void hil_crc_accumulate(uint8_t data, uint16_t *crc) {
  uint8_t tmp = (uint8_t)(data ^ (uint8_t)(*crc & 0xFF));
  tmp = (uint8_t)(tmp ^ (uint8_t)(tmp << 4));
  *crc = (uint16_t)((*crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

static inline int hil_angle_to_pwm_us(int deg) {
  if (deg < HIL_SERVO_MIN_DEG) deg = HIL_SERVO_MIN_DEG;
  if (deg > HIL_SERVO_MAX_DEG) deg = HIL_SERVO_MAX_DEG;
  return HIL_SERVO_PWM_MIN_US + (int)((deg * 1000L + 90L) / 180L);
}

/* pwm_us must be finite. Clamp to 1000..2000 us, round to a whole microsecond, then map to
 * 0..180 deg in integer arithmetic so the Python model can reproduce it exactly. */
static inline int hil_pwm_us_to_angle(float pwm_us) {
  long us;
  int deg;
  if (pwm_us < (float)HIL_SERVO_PWM_MIN_US) pwm_us = (float)HIL_SERVO_PWM_MIN_US;
  if (pwm_us > (float)HIL_SERVO_PWM_MAX_US) pwm_us = (float)HIL_SERVO_PWM_MAX_US;
  us = lroundf(pwm_us);
  deg = (int)(((us - HIL_SERVO_PWM_MIN_US) * 180L + 500L) / 1000L);
  if (deg < HIL_SERVO_MIN_DEG) deg = HIL_SERVO_MIN_DEG;
  if (deg > HIL_SERVO_MAX_DEG) deg = HIL_SERVO_MAX_DEG;
  return deg;
}

/* 10-bit ADC reading of the potentiometer -> simulated 4S pack voltage in millivolts. */
static inline uint16_t hil_batt_raw_to_mv(long raw) {
  if (raw < 0L) raw = 0L;
  if (raw > 1023L) raw = 1023L;
  return (uint16_t)(HIL_BATT_MIN_MV + ((raw * HIL_BATT_SPAN_MV + 511L) / 1023L));
}

/* ===================== MAVLink v1 senders ===================== */
static inline void hil_core_send_frame(hil_core_t *c, uint8_t msgid, uint8_t crc_extra,
                                       const uint8_t *payload, uint8_t len) {
  uint8_t buf[6 + HIL_TX_PAYLOAD_MAX + 2];
  uint16_t crc = 0xFFFF;
  uint8_t i;
  if (len > HIL_TX_PAYLOAD_MAX) return;
  buf[0] = HIL_MAV_STX_V1;
  buf[1] = len;
  buf[2] = c->tx_seq++;
  buf[3] = HIL_SYS_ID;
  buf[4] = HIL_COMP_ID;
  buf[5] = msgid;
  if (len > 0) {
    memcpy(buf + 6, payload, len);
  }
  for (i = 1; i < (uint8_t)(6 + len); ++i) {
    hil_crc_accumulate(buf[i], &crc);
  }
  hil_crc_accumulate(crc_extra, &crc);
  buf[6 + len] = (uint8_t)(crc & 0xFF);
  buf[7 + len] = (uint8_t)(crc >> 8);
  c->last_tx_ms = c->now_ms;
  hil_hal_serial_write(buf, (size_t)(8 + len));
}

static inline void hil_core_send_status_text(hil_core_t *c, uint8_t severity, const char *msg) {
  uint8_t buf[51];
  size_t n = strlen(msg);
  memset(buf, 0, sizeof(buf));
  buf[0] = severity;
  if (n > 50) n = 50;
  memcpy(buf + 1, msg, n);
  hil_core_send_frame(c, HIL_MSG_ID_STATUSTEXT, HIL_CRC_EXTRA_STATUSTEXT, buf, 51);
}

static inline void hil_core_send_command_ack(hil_core_t *c, uint16_t command, uint8_t result) {
  uint8_t buf[3];
  hil_put_u16(buf, command);
  buf[2] = result;
  hil_core_send_frame(c, HIL_MSG_ID_COMMAND_ACK, HIL_CRC_EXTRA_COMMAND_ACK, buf, 3);
}

static inline void hil_core_send_heartbeat(hil_core_t *c) {
  uint32_t custom_mode = HIL_CUSTOM_MODE_NORMAL;
  uint8_t sys_status = c->armed ? HIL_MAV_STATE_ACTIVE : HIL_MAV_STATE_STANDBY;
  uint8_t buf[HIL_HEARTBEAT_LEN];
  if (c->estop_latched) {
    custom_mode = HIL_CUSTOM_MODE_ESTOP;
    sys_status = HIL_MAV_STATE_EMERGENCY;
  } else if (c->watchdog_tripped) {
    custom_mode = HIL_CUSTOM_MODE_WATCHDOG;
    sys_status = HIL_MAV_STATE_CRITICAL;
  }
  hil_put_u32(buf, custom_mode);
  buf[4] = 2;                          /* MAV_TYPE_QUADROTOR */
  buf[5] = 3;                          /* MAV_AUTOPILOT_ARDUPILOTMEGA */
  buf[6] = c->armed ? 0x81 : 0x01;     /* bit 7 = MAV_MODE_FLAG_SAFETY_ARMED */
  buf[7] = sys_status;
  buf[8] = 3;                          /* mavlink_version */
  hil_core_send_frame(c, HIL_MSG_ID_HEARTBEAT, HIL_CRC_EXTRA_HEARTBEAT, buf, HIL_HEARTBEAT_LEN);
}

static inline void hil_core_send_sys_status(hil_core_t *c, uint16_t batt_mv, bool imu_ok) {
  /* Bit 0: 3D gyro, Bit 1: 3D accel, Bit 25: pre-arm check */
  uint32_t health = 0UL;
  long pct = ((long)batt_mv - HIL_BATT_MIN_MV) * 100L / HIL_BATT_SPAN_MV;
  uint8_t buf[31];
  if (pct < 0L) pct = 0L;
  if (pct > 100L) pct = 100L;
  if (imu_ok) {
    health |= 0x00000003UL;
  }
  if (!c->estop_latched && !c->watchdog_tripped) {
    health |= 0x02000000UL;
  }
  memset(buf, 0, sizeof(buf));
  hil_put_u32(buf + 0, 0x02000003UL);  /* sensors present */
  hil_put_u32(buf + 4, 0x02000003UL);  /* sensors enabled */
  hil_put_u32(buf + 8, health);
  hil_put_u16(buf + 12, 150);          /* load */
  hil_put_u16(buf + 14, batt_mv);
  hil_put_u16(buf + 16, 0xFFFF);       /* current_battery = -1 (not measured) */
  buf[30] = (uint8_t)pct;              /* battery_remaining */
  hil_core_send_frame(c, HIL_MSG_ID_SYS_STATUS, HIL_CRC_EXTRA_SYS_STATUS, buf, 31);
}

static inline void hil_core_send_servo_output_raw(hil_core_t *c, uint32_t time_usec) {
  uint8_t buf[21];
  memset(buf, 0, sizeof(buf));
  hil_put_u32(buf + 0, time_usec);
  hil_put_u16(buf + 4, (uint16_t)hil_angle_to_pwm_us(c->servo_deg));
  hil_core_send_frame(c, HIL_MSG_ID_SERVO_OUTPUT_RAW, HIL_CRC_EXTRA_SERVO_OUTPUT_RAW, buf, 21);
}

static inline void hil_core_send_diag(hil_core_t *c) {
  hil_diag_t diag;
  char text[51];
  diag.bus = "NONE";
  diag.imu_addr = 0;
  diag.raw_a0 = 0;
  diag.d2_high = true;
  hil_hal_read_diag(&diag);
  snprintf(text, sizeof(text), "DIAG bus=%s addr=0x%02X a0=%d d2=%s",
           diag.bus, (unsigned)diag.imu_addr, diag.raw_a0, diag.d2_high ? "HIGH" : "LOW");
  hil_core_send_status_text(c, HIL_MAV_SEVERITY_INFO, text);
}

/* ===================== Safety actuation ===================== */
static inline void hil_core_drive_servo_safe(hil_core_t *c) {
  c->servo_deg = HIL_SAFE_ANGLE;
  hil_hal_servo_write(HIL_SAFE_ANGLE);
}

/* Ask the paced sender to report the new state on its next slots. */
static inline void hil_core_report_now(hil_core_t *c, bool heartbeat, bool servo) {
  if (heartbeat) c->last_hb_ms = c->now_ms - HIL_HEARTBEAT_PERIOD_MS;
  if (servo) c->last_servo_ms = c->now_ms - HIL_SERVO_REPORT_PERIOD_MS;
  c->last_tx_ms = c->now_ms;
}

static inline void hil_core_init(hil_core_t *c, uint32_t now_ms) {
  memset(c, 0, sizeof(*c));
  c->servo_deg = HIL_SAFE_ANGLE;
  c->now_ms = now_ms;
  c->last_host_rx_ms = now_ms;
  c->last_hb_ms = now_ms + 25;      /* staggered against the other telemetry streams */
  c->last_servo_ms = now_ms + 30;
  c->last_tx_ms = now_ms;
  c->rx_state = HIL_RX_WAIT_STX;
}

static inline void hil_core_enforce_estop(hil_core_t *c, uint32_t now_ms) {
  c->now_ms = now_ms;
  if (hil_hal_estop_active()) {
    bool newly_latched = !c->estop_latched;
    c->estop_latched = true;
    c->armed = false;
    hil_core_drive_servo_safe(c);
    hil_hal_outputs_changed(now_ms);
    if (newly_latched) {
      hil_core_send_status_text(c, HIL_MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED: SERVO SAFE 0 DEG");
      hil_core_report_now(c, true, true);
    }
  }
}

static inline void hil_core_enforce_watchdog(hil_core_t *c, uint32_t now_ms) {
  c->now_ms = now_ms;
  if (!c->watchdog_tripped && (uint32_t)(now_ms - c->last_host_rx_ms) >= HIL_WATCHDOG_TIMEOUT_MS) {
    c->watchdog_tripped = true;
    c->armed = false;
    hil_core_drive_servo_safe(c);
    hil_hal_outputs_changed(now_ms);
    hil_core_send_status_text(c, HIL_MAV_SEVERITY_CRITICAL, "WATCHDOG SAFE: HOST TIMEOUT 1500MS");
    hil_core_report_now(c, true, true);
  }
}

/* ===================== Inbound MAVLink v1 dispatch ===================== */
static inline void hil_core_handle_command(hil_core_t *c, const uint8_t *payload, uint32_t now_ms) {
  float p1 = hil_get_f32(payload + 0);
  float p2 = hil_get_f32(payload + 4);
  uint16_t cmd = (uint16_t)((uint16_t)payload[28] | ((uint16_t)payload[29] << 8));

  if (cmd == HIL_MAV_CMD_COMPONENT_ARM_DISARM) {
    hil_core_enforce_estop(c, now_ms);
    if (!(p1 == 0.0f || p1 == 1.0f)) {       /* also true for NaN and infinity */
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      return;
    }
    if (p1 == 0.0f) {
      c->watchdog_tripped = false;
      c->armed = false;
      hil_core_drive_servo_safe(c);
      hil_hal_outputs_changed(now_ms);
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
      hil_core_report_now(c, true, true);
      return;
    }
    if (c->estop_latched) {
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      hil_core_send_status_text(c, HIL_MAV_SEVERITY_WARNING, "ARM DENIED: ESTOP LATCHED");
      return;
    }
    if (c->watchdog_tripped) {
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      hil_core_send_status_text(c, HIL_MAV_SEVERITY_WARNING, "ARM DENIED: WATCHDOG SAFE");
      return;
    }
    c->armed = true;
    hil_hal_outputs_changed(now_ms);
    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
    hil_core_report_now(c, true, false);
    return;
  }

  if (cmd == HIL_MAV_CMD_DO_SET_SERVO) {
    hil_core_enforce_estop(c, now_ms);
    if (c->estop_latched || c->watchdog_tripped) {
      hil_core_drive_servo_safe(c);
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      return;
    }
    if (!c->armed) {
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      return;
    }
    if (!hil_f32_is_finite(p1) || !hil_f32_is_finite(p2) || p1 != 1.0f) {
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      return;
    }
    c->servo_deg = hil_pwm_us_to_angle(p2);
    hil_hal_servo_write(c->servo_deg);
    hil_hal_outputs_changed(now_ms);
    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
    hil_core_report_now(c, false, true);
    return;
  }

  if (cmd == HIL_MAV_CMD_DO_FLIGHTTERMINATION) {
    if (!(p1 == 0.0f || p1 == 1.0f)) {       /* also true for NaN and infinity */
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      return;
    }
    if (p1 == 1.0f) {
      c->estop_latched = true;
      c->armed = false;
      hil_core_drive_servo_safe(c);
      hil_hal_outputs_changed(now_ms);
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
      hil_core_send_status_text(c, HIL_MAV_SEVERITY_EMERGENCY, "ESTOP LATCHED BY COMMAND");
      hil_core_report_now(c, true, true);
      return;
    }
    /* Reset. A button that is down, or was pressed since the last look, keeps the latch. */
    if (hil_hal_estop_active()) {
      c->estop_latched = true;
      c->armed = false;
      hil_core_drive_servo_safe(c);
      hil_hal_outputs_changed(now_ms);
      hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_DENIED);
      hil_core_send_status_text(c, HIL_MAV_SEVERITY_WARNING, "ESTOP RESET BLOCKED: BUTTON HELD");
      return;
    }
    c->estop_latched = false;
    c->watchdog_tripped = false;
    c->armed = false;
    hil_core_drive_servo_safe(c);
    hil_hal_outputs_changed(now_ms);
    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
    hil_core_send_status_text(c, HIL_MAV_SEVERITY_INFO, "ESTOP CLEARED");
    hil_core_report_now(c, true, true);
    return;
  }

  if (cmd == HIL_MAV_CMD_REQUEST_MESSAGE) {
    hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_ACCEPTED);
    hil_core_send_diag(c);
    return;
  }

  hil_core_send_command_ack(c, cmd, HIL_MAV_RESULT_UNSUPPORTED);
}

/* A CRC-valid frame from the host. Only a well-formed HEARTBEAT or COMMAND_LONG counts as
 * host activity for the watchdog. */
static inline void hil_core_handle_frame(hil_core_t *c, uint8_t msgid, const uint8_t *payload,
                                         uint8_t len, uint32_t now_ms) {
  if (msgid == HIL_MSG_ID_HEARTBEAT && len == HIL_HEARTBEAT_LEN) {
    c->last_host_rx_ms = now_ms;
    if (c->watchdog_tripped) {
      c->watchdog_tripped = false;
      hil_hal_outputs_changed(now_ms);
      c->last_hb_ms = now_ms - HIL_HEARTBEAT_PERIOD_MS;
    }
    return;
  }
  if (msgid == HIL_MSG_ID_COMMAND_LONG && len == HIL_COMMAND_LONG_LEN) {
    c->last_host_rx_ms = now_ms;
    hil_core_handle_command(c, payload, now_ms);
  }
}

static inline bool hil_rx_crc_extra(uint8_t msgid, uint8_t *crc_extra) {
  if (msgid == HIL_MSG_ID_HEARTBEAT) {
    *crc_extra = HIL_CRC_EXTRA_HEARTBEAT;
    return true;
  }
  if (msgid == HIL_MSG_ID_COMMAND_LONG) {
    *crc_extra = HIL_CRC_EXTRA_COMMAND_LONG;
    return true;
  }
  return false;
}

/* Feed one byte received from the host. */
static inline void hil_core_rx_byte(hil_core_t *c, uint8_t byte, uint32_t now_ms) {
  c->now_ms = now_ms;
  switch (c->rx_state) {
    case HIL_RX_WAIT_STX:
      if (byte == HIL_MAV_STX_V1) {
        c->rx_state = HIL_RX_LEN;
      }
      break;
    case HIL_RX_LEN:
      c->rx_len = byte;
      c->rx_state = (byte > HIL_RX_PAYLOAD_MAX) ? HIL_RX_WAIT_STX : HIL_RX_SEQ;
      break;
    case HIL_RX_SEQ:
      c->rx_seq = byte;
      c->rx_state = HIL_RX_SYSID;
      break;
    case HIL_RX_SYSID:
      c->rx_sysid = byte;
      c->rx_state = HIL_RX_COMPID;
      break;
    case HIL_RX_COMPID:
      c->rx_compid = byte;
      c->rx_state = HIL_RX_MSGID;
      break;
    case HIL_RX_MSGID:
      c->rx_msgid = byte;
      c->rx_idx = 0;
      c->rx_state = (c->rx_len > 0) ? HIL_RX_PAYLOAD : HIL_RX_CRC_LO;
      break;
    case HIL_RX_PAYLOAD:
      c->rx_payload[c->rx_idx++] = byte;
      if (c->rx_idx >= c->rx_len) {
        c->rx_state = HIL_RX_CRC_LO;
      }
      break;
    case HIL_RX_CRC_LO:
      c->rx_crc_lo = byte;
      c->rx_state = HIL_RX_CRC_HI;
      break;
    default: {  /* HIL_RX_CRC_HI */
      uint16_t rx_crc = (uint16_t)((uint16_t)c->rx_crc_lo | ((uint16_t)byte << 8));
      uint8_t crc_extra = 0;
      c->rx_state = HIL_RX_WAIT_STX;
      if (hil_rx_crc_extra(c->rx_msgid, &crc_extra)) {
        uint16_t calc = 0xFFFF;
        uint8_t i;
        hil_crc_accumulate(c->rx_len, &calc);
        hil_crc_accumulate(c->rx_seq, &calc);
        hil_crc_accumulate(c->rx_sysid, &calc);
        hil_crc_accumulate(c->rx_compid, &calc);
        hil_crc_accumulate(c->rx_msgid, &calc);
        for (i = 0; i < c->rx_len; ++i) {
          hil_crc_accumulate(c->rx_payload[i], &calc);
        }
        hil_crc_accumulate(crc_extra, &calc);
        if (calc == rx_crc) {
          c->rx_frames_ok++;
          hil_core_handle_frame(c, c->rx_msgid, c->rx_payload, c->rx_len, now_ms);
          hil_core_enforce_estop(c, now_ms);
        } else {
          c->rx_crc_errors++;
        }
      }
      break;
    }
  }
}

#endif /* HIL_CORE_H */
