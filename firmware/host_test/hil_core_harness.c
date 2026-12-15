/*
 * Host harness for the bench firmware core. It compiles the very same hil_core.h the
 * sketch uses and drives it from a script on stdin, so a test can compare its behaviour
 * with the Python model (hil_bridge.transport.VirtualMavlinkBench).
 *
 * Build:  cc -std=c99 -Wall -Wextra -Werror -O1 -I ../hil_bench -o hil_core_harness hil_core_harness.c -lm
 *
 * Script lines (the first one must be B):
 *   B <ms>        boot the core at time <ms>
 *   T <ms>        move the clock to <ms> and run one loop pass
 *   R <hex>       bytes received from the host, then one loop pass
 *   P <0|1>       E-Stop button released or held, then one loop pass
 *   V <raw>       potentiometer ADC reading (0..1023)
 *   I <0|1>       IMU absent or present
 *   S             send HEARTBEAT, SYS_STATUS and SERVO_OUTPUT_RAW for the current state
 *
 * Output: "F <hex>" for every frame the core writes, then one line per script line:
 *   E <armed> <estop> <watchdog> <servo_deg> <servo_written> <frames_ok> <crc_errors>
 */
#include <stdio.h>
#include <stdlib.h>

#include "hil_core.h"

static bool g_button_held = false;
static bool g_imu_ok = true;
static int g_raw_a0 = 716;
static int g_servo_written = HIL_SAFE_ANGLE;

static bool hil_hal_estop_active(void) {
  return g_button_held;
}

static void hil_hal_servo_write(int deg) {
  g_servo_written = deg;
}

static void hil_hal_serial_write(const uint8_t *data, size_t len) {
  size_t i;
  printf("F ");
  for (i = 0; i < len; ++i) printf("%02x", data[i]);
  printf("\n");
}

static void hil_hal_outputs_changed(uint32_t now_ms) {
  (void)now_ms;
}

static void hil_hal_read_diag(hil_diag_t *diag) {
  diag->bus = g_imu_ok ? "Wire" : "NONE";
  diag->imu_addr = g_imu_ok ? 0x6A : 0;
  diag->raw_a0 = g_raw_a0;
  diag->d2_high = !g_button_held;
}

static int hex_value(int c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

/* One pass of the sketch's loop(): E-Stop first, then host bytes, then the watchdog. */
static void loop_pass(hil_core_t *core, uint32_t now_ms, const uint8_t *bytes, size_t count) {
  size_t i;
  hil_core_enforce_estop(core, now_ms);
  for (i = 0; i < count; ++i) {
    hil_core_rx_byte(core, bytes[i], now_ms);
  }
  hil_core_enforce_watchdog(core, now_ms);
}

int main(void) {
  static hil_core_t core;
  static char line[2048];
  uint32_t now_ms = 0;
  hil_core_init(&core, now_ms);
  while (fgets(line, sizeof(line), stdin)) {
    char command = line[0];
    const char *rest = line + 1;
    if (command == 'B') {
      now_ms = (uint32_t)strtoul(rest, NULL, 10);
      hil_core_init(&core, now_ms);
    } else if (command == 'T') {
      now_ms = (uint32_t)strtoul(rest, NULL, 10);
      loop_pass(&core, now_ms, NULL, 0);
    } else if (command == 'R') {
      uint8_t bytes[1000];
      size_t count = 0;
      while (*rest == ' ') ++rest;
      while (hex_value(rest[0]) >= 0 && hex_value(rest[1]) >= 0 && count < sizeof(bytes)) {
        bytes[count++] = (uint8_t)(hex_value(rest[0]) * 16 + hex_value(rest[1]));
        rest += 2;
      }
      loop_pass(&core, now_ms, bytes, count);
    } else if (command == 'P') {
      g_button_held = strtol(rest, NULL, 10) != 0;
      loop_pass(&core, now_ms, NULL, 0);
    } else if (command == 'V') {
      g_raw_a0 = (int)strtol(rest, NULL, 10);
    } else if (command == 'I') {
      g_imu_ok = strtol(rest, NULL, 10) != 0;
    } else if (command == 'S') {
      hil_core_send_heartbeat(&core);
      hil_core_send_sys_status(&core, hil_batt_raw_to_mv(g_raw_a0), g_imu_ok);
      hil_core_send_servo_output_raw(&core, now_ms * 1000u);
    } else {
      continue;
    }
    printf("E %d %d %d %d %d %lu %lu\n", core.armed ? 1 : 0, core.estop_latched ? 1 : 0,
           core.watchdog_tripped ? 1 : 0, core.servo_deg, g_servo_written,
           (unsigned long)core.rx_frames_ok, (unsigned long)core.rx_crc_errors);
  }
  return 0;
}
