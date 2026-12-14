// Control task (safety-critical, highest priority) and sensor task.

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "config.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "semphr.h"
#include "shared.h"
#include "task.h"
#include "tasks.h"

shared_t g_shared;
static SemaphoreHandle_t s_lock;

void shared_init(void)
{
  memset(&g_shared, 0, sizeof(g_shared));
  g_shared.state = MCU_BOOT;
  g_shared.range_m = -1.0f;
  s_lock = xSemaphoreCreateMutex();
}

void shared_lock(void)
{
  xSemaphoreTake(s_lock, portMAX_DELAY);
}

void shared_unlock(void)
{
  xSemaphoreGive(s_lock);
}

static bool all_zero(const float v[NUM_WHEELS])
{
  for (int k = 0; k < NUM_WHEELS; k++) {
    if (v[k] != 0.0f) {
      return false;
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Control task, 100 Hz. The only task that touches I2C.
//
// Safety rules, in order:
//  1. E-stop pressed            -> motors off, latched until released AND a
//                                  zero command arrives (no surprise restart).
//  2. No command for 150 ms     -> motors braked (command watchdog, Gate 1).
//  3. PCA9685 not answering     -> FAULT, re-initialised once a second.
//  4. This task stalls > 300 ms -> hardware watchdog resets the chip; boot
//                                  turns every PCA9685 output off first.
// ---------------------------------------------------------------------------
void control_task(void *arg)
{
  (void)arg;
  bool pca_ok = hw_motors_init();
  bool estop_latched = hw_estop_pressed();
  bool timed_out = true;
  bool had_cmd = false;
  uint32_t cmd_timeouts = 0;
  uint32_t tick = 0;
  float position[NUM_WHEELS] = {0};
  float battery_v = 0.0f;
  float temperature_c = hw_read_temperature();
  uint16_t faults = watchdog_caused_reboot() ? FAULT_HW_WATCHDOG_RESET : 0;
  bool adc_ok = hw_read_battery(&battery_v);

  watchdog_enable(HW_WATCHDOG_MS, true);
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    const uint64_t now = time_us_64();

    float cmd[NUM_WHEELS];
    uint32_t seq;
    uint64_t cmd_time;
    float pan = 0.0f, tilt = 0.0f;
    bool pan_tilt_dirty;
    shared_lock();
    memcpy(cmd, g_shared.cmd_vel, sizeof(cmd));
    seq = g_shared.cmd_seq;
    cmd_time = g_shared.cmd_time_us;
    pan_tilt_dirty = g_shared.pan_tilt_dirty;
    if (pan_tilt_dirty) {
      pan = g_shared.pan_rad;
      tilt = g_shared.tilt_rad;
      g_shared.pan_tilt_dirty = false;
    }
    shared_unlock();

    // 2. Command watchdog.
    const bool has_cmd = cmd_time != 0;
    const uint64_t age_us = has_cmd ? now - cmd_time : UINT64_MAX;
    const bool now_timed_out = !has_cmd || age_us > (uint64_t)CMD_TIMEOUT_MS * 1000;
    if (now_timed_out && !timed_out && had_cmd) {
      cmd_timeouts++;
    }
    timed_out = now_timed_out;
    had_cmd |= has_cmd;

    // 1. E-stop latch.
    const bool estop = hw_estop_pressed();
    if (estop) {
      estop_latched = true;
    } else if (estop_latched && !timed_out && all_zero(cmd)) {
      estop_latched = false;
    }

    // 3. PCA9685 recovery.
    if (!pca_ok && (tick % 100) == 0) {
      pca_ok = hw_motors_init();
    }

    float applied[NUM_WHEELS] = {0};
    const bool stop = timed_out || estop_latched || !pca_ok;
    if (!stop) {
      for (int k = 0; k < NUM_WHEELS; k++) {
        float v = cmd[k];
        if (!isfinite(v)) {
          v = 0.0f;
        }
        applied[k] = fmaxf(-WHEEL_MAX_VEL, fminf(WHEEL_MAX_VEL, v));
      }
    }
    if (pca_ok) {
      // Written every tick so a glitched register is corrected within 10 ms.
      pca_ok = hw_motors_apply(applied);
      if (pca_ok && pan_tilt_dirty) {
        pca_ok = hw_servos_apply(pan, tilt);
      }
    }
    for (int k = 0; k < NUM_WHEELS; k++) {
      position[k] += applied[k] * (CONTROL_PERIOD_MS / 1000.0f);
    }

    // Slow housekeeping, 1 Hz.
    if ((tick % 100) == 50) {
      adc_ok = hw_read_battery(&battery_v);
      temperature_c = hw_read_temperature();
    }
    faults &= FAULT_HW_WATCHDOG_RESET;
    if (!pca_ok) {
      faults |= FAULT_PCA9685;
    }
    if (!adc_ok) {
      faults |= FAULT_ADC;
    } else if (battery_v < BATTERY_LOW_V) {
      faults |= FAULT_LOW_BATTERY;
    }

    uint8_t state;
    if (!pca_ok) {
      state = MCU_FAULT;
    } else if (estop_latched) {
      state = MCU_ESTOP;
    } else if (!had_cmd) {
      state = MCU_IDLE;
    } else if (timed_out) {
      state = MCU_WATCHDOG_STOP;
    } else {
      state = MCU_RUNNING;
    }

    shared_lock();
    memcpy(g_shared.applied_vel, applied, sizeof(applied));
    memcpy(g_shared.position, position, sizeof(position));
    g_shared.applied_seq = seq;
    g_shared.state = state;
    g_shared.faults = faults;
    g_shared.estop_pressed = estop;
    g_shared.cmd_timeouts = cmd_timeouts;
    g_shared.battery_v = battery_v;
    g_shared.temperature_c = temperature_c;
    shared_unlock();

    watchdog_update();
    tick++;
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

// ---------------------------------------------------------------------------
// Sensor task: ultrasonic at 10 Hz, line sensors at 50 Hz. GPIO only.
// ---------------------------------------------------------------------------
void sensor_task(void *arg)
{
  (void)arg;
  uint32_t tick = 0;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    // Ultrasonic: trigger on tick 0, read on tick 4 (80 ms later, echo done).
    float range = -2.0f;  // -2: no new reading this tick
    if (tick % 5 == 0) {
      hw_ultrasonic_trigger();
    } else if (tick % 5 == 4) {
      range = hw_ultrasonic_result();
    }

    bool l, c, r;
    hw_read_line(&l, &c, &r);

    shared_lock();
    if (range > -2.0f) {
      g_shared.range_m = range;
    }
    g_shared.line_left = l;
    g_shared.line_center = c;
    g_shared.line_right = r;
    shared_unlock();

    tick++;
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
  }
}
