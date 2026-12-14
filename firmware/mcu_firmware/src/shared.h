// State shared between the FreeRTOS tasks. Every access goes through
// shared_lock()/shared_unlock() and is a short copy.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "hw.h"

// Same values as mecanum_interfaces/msg/McuStatus.
enum mcu_state {
  MCU_BOOT = 0,
  MCU_IDLE = 1,
  MCU_RUNNING = 2,
  MCU_WATCHDOG_STOP = 3,
  MCU_ESTOP = 4,
  MCU_FAULT = 5,
};

#define FAULT_PCA9685            0x0001
#define FAULT_ADC                0x0002
#define FAULT_LOW_BATTERY        0x0004
#define FAULT_HW_WATCHDOG_RESET  0x0008

typedef struct {
  // Written by the ROS task (subscriptions).
  float cmd_vel[NUM_WHEELS];
  uint32_t cmd_seq;
  uint64_t cmd_time_us;      // 0 = never
  uint32_t cmd_received;
  float pan_rad, tilt_rad;
  bool pan_tilt_dirty;

  // Written by the control task.
  float applied_vel[NUM_WHEELS];
  float position[NUM_WHEELS];
  uint32_t applied_seq;
  uint8_t state;
  uint16_t faults;
  bool estop_pressed;
  uint32_t cmd_timeouts;
  float battery_v;
  float temperature_c;

  // Written by the sensor task.
  float range_m;             // < 0: no echo
  bool line_left, line_center, line_right;
} shared_t;

extern shared_t g_shared;

void shared_init(void);
void shared_lock(void);
void shared_unlock(void);
