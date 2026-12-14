// micro-ROS task: connects to the agent on the Pi over USB, and reconnects
// whenever the agent goes away. Motor safety does NOT depend on this task:
// if it stalls or the link drops, commands stop arriving and the control
// task's watchdog brakes the motors.

#include <math.h>
#include <string.h>

#include <mecanum_interfaces/msg/line_sensors.h>
#include <mecanum_interfaces/msg/mcu_status.h>
#include <mecanum_interfaces/msg/pan_tilt.h>
#include <mecanum_interfaces/msg/wheel_command.h>
#include <mecanum_interfaces/msg/wheel_state.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/range.h>

#include "FreeRTOS.h"
#include "config.h"
#include "pico/stdlib.h"
#include "shared.h"
#include "task.h"
#include "tasks.h"

typedef enum {
  AGENT_WAITING,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED,
} agent_state_t;

static rcl_allocator_t s_allocator;
static rclc_support_t s_support;
static rcl_node_t s_node;
static rclc_executor_t s_executor;
static rcl_timer_t s_timer;

static rcl_subscription_t s_cmd_sub;
static rcl_subscription_t s_pan_tilt_sub;
static rcl_publisher_t s_state_pub;
static rcl_publisher_t s_status_pub;
static rcl_publisher_t s_line_pub;
static rcl_publisher_t s_range_pub;

static mecanum_interfaces__msg__WheelCommand s_cmd_msg;
static mecanum_interfaces__msg__PanTilt s_pan_tilt_msg;
static mecanum_interfaces__msg__WheelState s_state_msg;
static mecanum_interfaces__msg__McuStatus s_status_msg;
static mecanum_interfaces__msg__LineSensors s_line_msg;
static sensor_msgs__msg__Range s_range_msg;

static uint32_t s_timer_ticks;
static uint64_t s_boot_us;

static char s_frame_base[] = "base_link";
static char s_frame_us[] = "ultrasonic_link";

static void set_frame(std_msgs__msg__Header *h, char *frame)
{
  h->frame_id.data = frame;
  h->frame_id.size = strlen(frame);
  h->frame_id.capacity = h->frame_id.size + 1;
}

static void stamp(std_msgs__msg__Header *h)
{
  const int64_t ns = rmw_uros_epoch_nanos();  // agent-synchronised time
  h->stamp.sec = (int32_t)(ns / 1000000000);
  h->stamp.nanosec = (uint32_t)(ns % 1000000000);
}

// ---- Subscriptions --------------------------------------------------------

static void on_wheel_command(const void *msgin)
{
  const mecanum_interfaces__msg__WheelCommand *m = msgin;
  shared_lock();
  for (int k = 0; k < NUM_WHEELS; k++) {
    g_shared.cmd_vel[k] = m->velocity[k];
  }
  g_shared.cmd_seq = m->seq;
  g_shared.cmd_time_us = time_us_64();
  g_shared.cmd_received++;
  shared_unlock();
}

static void on_pan_tilt(const void *msgin)
{
  const mecanum_interfaces__msg__PanTilt *m = msgin;
  shared_lock();
  g_shared.pan_rad = m->pan;
  g_shared.tilt_rad = m->tilt;
  g_shared.pan_tilt_dirty = true;
  shared_unlock();
}

// ---- Publishers (one 50 Hz timer) -----------------------------------------

static void on_timer(rcl_timer_t *timer, int64_t last_call_time)
{
  (void)last_call_time;
  if (timer == NULL) {
    return;
  }
  shared_t s;
  shared_lock();
  s = g_shared;
  shared_unlock();

  // Wheel state, every tick (50 Hz).
  stamp(&s_state_msg.header);
  s_state_msg.source = mecanum_interfaces__msg__WheelState__SOURCE_COMMAND_ECHO;
  s_state_msg.last_cmd_seq = s.applied_seq;
  for (int k = 0; k < NUM_WHEELS; k++) {
    s_state_msg.velocity[k] = s.applied_vel[k];
    s_state_msg.position[k] = s.position[k];
  }
  (void)rcl_publish(&s_state_pub, &s_state_msg, NULL);

  if (s_timer_ticks % LINE_EVERY_N == 0) {
    stamp(&s_line_msg.header);
    s_line_msg.left = s.line_left;
    s_line_msg.center = s.line_center;
    s_line_msg.right = s.line_right;
    (void)rcl_publish(&s_line_pub, &s_line_msg, NULL);
  }

  if (s_timer_ticks % RANGE_EVERY_N == 0) {
    stamp(&s_range_msg.header);
    s_range_msg.range = s.range_m >= 0.0f ? s.range_m : INFINITY;
    (void)rcl_publish(&s_range_pub, &s_range_msg, NULL);
  }

  if (s_timer_ticks % STATUS_EVERY_N == 0) {
    const uint64_t now = time_us_64();
    stamp(&s_status_msg.header);
    s_status_msg.state = s.state;
    s_status_msg.fault_flags = s.faults;
    s_status_msg.estop_pressed = s.estop_pressed;
    s_status_msg.uptime_ms = (uint32_t)((now - s_boot_us) / 1000);
    s_status_msg.cmd_received = s.cmd_received;
    s_status_msg.cmd_timeouts = s.cmd_timeouts;
    s_status_msg.last_cmd_age_ms =
      s.cmd_time_us ? (uint32_t)((now - s.cmd_time_us) / 1000) : UINT32_MAX;
    s_status_msg.battery_voltage = s.battery_v;
    s_status_msg.mcu_temperature = s.temperature_c;
    (void)rcl_publish(&s_status_pub, &s_status_msg, NULL);
  }
  s_timer_ticks++;
}

// ---- Entity lifecycle -----------------------------------------------------

#define TRY(x) do { if ((x) != RCL_RET_OK) { return false; } } while (0)

static bool create_entities(void)
{
  s_allocator = rcl_get_default_allocator();
  TRY(rclc_support_init(&s_support, 0, NULL, &s_allocator));
  TRY(rclc_node_init_default(&s_node, "pico_mcu", "", &s_support));

  // Best effort everywhere: matches the Pi side (SensorDataQoS) and never
  // queues a stale wheel command.
  TRY(rclc_subscription_init_best_effort(&s_cmd_sub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(mecanum_interfaces, msg, WheelCommand), "mcu/wheel_command"));
  TRY(rclc_subscription_init_default(&s_pan_tilt_sub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(mecanum_interfaces, msg, PanTilt), "mcu/pan_tilt"));
  TRY(rclc_publisher_init_best_effort(&s_state_pub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(mecanum_interfaces, msg, WheelState), "mcu/wheel_state"));
  TRY(rclc_publisher_init_best_effort(&s_status_pub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(mecanum_interfaces, msg, McuStatus), "mcu/status"));
  TRY(rclc_publisher_init_best_effort(&s_line_pub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(mecanum_interfaces, msg, LineSensors), "mcu/line_sensors"));
  TRY(rclc_publisher_init_best_effort(&s_range_pub, &s_node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "mcu/range"));

  TRY(rclc_timer_init_default2(&s_timer, &s_support, RCL_MS_TO_NS(ROS_TIMER_MS), on_timer, true));

  s_executor = rclc_executor_get_zero_initialized_executor();
  TRY(rclc_executor_init(&s_executor, &s_support.context, 3, &s_allocator));
  TRY(rclc_executor_add_subscription(&s_executor, &s_cmd_sub, &s_cmd_msg, on_wheel_command,
    ON_NEW_DATA));
  TRY(rclc_executor_add_subscription(&s_executor, &s_pan_tilt_sub, &s_pan_tilt_msg, on_pan_tilt,
    ON_NEW_DATA));
  TRY(rclc_executor_add_timer(&s_executor, &s_timer));

  // Header stamps in ROS time: sync the clock with the agent.
  (void)rmw_uros_sync_session(100);
  return true;
}

static void destroy_entities(void)
{
  rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);

  (void)rcl_subscription_fini(&s_cmd_sub, &s_node);
  (void)rcl_subscription_fini(&s_pan_tilt_sub, &s_node);
  (void)rcl_publisher_fini(&s_state_pub, &s_node);
  (void)rcl_publisher_fini(&s_status_pub, &s_node);
  (void)rcl_publisher_fini(&s_line_pub, &s_node);
  (void)rcl_publisher_fini(&s_range_pub, &s_node);
  (void)rcl_timer_fini(&s_timer);
  (void)rclc_executor_fini(&s_executor);
  (void)rcl_node_fini(&s_node);
  (void)rclc_support_fini(&s_support);
}

static void init_messages(void)
{
  memset(&s_state_msg, 0, sizeof(s_state_msg));
  memset(&s_status_msg, 0, sizeof(s_status_msg));
  memset(&s_line_msg, 0, sizeof(s_line_msg));
  memset(&s_range_msg, 0, sizeof(s_range_msg));
  memset(&s_cmd_msg, 0, sizeof(s_cmd_msg));
  memset(&s_pan_tilt_msg, 0, sizeof(s_pan_tilt_msg));

  set_frame(&s_state_msg.header, s_frame_base);
  set_frame(&s_status_msg.header, s_frame_base);
  set_frame(&s_line_msg.header, s_frame_base);
  set_frame(&s_range_msg.header, s_frame_us);

  // Incoming headers: give the frame_id strings a buffer to deserialise into.
  static char cmd_frame[32], pt_frame[32];
  s_cmd_msg.header.frame_id.data = cmd_frame;
  s_cmd_msg.header.frame_id.capacity = sizeof(cmd_frame);
  s_pan_tilt_msg.header.frame_id.data = pt_frame;
  s_pan_tilt_msg.header.frame_id.capacity = sizeof(pt_frame);

  s_range_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  s_range_msg.field_of_view = US_FOV_RAD;
  s_range_msg.min_range = US_MIN_RANGE_M;
  s_range_msg.max_range = US_MAX_RANGE_M;
}

void ros_task(void *arg)
{
  (void)arg;
  s_boot_us = time_us_64();
  init_messages();

  agent_state_t state = AGENT_WAITING;
  TickType_t last_ping = 0;

  for (;;) {
    const TickType_t now = xTaskGetTickCount();
    switch (state) {
      case AGENT_WAITING:
        if (now - last_ping >= pdMS_TO_TICKS(500)) {
          last_ping = now;
          if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) {
            state = AGENT_AVAILABLE;
          }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        break;

      case AGENT_AVAILABLE:
        if (create_entities()) {
          state = AGENT_CONNECTED;
        } else {
          destroy_entities();
          state = AGENT_WAITING;
        }
        break;

      case AGENT_CONNECTED:
        if (now - last_ping >= pdMS_TO_TICKS(1000)) {
          last_ping = now;
          if (rmw_uros_ping_agent(50, 3) != RMW_RET_OK) {
            state = AGENT_DISCONNECTED;
            break;
          }
        }
        (void)rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(2));
        vTaskDelay(1);
        break;

      case AGENT_DISCONNECTED:
        destroy_entities();
        state = AGENT_WAITING;
        break;
    }
  }
}
