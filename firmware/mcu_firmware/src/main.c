// Pico 2 W firmware for the Freenove mecanum robot.
// FreeRTOS + micro-ROS over USB serial. See ../README.md.
//
// Tasks (higher number = higher priority):
//   control  4  100 Hz  motors, servos, battery, e-stop, command watchdog, HW watchdog
//   ros      3          micro-ROS agent connection, subscriptions, publishers
//   sensor   2   50 Hz  ultrasonic, line sensors

#include <rmw_microros/rmw_microros.h>

#include "FreeRTOS.h"
#include "hw.h"
#include "pico/stdlib.h"
#include "shared.h"
#include "task.h"
#include "tasks.h"
#include "usb_transport.h"

// Fatal errors: stop everything and let the hardware watchdog (fed only by
// the control task) reset the chip within HW_WATCHDOG_MS. main() then turns
// every PCA9685 output off before anything else runs.
static void fatal_hang(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  (void)name;
  fatal_hang();
}

void vApplicationMallocFailedHook(void)
{
  fatal_hang();
}

int main(void)
{
  // Motors off before anything else: after a watchdog reset the PCA9685
  // still holds the last PWM values.
  hw_init_bus();
  (void)hw_motors_init();

  stdio_init_all();  // USB CDC only (see CMakeLists.txt); carries micro-ROS, nothing else

  rmw_uros_set_custom_transport(true, NULL, usb_transport_open, usb_transport_close,
    usb_transport_write, usb_transport_read);

  shared_init();

  xTaskCreate(control_task, "control", 1024, NULL, 4, NULL);
  xTaskCreate(ros_task, "ros", 4096, NULL, 3, NULL);
  xTaskCreate(sensor_task, "sensor", 512, NULL, 2, NULL);

  vTaskStartScheduler();
  for (;;) {
  }
}
