// micro-ROS custom transport over the Pico's USB CDC (ADR-008), plus the
// POSIX time functions micro-ROS expects. Nothing else may print to stdio:
// any stray byte corrupts the XRCE-DDS stream.

#include <stdio.h>
#include <time.h>

#include "FreeRTOS.h"
#include "pico/stdlib.h"
#include "task.h"
#include "usb_transport.h"

int clock_gettime(clockid_t unused, struct timespec *tp)
{
  (void)unused;
  const uint64_t us = time_us_64();
  tp->tv_sec = us / 1000000;
  tp->tv_nsec = (us % 1000000) * 1000;
  return 0;
}

// Same signature as micro_ros_raspberrypi_pico_sdk's transport.
void usleep(uint64_t us)
{
  if (us >= 1000) {
    vTaskDelay(pdMS_TO_TICKS(us / 1000));
  } else {
    sleep_us(us);
  }
}

bool usb_transport_open(struct uxrCustomTransport *transport)
{
  (void)transport;
  return true;  // stdio_usb is initialised in main()
}

bool usb_transport_close(struct uxrCustomTransport *transport)
{
  (void)transport;
  return true;
}

size_t usb_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len,
  uint8_t *err)
{
  (void)transport;
  for (size_t i = 0; i < len; i++) {
    putchar_raw(buf[i]);
  }
  stdio_flush();
  *err = 0;
  return len;
}

size_t usb_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len,
  int timeout_ms, uint8_t *err)
{
  (void)transport;
  const uint64_t deadline = time_us_64() + (uint64_t)timeout_ms * 1000;
  for (size_t i = 0; i < len; i++) {
    const int64_t left = (int64_t)(deadline - time_us_64());
    if (left <= 0) {
      *err = 1;
      return i;
    }
    const int c = getchar_timeout_us((uint32_t)left);
    if (c == PICO_ERROR_TIMEOUT) {
      *err = 1;
      return i;
    }
    buf[i] = (uint8_t)c;
  }
  return len;
}
