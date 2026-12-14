#include "hw.h"

#include <math.h>

#include "config.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "pca9685.h"
#include "pico/stdlib.h"

static const uint8_t kChFwd[NUM_WHEELS] = MOTOR_CH_FWD;
static const uint8_t kChRev[NUM_WHEELS] = MOTOR_CH_REV;
static const int8_t kDir[NUM_WHEELS] = MOTOR_DIR;

static volatile uint64_t s_echo_rise_us;
static volatile uint64_t s_echo_fall_us;

static void echo_irq(uint gpio, uint32_t events)
{
  if (gpio != PIN_US_ECHO) {
    return;
  }
  if (events & GPIO_IRQ_EDGE_RISE) {
    s_echo_rise_us = time_us_64();
  }
  if (events & GPIO_IRQ_EDGE_FALL) {
    s_echo_fall_us = time_us_64();
  }
}

static void input_pin(uint pin, bool pull_up)
{
  gpio_init(pin);
  gpio_set_dir(pin, GPIO_IN);
  if (pull_up) {
    gpio_pull_up(pin);
  } else {
    gpio_pull_down(pin);
  }
}

void hw_init_bus(void)
{
  i2c_init(I2C_PORT, I2C_BAUD);
  gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
  gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
  gpio_pull_up(PIN_I2C_SDA);
  gpio_pull_up(PIN_I2C_SCL);

  gpio_init(PIN_US_TRIG);
  gpio_set_dir(PIN_US_TRIG, GPIO_OUT);
  gpio_put(PIN_US_TRIG, 0);
  input_pin(PIN_US_ECHO, false);
  gpio_set_irq_enabled_with_callback(PIN_US_ECHO, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
    true, &echo_irq);

  input_pin(PIN_LINE_LEFT, false);
  input_pin(PIN_LINE_CENTER, false);
  input_pin(PIN_LINE_RIGHT, false);

#if PIN_ESTOP >= 0
  input_pin(PIN_ESTOP, true);
#endif

  adc_init();
  adc_set_temp_sensor_enabled(true);
}

bool hw_motors_init(void)
{
  return pca9685_init();
}

bool hw_motors_apply(const float vel[NUM_WHEELS])
{
  bool ok = true;
  for (int k = 0; k < NUM_WHEELS; k++) {
    const float v = vel[k] * kDir[k];
    const float frac = fminf(fabsf(v) / WHEEL_MAX_VEL, 1.0f);
    if (frac < 0.01f) {
      // Brake: both inputs high, as the Freenove code does.
      ok &= pca9685_set_duty(kChFwd[k], 4095);
      ok &= pca9685_set_duty(kChRev[k], 4095);
      continue;
    }
    const uint16_t duty = (uint16_t)(MOTOR_MIN_DUTY + frac * (MOTOR_MAX_DUTY - MOTOR_MIN_DUTY));
    if (v > 0) {
      ok &= pca9685_set_duty(kChRev[k], 0);
      ok &= pca9685_set_duty(kChFwd[k], duty);
    } else {
      ok &= pca9685_set_duty(kChFwd[k], 0);
      ok &= pca9685_set_duty(kChRev[k], duty);
    }
  }
  return ok;
}

static float clampf(float x, float lo, float hi)
{
  return x < lo ? lo : (x > hi ? hi : x);
}

bool hw_servos_apply(float pan_rad, float tilt_rad)
{
  // 0 rad = 90 deg (centred). Freenove maps angle to pulse with 0.09 deg/us.
  const float pan_deg = clampf(90.0f + pan_rad * 57.29578f, PAN_MIN_DEG, PAN_MAX_DEG);
  const float tilt_deg = clampf(90.0f + tilt_rad * 57.29578f, TILT_MIN_DEG, TILT_MAX_DEG);
  const float pan_us = 2500.0f - (pan_deg + SERVO_ERROR_DEG) / 0.09f;
  const float tilt_us = 500.0f + (tilt_deg + SERVO_ERROR_DEG) / 0.09f;
  bool ok = pca9685_set_pulse_us(SERVO_CH_PAN, pan_us);
  ok &= pca9685_set_pulse_us(SERVO_CH_TILT, tilt_us);
  return ok;
}

bool hw_read_battery(float *volts)
{
  // ADS7830 single-ended command for the channel (see Code/Server-pi5/ADC.py).
  const uint8_t ch = BATTERY_ADC_CH;
  const uint8_t cmd = 0x84 | ((((ch << 2) | (ch >> 1)) & 0x07) << 4);
  uint8_t value = 0;
  if (i2c_write_timeout_us(I2C_PORT, ADS7830_ADDR, &cmd, 1, false, I2C_TIMEOUT_US) != 1) {
    return false;
  }
  if (i2c_read_timeout_us(I2C_PORT, ADS7830_ADDR, &value, 1, false, I2C_TIMEOUT_US) != 1) {
    return false;
  }
  *volts = value / 255.0f * 3.3f * BATTERY_DIVIDER;
  return true;
}

float hw_read_temperature(void)
{
  adc_select_input(4);  // internal temperature sensor (RP2350A: input 4)
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += adc_read();
  }
  const float v = (sum / 8.0f) * 3.3f / 4096.0f;
  return 27.0f - (v - 0.706f) / 0.001721f;
}

bool hw_estop_pressed(void)
{
#if PIN_ESTOP >= 0
  return gpio_get(PIN_ESTOP) == ESTOP_ACTIVE_HIGH;
#else
  return false;
#endif
}

void hw_read_line(bool *left, bool *center, bool *right)
{
  *left = gpio_get(PIN_LINE_LEFT) == LINE_ACTIVE_HIGH;
  *center = gpio_get(PIN_LINE_CENTER) == LINE_ACTIVE_HIGH;
  *right = gpio_get(PIN_LINE_RIGHT) == LINE_ACTIVE_HIGH;
}

void hw_ultrasonic_trigger(void)
{
  s_echo_rise_us = 0;
  s_echo_fall_us = 0;
  gpio_put(PIN_US_TRIG, 1);
  busy_wait_us_32(10);
  gpio_put(PIN_US_TRIG, 0);
}

float hw_ultrasonic_result(void)
{
  const uint64_t rise = s_echo_rise_us;
  const uint64_t fall = s_echo_fall_us;
  if (rise == 0 || fall <= rise || (fall - rise) > US_TIMEOUT_US) {
    return -1.0f;
  }
  return (float)(fall - rise) * 343.0f / 2.0f / 1e6f;  // speed of sound ~343 m/s
}
