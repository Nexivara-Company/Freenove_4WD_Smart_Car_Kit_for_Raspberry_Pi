#include "pca9685.h"

#include "config.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define REG_MODE1      0x00
#define REG_MODE2      0x01
#define REG_LED0_ON_L  0x06
#define REG_ALL_OFF_H  0xFD
#define REG_PRESCALE   0xFE

#define MODE1_SLEEP    0x10
#define MODE1_AI       0x20
#define MODE1_RESTART  0x80
#define MODE2_OUTDRV   0x04
#define FULL_BIT       0x10   // bit 4 of *_H: full on / full off

static bool write_regs(uint8_t reg, const uint8_t *data, size_t len)
{
  uint8_t buf[5];
  if (len > 4) {
    return false;
  }
  buf[0] = reg;
  for (size_t i = 0; i < len; i++) {
    buf[i + 1] = data[i];
  }
  int n = i2c_write_timeout_us(I2C_PORT, PCA9685_ADDR, buf, len + 1, false, I2C_TIMEOUT_US);
  return n == (int)(len + 1);
}

static bool write_reg(uint8_t reg, uint8_t value)
{
  return write_regs(reg, &value, 1);
}

bool pca9685_all_off(void)
{
  return write_reg(REG_ALL_OFF_H, FULL_BIT);
}

bool pca9685_init(void)
{
  // Outputs off first: the chip keeps its last PWM across a Pico reset.
  if (!pca9685_all_off()) {
    return false;
  }
  const uint8_t prescale = (uint8_t)(25000000.0f / (4096.0f * PCA9685_PWM_HZ) + 0.5f) - 1;
  bool ok = write_reg(REG_MODE1, MODE1_SLEEP | MODE1_AI);   // prescale only writable asleep
  ok = ok && write_reg(REG_PRESCALE, prescale);
  ok = ok && write_reg(REG_MODE2, MODE2_OUTDRV);
  ok = ok && write_reg(REG_MODE1, MODE1_AI);                // wake
  sleep_us(600);                                            // oscillator start-up
  ok = ok && write_reg(REG_MODE1, MODE1_AI | MODE1_RESTART);
  ok = ok && pca9685_all_off();
  return ok;
}

bool pca9685_set_duty(uint8_t channel, uint16_t duty)
{
  uint8_t d[4] = {0, 0, 0, 0};
  if (duty == 0) {
    d[3] = FULL_BIT;                       // full off
  } else if (duty >= 4095) {
    d[1] = FULL_BIT;                       // full on (brake when both pins of a motor)
  } else {
    d[2] = duty & 0xFF;
    d[3] = (duty >> 8) & 0x0F;
  }
  return write_regs(REG_LED0_ON_L + 4 * channel, d, 4);
}

bool pca9685_set_pulse_us(uint8_t channel, float pulse_us)
{
  const float period_us = 1000000.0f / PCA9685_PWM_HZ;
  float ticks = pulse_us * 4096.0f / period_us;
  if (ticks < 1.0f) {
    ticks = 1.0f;
  }
  if (ticks > 4094.0f) {
    ticks = 4094.0f;
  }
  return pca9685_set_duty(channel, (uint16_t)ticks);
}
