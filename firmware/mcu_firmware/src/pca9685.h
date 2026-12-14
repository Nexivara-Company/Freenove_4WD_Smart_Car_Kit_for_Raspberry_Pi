#pragma once
#include <stdbool.h>
#include <stdint.h>

// Returns false if the chip does not answer.
bool pca9685_init(void);
// All 16 outputs fully off in one write (used at boot and on faults).
bool pca9685_all_off(void);
// duty 0..4095 (0 = fully off, 4095 = fully on).
bool pca9685_set_duty(uint8_t channel, uint16_t duty);
bool pca9685_set_pulse_us(uint8_t channel, float pulse_us);
