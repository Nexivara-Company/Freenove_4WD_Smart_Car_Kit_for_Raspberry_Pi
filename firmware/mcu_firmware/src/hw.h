// Board-level helpers: motors, servos, battery, temperature, GPIO sensors.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define NUM_WHEELS 4  // FL, FR, RL, RR

void hw_init_bus(void);                       // I2C + GPIO + ADC
bool hw_motors_init(void);                    // PCA9685 init, all off
// Velocities in rad/s, already clamped. All zero = brake.
bool hw_motors_apply(const float vel[NUM_WHEELS]);
bool hw_servos_apply(float pan_rad, float tilt_rad);
bool hw_read_battery(float *volts);
float hw_read_temperature(void);
bool hw_estop_pressed(void);
void hw_read_line(bool *left, bool *center, bool *right);

// Ultrasonic: trigger, then read the result >= 30 ms later.
void hw_ultrasonic_trigger(void);
// Returns range in metres, or a negative value if no echo.
float hw_ultrasonic_result(void);
