// Pin map, channel map and tuning for the Pico 2 W on the Freenove car board.
//
// The Pico replaces the Pi on the board's 40-pin header through a GPIO
// adapter (ADR-007). The "Pi BCM" column is what the original Freenove code
// uses (Code/Server; Code/Server-pi5 before the 2025 Freenove update); the
// Pico GP number is what you wire it to.
// GP numbers are a PROPOSAL: change them to match the adapter as built and
// record it in the Hardware BOM & Wiring doc.
//
// R5: measure every line before connecting. The HC-SR04 echo is 5 V and
// needs a divider/level shifter before it reaches a Pico pin.

#pragma once

// ---- I2C (PCA9685 motor/servo PWM at 0x40, ADS7830 ADC at 0x48) ----------
//                         Pi BCM   Pico
#define I2C_PORT           i2c0
#define PIN_I2C_SDA        4     // BCM2  (pin 3)
#define PIN_I2C_SCL        5     // BCM3  (pin 5)
#define I2C_BAUD           400000
#define I2C_TIMEOUT_US     2000

#define PCA9685_ADDR       0x40
#define PCA9685_PWM_HZ     50    // shared with the servos, so 50 Hz like Freenove
#define ADS7830_ADDR       0x48

// ---- Ultrasonic (HC-SR04) -------------------------------------------------
#define PIN_US_TRIG        6     // BCM27 (pin 13)
#define PIN_US_ECHO        7     // BCM22 (pin 15)  5 V! level-shift
#define US_TIMEOUT_US      25000 // ~4 m round trip
#define US_MIN_RANGE_M     0.02f
#define US_MAX_RANGE_M     3.0f
#define US_FOV_RAD         0.26f

// ---- IR line sensors ------------------------------------------------------
#define PIN_LINE_LEFT      8     // BCM14 (pin 8)
#define PIN_LINE_CENTER    9     // BCM15 (pin 10)
#define PIN_LINE_RIGHT     10    // BCM23 (pin 16)
#define LINE_ACTIVE_HIGH   1     // 1: pin high = line seen

// ---- E-stop sense ---------------------------------------------------------
// The e-stop cuts motor power in hardware; this input only lets the firmware
// know, latch, and report it. Wire the e-stop's auxiliary NC contact between
// this pin and GND: pressed = contact open = pin pulled high.
#define PIN_ESTOP          11    // -1 to disable
#define ESTOP_ACTIVE_HIGH  1

// ---- Motors (PCA9685 channels, from Code/Server/motor.py) ----------------
// For each wheel: the channel that is PWM'd to go forward, and the one for reverse.
// Order FL, FR, RL, RR.
#define MOTOR_CH_FWD       {1, 7, 2, 5}
#define MOTOR_CH_REV       {0, 6, 3, 4}
#define MOTOR_DIR          {1, 1, 1, 1}   // flip a wheel with -1 if it runs backwards

#define WHEEL_MAX_VEL      20.0f   // rad/s at full PWM (GUESS, keep = dimensions.yaml max_velocity)
#define MOTOR_MIN_DUTY     500     // PWM counts below which a TT motor does not turn (GUESS)
#define MOTOR_MAX_DUTY     4095

// ---- Pan-tilt servos (PCA9685 channels 8/9, Code/Server/servo.py) --------
#define SERVO_CH_PAN       8
#define SERVO_CH_TILT      9
#define PAN_MIN_DEG        10.0f
#define PAN_MAX_DEG        170.0f
#define TILT_MIN_DEG       80.0f   // Freenove keeps tilt above ~80 deg to avoid the chassis
#define TILT_MAX_DEG       150.0f
#define SERVO_ERROR_DEG    10.0f   // Freenove's mounting offset

// ---- Battery (ADS7830 channel 2, Code/Server/adc.py) ----------------------
// These values are for connection board PCB V1.0 (3.3 V reference, x3 divider).
// PCB V2.0 uses a 5.2 V reference and a x2 divider: change BATTERY_DIVIDER and
// the 3.3f reference in hw_read_battery() (hw.c) if you have a V2.0 board.
#define BATTERY_ADC_CH     2
#define BATTERY_DIVIDER    3.0f
#define BATTERY_LOW_V      6.4f    // 2S Li-ion

// ---- Safety timing (Gate 1: brake within 200 ms of the last command) ------
#define CMD_TIMEOUT_MS     150     // + one 10 ms control tick + I2C write < 200 ms
#define CONTROL_PERIOD_MS  10      // 100 Hz
#define HW_WATCHDOG_MS     300     // chip reset if the control task stalls

// ---- Publish rates (multiples of the 20 ms micro-ROS timer) ---------------
#define ROS_TIMER_MS       20      // wheel_state 50 Hz
#define LINE_EVERY_N       2       // 25 Hz
#define RANGE_EVERY_N      5       // 10 Hz
#define STATUS_EVERY_N     10      // 5 Hz
