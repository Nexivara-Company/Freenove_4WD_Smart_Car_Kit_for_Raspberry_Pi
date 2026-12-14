# Wheel state, Pico -> Pi, published at 50 Hz.
# Order: FL, FR, RL, RR (see WheelCommand).

uint8 SOURCE_COMMAND_ECHO = 0   # no encoders yet: velocity is what the MCU actually applied
uint8 SOURCE_ENCODER = 1        # measured (Project 2 onwards)

std_msgs/Header header
uint8 source
uint32 last_cmd_seq        # seq of the last WheelCommand the MCU applied
float32[4] velocity        # rad/s (0 while the watchdog or e-stop holds the motors)
float32[4] position        # rad, integrated from velocity
