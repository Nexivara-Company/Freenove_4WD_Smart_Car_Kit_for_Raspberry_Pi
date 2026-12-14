# Wheel velocity command, Pi -> Pico, sent every controller cycle (50 Hz).
# Wheel order everywhere in this project: front-left, front-right, rear-left, rear-right.
# Positive = the wheel turns so that the robot moves forward.

uint8 FL = 0
uint8 FR = 1
uint8 RL = 2
uint8 RR = 3

std_msgs/Header header
uint32 seq                 # increments by 1 per message; lets the MCU count drops
float32[4] velocity        # rad/s
