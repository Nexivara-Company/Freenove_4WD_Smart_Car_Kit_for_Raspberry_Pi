# Camera / ultrasonic pan-tilt target, Pi -> Pico.
# 0 rad = centred; pan positive = left, tilt positive = up. The MCU clamps to its limits.

std_msgs/Header header
float32 pan     # rad
float32 tilt    # rad
