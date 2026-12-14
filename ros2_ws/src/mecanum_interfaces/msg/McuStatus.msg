# MCU health and safety state, Pico -> Pi, published at 5 Hz.

uint8 STATE_BOOT = 0
uint8 STATE_IDLE = 1            # link up, no command received yet
uint8 STATE_RUNNING = 2         # commands arriving, motors enabled
uint8 STATE_WATCHDOG_STOP = 3   # command timeout: motors braked
uint8 STATE_ESTOP = 4           # e-stop pressed, or released but not yet re-armed
uint8 STATE_FAULT = 5           # see fault_flags

uint16 FAULT_PCA9685 = 1        # motor PWM chip not answering on I2C
uint16 FAULT_ADC = 2            # battery ADC not answering
uint16 FAULT_LOW_BATTERY = 4
uint16 FAULT_HW_WATCHDOG_RESET = 8   # last boot was caused by the hardware watchdog

std_msgs/Header header
uint8 state
uint16 fault_flags
bool estop_pressed
uint32 uptime_ms
uint32 cmd_received            # WheelCommands received since boot
uint32 cmd_timeouts            # times the command watchdog has stopped the motors
uint32 last_cmd_age_ms
float32 battery_voltage        # V
float32 mcu_temperature        # degC (RP2350 die sensor)
