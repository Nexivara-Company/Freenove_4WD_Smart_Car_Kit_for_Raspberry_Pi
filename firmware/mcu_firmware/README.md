# Pico 2 W firmware (FreeRTOS + micro-ROS)

Runs the robot's lowest layer: motor PWM through the PCA9685, pan-tilt servos,
ultrasonic sensor, IR line sensors, battery reading, e-stop sense and the
watchdogs. It talks to the Pi 5 over USB serial through the micro-ROS agent (ADR-008).

## Topics

| Direction | Topic | Type | Rate |
|---|---|---|---|
| Pi → Pico | `/mcu/wheel_command` | `mecanum_interfaces/WheelCommand` | 50 Hz (best effort) |
| Pi → Pico | `/mcu/pan_tilt` | `mecanum_interfaces/PanTilt` | on change |
| Pico → Pi | `/mcu/wheel_state` | `mecanum_interfaces/WheelState` | 50 Hz |
| Pico → Pi | `/mcu/status` | `mecanum_interfaces/McuStatus` | 5 Hz |
| Pico → Pi | `/mcu/line_sensors` | `mecanum_interfaces/LineSensors` | 25 Hz |
| Pico → Pi | `/mcu/range` | `sensor_msgs/Range` | 10 Hz |

## Safety behaviour

| Event | What happens | Time |
|---|---|---|
| No `WheelCommand` for 150 ms (link lost, Pi hung, agent killed) | Motors braked, state `WATCHDOG_STOP` | ≤ 160 ms (Gate 1 limit: 200 ms) |
| E-stop pressed | Motor power cut in hardware; firmware zeros PWM and latches `ESTOP` | Immediate (hardware) |
| E-stop released | Stays latched until a **zero** command arrives | — |
| PCA9685 not answering | `FAULT`, re-initialised once a second | — |
| Control task stalls, stack overflow, out of memory | Hardware watchdog resets the chip, and boot turns all PWM outputs off first | ≤ 300 ms |

The motor stop doesn't depend on the micro-ROS task. Only the 100 Hz control
task decides what the motors get.

## Pin map

The map is in [`src/config.h`](src/config.h). Motor and servo channels and the battery ADC
come from the Freenove code (`Code/Server`). The battery values assume connection board
PCB V1.0; see the note in `config.h` for V2.0. **The Pico GP numbers are a proposal:**
set them to match the GPIO adapter as built. Before you connect anything, measure every
line (R5). The HC-SR04 echo is 5 V and needs a divider.

Tuning values marked GUESS (`WHEEL_MAX_VEL`, `MOTOR_MIN_DUTY`) need measuring.
`WHEEL_MAX_VEL` must match `max_velocity` in `mecanum_description/config/dimensions.yaml`.

## Build

### 1. Toolchain and sources

```bash
sudo apt install cmake gcc-arm-none-eabi libnewlib-arm-none-eabi build-essential
git clone -b 2.1.1 https://github.com/raspberrypi/pico-sdk.git && (cd pico-sdk && git submodule update --init)
git clone https://github.com/raspberrypi/FreeRTOS-Kernel.git
export PICO_SDK_PATH=$PWD/pico-sdk FREERTOS_KERNEL_PATH=$PWD/FreeRTOS-Kernel
```

### 2. micro-ROS static library (the week-1 spike, risk R2)

The precompiled `libmicroros` in `micro_ros_raspberrypi_pico_sdk` targets the
RP2040 (Cortex-M0+) and doesn't contain our messages. You need to rebuild it:

1. Clone `micro-ROS/micro_ros_raspberrypi_pico_sdk` (branch `jazzy`).
2. Copy `ros2_ws/src/mecanum_interfaces` into
   `microros_static_library/library_generation/extra_packages/`.
3. In the toolchain file, change `-mcpu=cortex-m0plus` to
   `-mcpu=cortex-m33 -mfloat-abi=softfp -mfpu=fpv5-sp-d16` (it must match the
   Pico SDK's RP2350 flags).
4. Run the builder:
   `docker run -it --rm -v $(pwd):/project microros/micro_ros_static_library_builder:jazzy`
5. Point `MICROROS_LIB_PATH` at the resulting `libmicroros` folder.

If the micro-ROS build or runtime on the RP2350 doesn't work out, use the ESP32-S3
fallback. Only `hw.c`, `pca9685.c` and `usb_transport.c` touch the Pico SDK.

### 3. Firmware

```bash
cmake -B build -DMICROROS_LIB_PATH=/path/to/libmicroros
cmake --build build -j
```

To flash, hold BOOTSEL, plug in USB, and copy `build/mcu_firmware.uf2` to the `RP2350` drive.

### 4. Run

On the Pi:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
ros2 topic echo /mcu/status
```

`mecanum_bringup` starts the agent for you with `use_sim:=false`.

Don't run `tools/pico_health_check.py` with this firmware: that needs MicroPython.
`tools/pico_health_host.py` only confirms that the USB link is up.
