# ROS 2 workspace: Freenove mecanum robot (Project 1)

ROS 2 Jazzy, Ubuntu 24.04. The same launch file drives the MuJoCo twin and the
real robot; `use_sim` is the only switch.

| Package | What |
|---|---|
| `mecanum_interfaces` | `WheelCommand`, `WheelState`, `McuStatus`, `LineSensors`, `PanTilt` |
| `mecanum_description` | URDF/xacro, `config/dimensions.yaml`, generated MuJoCo model |
| `mecanum_hardware` | ros2_control `SystemInterface` that exchanges `/mcu/*` topics with the Pico (or the sim) |
| `mecanum_bringup` | launch, controller and twist_mux config, MuJoCo MCU simulator |

```
teleop ─► twist_mux ─► cmd_vel_stamper ─► mecanum_drive_controller ─► mecanum_hardware
                                                                         │  /mcu/wheel_command
                                              use_sim:=true  ┌───────────┴───────────┐ use_sim:=false
                                                   mujoco_mcu_sim        micro_ros_agent ─USB─► Pico 2 W
```

## Quick start (simulation)

```bash
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-twist-mux \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro python3-yaml
pip install mujoco          # inside a venv if your distro requires it
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch mecanum_bringup bringup.launch.py use_sim:=true
# second terminal
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_key
```

Hold `Shift` in teleop_twist_keyboard to strafe sideways.

## Real robot

1. Flash the firmware (`firmware/mcu_firmware/README.md`).
2. Build `micro_ros_agent` into the workspace (micro_ros_setup), or run it from its Docker image.
3. Run: `ros2 launch mecanum_bringup bringup.launch.py use_sim:=false serial_port:=/dev/ttyACM0`

## Checking the Gate 1 criteria

- **Watchdog (criterion 2):** while driving, kill the agent or pull the USB cable. `/mcu/status` should show
  `WATCHDOG_STOP`, and `cmd_timeouts` goes up. In the sim, kill `cmd_vel_stamper` or the controller.
- **Link rate (criterion 3):** `ros2 topic hz /mcu/wheel_command` and `/mcu/wheel_state` should be 50 Hz.
- **E-stop in sim:** `ros2 topic pub --once /mcu/estop_sim std_msgs/Bool "{data: true}"`, then
  `false`. The sim re-arms only after a zero command.

## Dimensions

Every value in `mecanum_description/config/dimensions.yaml` is a **guess**, and each one
says how to measure it. The URDF, the MuJoCo model and the controller kinematics all read
that file, so you only change it in one place.
