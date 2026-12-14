#!/usr/bin/env python3
"""MuJoCo stand-in for the Pico 2 W.

Speaks exactly the Pico's topics, so mecanum_hardware and the controllers are
the same code in sim and on the robot:

  sub  /mcu/wheel_command  mecanum_interfaces/WheelCommand
  sub  /mcu/pan_tilt       mecanum_interfaces/PanTilt   (accepted, not modelled)
  sub  /mcu/estop_sim      std_msgs/Bool                (sim only: press/release the e-stop)
  pub  /mcu/wheel_state    mecanum_interfaces/WheelState  50 Hz
  pub  /mcu/status         mecanum_interfaces/McuStatus    5 Hz
  pub  /mcu/range          sensor_msgs/Range              10 Hz (ray cast)
  pub  /mcu/line_sensors   mecanum_interfaces/LineSensors 20 Hz (always false)

It reproduces the firmware's safety behaviour: command watchdog (motors stop
cmd_timeout_ms after the last command) and a latched e-stop that re-arms only
after release AND a zero command.

Needs: pip install mujoco   (the viewer also needs a display; use headless:=true otherwise)
"""
import math
import os
import time

import mujoco
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from mecanum_interfaces.msg import LineSensors, McuStatus, PanTilt, WheelCommand, WheelState
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool

WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


class MujocoMcuSim(Node):
    def __init__(self):
        super().__init__("mujoco_mcu_sim")
        share = get_package_share_directory("mecanum_description")
        model_path = self.declare_parameter(
            "model_path", os.path.join(share, "mjcf", "mecanum.xml")).value
        dims_path = self.declare_parameter(
            "dimensions_path", os.path.join(share, "config", "dimensions.yaml")).value
        self.headless = self.declare_parameter("headless", False).value
        self.cmd_timeout = self.declare_parameter("cmd_timeout_ms", 150).value / 1000.0

        with open(dims_path, encoding="utf-8") as f:
            d = yaml.safe_load(f)
        self.r = d["wheel"]["radius"]
        self.lxy = (d["wheel"]["separation_x"] + d["wheel"]["separation_y"]) / 2
        self.vmax = d["wheel"]["max_velocity"]
        self.range_min = d["ultrasonic"]["min_range"]
        self.range_max = d["ultrasonic"]["max_range"]
        self.fov = d["ultrasonic"]["field_of_view"]

        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.yaw_adr = self.model.joint("base_yaw").qposadr[0]
        self.act = {n: self.model.actuator(n).id for n in ("vx", "vy", "wz")}
        self.wheel_act = [self.model.actuator(f"{n}_wheel").id for n in WHEELS]
        self.us_site = self.model.site("ultrasonic").id
        self.base_body = self.model.body("base_link").id
        self._geomid = np.zeros((1, 1), dtype=np.int32)

        self.viewer = None
        if not self.headless:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)

        # MCU state, mirroring the firmware.
        self.boot = time.monotonic()
        self.cmd = [0.0] * 4
        self.cmd_seq = 0
        self.last_cmd_time = None
        self.cmd_received = 0
        self.cmd_timeouts = 0
        self.timed_out = True
        self.estop_pressed = False
        self.estop_latched = False
        self.applied = [0.0] * 4
        self.position = [0.0] * 4

        status_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(WheelCommand, "/mcu/wheel_command", self.on_cmd,
                                 qos_profile_sensor_data)
        self.create_subscription(PanTilt, "/mcu/pan_tilt", lambda _m: None, 10)
        self.create_subscription(Bool, "/mcu/estop_sim", self.on_estop, 10)
        self.state_pub = self.create_publisher(WheelState, "/mcu/wheel_state",
                                               qos_profile_sensor_data)
        self.status_pub = self.create_publisher(McuStatus, "/mcu/status", status_qos)
        self.range_pub = self.create_publisher(Range, "/mcu/range", qos_profile_sensor_data)
        self.line_pub = self.create_publisher(LineSensors, "/mcu/line_sensors",
                                              qos_profile_sensor_data)

        self.tick = 0
        self.last_wall = time.monotonic()
        self.create_timer(0.01, self.step)  # 100 Hz control tick, physics catches up to wall time
        self.get_logger().info(f"MuJoCo MCU sim up: {model_path}")

    # ---- inputs ----------------------------------------------------------
    def on_cmd(self, msg):
        self.cmd = [max(-self.vmax, min(self.vmax, float(v))) for v in msg.velocity]
        self.cmd_seq = msg.seq
        self.last_cmd_time = time.monotonic()
        self.cmd_received += 1
        # Re-arm after an e-stop only once released and commanded to zero.
        if self.estop_latched and not self.estop_pressed and all(v == 0.0 for v in self.cmd):
            self.estop_latched = False
            self.get_logger().info("E-stop re-armed")

    def on_estop(self, msg):
        self.estop_pressed = bool(msg.data)
        if self.estop_pressed:
            self.estop_latched = True
        self.get_logger().warn(f"Sim e-stop {'PRESSED' if self.estop_pressed else 'released'}")

    # ---- main loop -------------------------------------------------------
    def mcu_state(self):
        if self.estop_latched:
            return McuStatus.STATE_ESTOP
        if self.last_cmd_time is None:
            return McuStatus.STATE_IDLE
        if self.timed_out:
            return McuStatus.STATE_WATCHDOG_STOP
        return McuStatus.STATE_RUNNING

    def step(self):
        now = time.monotonic()
        dt = now - self.last_wall
        self.last_wall = now

        # Command watchdog, same rule as the firmware.
        age = math.inf if self.last_cmd_time is None else now - self.last_cmd_time
        timed_out = age > self.cmd_timeout
        if timed_out and not self.timed_out and self.last_cmd_time is not None:
            self.cmd_timeouts += 1
            self.get_logger().warn(f"Command watchdog: no command for {age*1000:.0f} ms, motors stopped")
        self.timed_out = timed_out

        stop = timed_out or self.estop_latched
        self.applied = [0.0] * 4 if stop else list(self.cmd)
        for k in range(4):
            self.position[k] += self.applied[k] * dt

        # Mecanum forward kinematics (FL, FR, RL, RR), same convention as
        # mecanum_drive_controller.
        fl, fr, rl, rr = self.applied
        vx = self.r / 4 * (fl + fr + rl + rr)
        vy = self.r / 4 * (-fl + fr + rl - rr)
        wz = self.r / (4 * self.lxy) * (-fl + fr - rl + rr)
        yaw = self.data.qpos[self.yaw_adr]
        c, s = math.cos(yaw), math.sin(yaw)
        self.data.ctrl[self.act["vx"]] = c * vx - s * vy
        self.data.ctrl[self.act["vy"]] = s * vx + c * vy
        self.data.ctrl[self.act["wz"]] = wz
        for k, a in enumerate(self.wheel_act):
            self.data.ctrl[a] = self.applied[k]

        n = max(1, round(dt / self.model.opt.timestep))
        for _ in range(min(n, 50)):  # cap catch-up after a stall
            mujoco.mj_step(self.model, self.data)
        if self.viewer is not None:
            if self.viewer.is_running():
                self.viewer.sync()

        self.tick += 1
        stamp = self.get_clock().now().to_msg()
        if self.tick % 2 == 0:
            self.publish_state(stamp)
        if self.tick % 5 == 0:
            self.publish_line(stamp)
        if self.tick % 10 == 0:
            self.publish_range(stamp)
        if self.tick % 20 == 0:
            self.publish_status(stamp, age)

    # ---- outputs ---------------------------------------------------------
    def publish_state(self, stamp):
        m = WheelState()
        m.header.stamp = stamp
        m.header.frame_id = "base_link"
        m.source = WheelState.SOURCE_COMMAND_ECHO
        m.last_cmd_seq = self.cmd_seq
        m.velocity = [float(v) for v in self.applied]
        m.position = [float(p) for p in self.position]
        self.state_pub.publish(m)

    def publish_status(self, stamp, age):
        m = McuStatus()
        m.header.stamp = stamp
        m.state = self.mcu_state()
        m.estop_pressed = self.estop_pressed
        m.uptime_ms = int((time.monotonic() - self.boot) * 1000)
        m.cmd_received = self.cmd_received
        m.cmd_timeouts = self.cmd_timeouts
        m.last_cmd_age_ms = 0xFFFFFFFF if math.isinf(age) else int(age * 1000)
        m.battery_voltage = 7.8
        m.mcu_temperature = 35.0
        self.status_pub.publish(m)

    def publish_range(self, stamp):
        pnt = self.data.site_xpos[self.us_site].copy()
        vec = self.data.site_xmat[self.us_site].reshape(3, 3)[:, 0].copy()
        dist = mujoco.mj_ray(self.model, self.data, pnt, vec, None, 1,
                             self.base_body, self._geomid)
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = "ultrasonic_link"
        m.radiation_type = Range.ULTRASOUND
        m.field_of_view = float(self.fov)
        m.min_range = float(self.range_min)
        m.max_range = float(self.range_max)
        m.range = float(dist) if 0 <= dist <= self.range_max else math.inf
        self.range_pub.publish(m)

    def publish_line(self, stamp):
        m = LineSensors()
        m.header.stamp = stamp
        m.header.frame_id = "base_link"
        self.line_pub.publish(m)

    def close(self):
        if self.viewer is not None:
            self.viewer.close()


def main():
    rclpy.init()
    node = MujocoMcuSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
