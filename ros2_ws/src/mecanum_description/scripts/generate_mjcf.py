#!/usr/bin/env python3
"""Generate the MuJoCo model (MJCF) of the mecanum robot from dimensions.yaml.

Planar-base version (brief scope): the base has three joints, slide x,
slide y and hinge yaw, driven by velocity actuators, so the body moves
exactly as the mecanum kinematics say. The wheels are hinge joints that
spin for display only and do not touch the floor (no roller model).

    generate_mjcf.py <dimensions.yaml> <output.xml>

Run at build time by CMake; the result is installed to
share/mecanum_description/mjcf/mecanum.xml.
"""
import sys

import yaml

TEMPLATE = """<mujoco model="mecanum_robot">
  <!-- GENERATED from config/dimensions.yaml by scripts/generate_mjcf.py. Do not edit. -->
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
  </visual>

  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.82 0.82" rgb2="0.72 0.72 0.72" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
    <material name="chassis" rgba="0.12 0.12 0.12 1"/>
    <material name="wheel" rgba="0.95 0.75 0.10 1"/>
    <material name="sensor" rgba="0.20 0.40 0.85 1"/>
    <material name="obstacle" rgba="0.70 0.30 0.25 1"/>
  </asset>

  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="5 5 0.1" material="grid"/>

    <!-- A few obstacles so the ultrasonic ray has something to see. -->
    <geom name="wall_front" type="box" pos="1.5 0 0.15" size="0.02 1.0 0.15" material="obstacle"/>
    <geom name="box_left" type="box" pos="0.8 0.7 0.10" size="0.10 0.10 0.10" material="obstacle"/>

    <body name="base_link" pos="0 0 {r}">
      <joint name="base_x" type="slide" axis="1 0 0" damping="0"/>
      <joint name="base_y" type="slide" axis="0 1 0" damping="0"/>
      <joint name="base_yaw" type="hinge" axis="0 0 1" damping="0"/>
      <inertial pos="0 0 {cz}" mass="{cmass}" diaginertia="{cixx} {ciyy} {cizz}"/>
      <geom name="chassis" type="box" pos="0 0 {cz}" size="{chl} {chw} {chh}" material="chassis" contype="0" conaffinity="0"/>
      <site name="ultrasonic" pos="{usx} 0 {usz}" size="0.008" material="sensor"/>
      <site name="camera" pos="{camx} 0 {camz}" size="0.008" material="sensor"/>
{wheels}
    </body>
  </worldbody>

  <actuator>
    <!-- Base velocity, in the WORLD frame; the simulator rotates body-frame twists. -->
    <velocity name="vx" joint="base_x" kv="{kv_lin}" ctrlrange="-2 2"/>
    <velocity name="vy" joint="base_y" kv="{kv_lin}" ctrlrange="-2 2"/>
    <velocity name="wz" joint="base_yaw" kv="{kv_yaw}" ctrlrange="-12 12"/>
{wheel_actuators}
  </actuator>
</mujoco>
"""

WHEEL = """      <body name="{name}_wheel_link" pos="{x} {y} 0">
        <joint name="{name}_wheel_joint" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0" mass="{m}" diaginertia="{ixx} {iyy} {ixx}"/>
        <geom type="cylinder" size="{r} {hw}" euler="1.5708 0 0" material="wheel" contype="0" conaffinity="0"/>
        <geom type="box" size="{mark} {hw2} 0.003" pos="0 0 {mark_z}" rgba="0.1 0.1 0.1 1" contype="0" conaffinity="0"/>
      </body>"""

WHEEL_ACT = '    <velocity name="{name}_wheel" joint="{name}_wheel_joint" kv="0.002" ctrlrange="-{vmax} {vmax}"/>'

NAMES = ("front_left", "front_right", "rear_left", "rear_right")


def build(d):
    w, c = d["wheel"], d["chassis"]
    r, ww, wm = w["radius"], w["width"], w["mass"]
    lx, ly = w["separation_x"] / 2, w["separation_y"] / 2
    signs = {"front_left": (1, 1), "front_right": (1, -1),
             "rear_left": (-1, 1), "rear_right": (-1, -1)}
    m = c["mass"]
    L, W, H = c["length"], c["width"], c["height"]
    izz = m * (L * L + W * W) / 12

    wheels = "\n".join(
        WHEEL.format(name=n, x=signs[n][0] * lx, y=signs[n][1] * ly, m=wm,
                     ixx=wm * (3 * r * r + ww * ww) / 12, iyy=wm * r * r / 2,
                     r=r, hw=ww / 2, hw2=ww / 2 + 0.001, mark=r * 0.15,
                     mark_z=r * 0.8)
        for n in NAMES)
    acts = "\n".join(WHEEL_ACT.format(name=n, vmax=w["max_velocity"]) for n in NAMES)

    total_mass = m + 4 * wm
    return TEMPLATE.format(
        r=r, cz=c["z_offset"], cmass=m,
        cixx=m * (W * W + H * H) / 12, ciyy=m * (L * L + H * H) / 12, cizz=izz,
        chl=L / 2, chw=W / 2, chh=H / 2,
        usx=d["ultrasonic"]["x"], usz=d["ultrasonic"]["z"],
        camx=d["camera"]["x"], camz=d["camera"]["z"],
        wheels=wheels, wheel_actuators=acts,
        # Stiff velocity servos: time constant ~ mass / kv = 20 ms.
        kv_lin=round(total_mass / 0.02, 3),
        kv_yaw=round((izz + 4 * wm * (lx * lx + ly * ly)) / 0.02, 5),
    )


def main(argv):
    if len(argv) != 3:
        sys.exit(__doc__)
    with open(argv[1], encoding="utf-8") as f:
        dims = yaml.safe_load(f)
    with open(argv[2], "w", encoding="utf-8") as f:
        f.write(build(dims))


if __name__ == "__main__":
    main(sys.argv)
