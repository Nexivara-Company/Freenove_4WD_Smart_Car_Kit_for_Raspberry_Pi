<div align="center">

# Agent-Driven Mecanum Robot · ROS 2 + micro-ROS

**A low-cost mecanum robot turned into a safe, simulation-matched platform for AI agents**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-2f6fb0)
![Firmware](https://img.shields.io/badge/firmware-FreeRTOS%20%2B%20micro--ROS-c0392b)
![Simulation](https://img.shields.io/badge/simulation-MuJoCo-6a4ce2)
![Status](https://img.shields.io/badge/status-Phase%201%20Foundation-1f8a4c)
![License](https://img.shields.io/badge/license-CC%20BY--NC--SA%203.0-555555)

<img src="docs/images/pi5_pico2w_render.png" width="800" alt="Render of the Raspberry Pi 5 and Pico 2 W mounted on the Freenove mecanum car board"/>

</div>

---

## Overview

This fork builds on the Freenove 4WD Smart Car kit (mecanum wheel version). It adds a
real-time control stack: a **Raspberry Pi Pico 2 W** runs the motors and sensors under
FreeRTOS, and a **Raspberry Pi 5** runs **ROS 2 Jazzy** on top. The same launch file
drives either a **MuJoCo digital twin** or the real robot.

👉 **[Program Charter](project/charter.md)** and **[Roadmap](project/roadmap.md)**: purpose, architecture, the five phases and their gates.

```mermaid
flowchart TB
    subgraph PI5["Raspberry Pi 5 · ROS 2 Jazzy"]
        direction LR
        TELEOP["Teleop / autonomy<br/>cmd_vel"] --> MUX["twist_mux"] --> STAMP["cmd_vel_stamper"] --> CTRL["mecanum_drive<br/>_controller"] --> HW["mecanum_hardware<br/>ros2_control"]
    end

    PI5 -- "use_sim:=true" --> SIM["MuJoCo MCU simulator<br/>digital twin"]
    PI5 -- "use_sim:=false" --> AGENT["micro-ROS agent"]
    AGENT <-- "USB serial · /mcu/wheel_command 50 Hz<br/>/mcu/wheel_state · /mcu/status" --> PICO

    subgraph PICO["Raspberry Pi Pico 2 W · FreeRTOS + micro-ROS"]
        direction LR
        CTRLTASK["Control task 100 Hz<br/>150 ms command watchdog"]
        WDT["Hardware watchdog<br/>resets on stall"]
        CTRLTASK ~~~ WDT
    end

    ESTOP["E-stop<br/>cuts motor power"] -- "GPIO" --> PICO

    subgraph BOARD["Freenove car board"]
        direction LR
        PCA["PCA9685 PWM"] --> MOTORS["4 × mecanum<br/>wheel motors"]
        PCA --> SERVOS["Pan-tilt servos"]
        ADC["ADS7830 ADC<br/>battery voltage"]
        SENS["Ultrasonic ·<br/>IR line sensors"]
        SERVOS ~~~ ADC ~~~ SENS
    end

    PICO -- "I2C: PCA9685, ADS7830<br/>GPIO: sensors" --> BOARD

    classDef pi fill:#1f6f43,stroke:#0f3d24,color:#ffffff
    classDef mcu fill:#2b5797,stroke:#15315c,color:#ffffff
    classDef sim fill:#7a4ea3,stroke:#4b2d66,color:#ffffff
    classDef hw fill:#f2f2f2,stroke:#888888,color:#222222
    classDef safety fill:#c0392b,stroke:#7b1d14,color:#ffffff
    class TELEOP,MUX,STAMP,CTRL,HW,AGENT pi
    class CTRLTASK,WDT mcu
    class SIM sim
    class PCA,ADC,MOTORS,SERVOS,SENS hw
    class ESTOP safety
```

## What's added

| Folder | What it does |
|---|---|
| [`firmware/mcu_firmware`](firmware/mcu_firmware) | Pico 2 W firmware in C (Pico SDK, FreeRTOS, micro-ROS). Runs motor PWM through the PCA9685, pan-tilt servos, ultrasonic and IR line sensors, battery reading and e-stop. A 100 Hz control task stops the motors within 200 ms of the last command, and a hardware watchdog resets the chip if that task stalls. |
| [`ros2_ws`](ros2_ws) | ROS 2 Jazzy workspace with custom messages (`mecanum_interfaces`), URDF/xacro and the generated MuJoCo model (`mecanum_description`), a ros2_control `SystemInterface` (`mecanum_hardware`), and the launch and controller config (`mecanum_bringup`). |
| [`project`](project) | Program documents: the [Program Charter](project/charter.md) (purpose, vision and mission, architecture) and the [Roadmap](project/roadmap.md) (five phases, their gates, project dependencies). |
| [`tools`](tools) | Pico 2 W health checks: an on-board MicroPython test (I2C, ADC, Wi-Fi, clocks) and a host-side runner that talks to it over USB serial. |

## Highlights

- **Same code for sim and real.** `use_sim` is the only switch, so controllers and teleop are tested against the MuJoCo twin before they touch hardware.
- **Safety in the MCU, not the PC.** The command watchdog, e-stop latch (it re-arms only after a zero command) and PCA9685 fault recovery all run on the Pico, separate from the micro-ROS link.
- **One source of truth for geometry.** The URDF, the MuJoCo model and the drive kinematics all read `mecanum_description/config/dimensions.yaml`.

## Getting started

- Simulation: see [`ros2_ws/README.md`](ros2_ws/README.md#quick-start-simulation)
- Firmware build and flashing: see [`firmware/mcu_firmware/README.md`](firmware/mcu_firmware/README.md)

## Staying in sync with Freenove

Freenove's own code (`Code/`, `Application/`, tutorials) is unchanged and is merged from
[the original repository](https://github.com/Freenove/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi).
Everything below the line is Freenove's original README.

This fork is shared under the same
[CC BY-NC-SA 3.0](http://creativecommons.org/licenses/by-nc-sa/3.0/) license as the original.
The Freenove name and logo belong to Freenove Creative Technology Co., Ltd. This fork is
not affiliated with or endorsed by Freenove.

---

## Freenove 4WD Smart Car Kit for Raspberry Pi


> A 4WD smart car kit for Raspberry Pi.

<div style="text-align: center;">
  <img src='Picture/icon.png' width='45%' style='display:inline-block; margin-right:5px;'/>
  <img src='Picture/icon1.png' width='40%' style='display:inline-block;'/>
</div>

### Connection Board Version
<table>
  <tr>
    <th>PCB Version</th>
    <th>PCB Picture</th>
  </tr>
  <tr>
    <td>V1.0</td>
    <td align="center">
      <img src='Picture/PCB_V1.0.png' width='30%' alt='V1.0'/>
    </td>
  </tr>
  <tr>
    <td>V2.0</td>
    <td align="center">
      <img src='Picture/PCB_V2.0.png' width='30%' alt='V2.0'/>
    </td>
  </tr>
</table>


### Download

* **Use command in console**

	Run following command to download all the files in this repository.

	`git clone https://github.com/Freenove/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi.git`

* **Manually download in browser**

	Click the green "Clone or download" button, then click "Download ZIP" button in the pop-up window.
	Do NOT click the "Open in Desktop" button, it will lead you to install Github software.

> If you meet any difficulties, please contact our support team for help.

### Support

Freenove provides free and quick customer support. Including but not limited to:

* Quality problems of products
* Using Problems of products
* Questions of learning and creation
* Opinions and suggestions
* Ideas and thoughts

Please send an email to:

[support@freenove.com](mailto:support@freenove.com)

We will reply to you within one working day.

### Purchase

Please visit the following page to purchase our products:

http://store.freenove.com

Business customers please contact us through the following email address:

[sale@freenove.com](mailto:sale@freenove.com)

### Copyright

All the files in this repository are released under [Creative Commons Attribution-NonCommercial-ShareAlike 3.0 Unported License](http://creativecommons.org/licenses/by-nc-sa/3.0/).

![markdown](https://i.creativecommons.org/l/by-nc-sa/3.0/88x31.png)

This means you can use them on your own derived works, in part or completely. But NOT for the purpose of commercial use.
You can find a copy of the license in this repository.

Freenove brand and logo are copyright of Freenove Creative Technology Co., Ltd. Can't be used without formal permission.


### About

Freenove is an open-source electronics platform.

Freenove is committed to helping customer quickly realize the creative idea and product prototypes, making it easy to get started for enthusiasts of programing and electronics and launching innovative open source products.

Our services include:

* Robot kits
* Learning kits for Arduino, Raspberry Pi and micro:bit
* Electronic components and modules, tools
* Product customization service

Our code and circuit are open source. You can obtain the details and the latest information through visiting the following web site:

http://www.freenove.com