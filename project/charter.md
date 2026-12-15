# Program Charter — Agent-Driven Mecanum Robot

Excerpt: purpose, vision and mission, and architecture.

## Purpose and background

This program turns a low-cost mecanum robot into an open, trustworthy platform for robots driven by AI agents, and proves that what works in simulation works on the floor.

The base platform is the Freenove 4WD Smart Car Kit with mecanum wheels on a Raspberry Pi 5. Out of the box it runs Python scripts that drive four DC motors open-loop through a PCA9685 PWM chip. It has an ultrasonic sensor, three IR line sensors, two light sensors and a pan/tilt camera. It has no wheel encoders, no ROS 2 support and no simulation model. No public ROS 2 port of this kit was found.

Affordable robots like this are where most people first meet robotics. Today they stop at remote-control demos. This program closes that gap with three things together: a professional ROS 2 (C++) stack, a calibrated MuJoCo digital twin, and an AI agent layer that can run on a local model or a cloud API.

## Vision and mission

**Vision.** To make AI-driven robots trustworthy, so that an agent's plan behaves the same in simulation as on the floor, and its failures are caught before they reach the robot.

**Mission.** We build and share an open-source stack that connects AI agents to a mecanum robot. A real-time FreeRTOS layer handles motors, sensors and safety. Above it, a ROS 2 (C++) core runs on a Raspberry Pi 5, with a calibrated MuJoCo digital twin that behaves like the real robot. Agents control the robot through a standard, safety-limited set of tools, and the stack works with a local model or a cloud API, so it runs offline and for free, or with full cloud capability.

## Architecture overview

The system has three levels: an AI agent that reasons, a ROS 2 core on the Raspberry Pi 5 that plans and enforces safety, and a FreeRTOS microcontroller that handles timing-critical I/O.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 440}}}%%
flowchart TB
    AGENT["<b>AI agent</b><br/>Local model or cloud API · plans with tools"]

    subgraph PI5["Raspberry Pi 5 · Ubuntu 24.04 · ROS 2 Jazzy (C++)"]
        direction TB
        BRIDGE["<b>Agent bridge</b><br/>MCP server or ROS 2 actions · published tool list"]
        SAFETY["<b>Safety layer</b><br/>Speed and geofence limits · obstacle stop · e-stop"]
        NAV["<b>Nav2 and controllers</b><br/>Path planning · mecanum_drive_controller · /cmd_vel"]
        HWIF["<b>ros2_control hardware interface</b><br/>One launch argument picks real or simulated hardware"]
        BRIDGE --> SAFETY --> NAV --> HWIF
    end

    AGENT -- "tool calls" --> BRIDGE
    HWIF -- "real robot" --> MCU["<b>Microcontroller · FreeRTOS</b><br/>micro-ROS · motor PWM, encoders, IMU<br/>Watchdog stops motors on lost link"]
    HWIF -- "simulation" --> TWIN["<b>MuJoCo digital twin</b><br/>Dev PC · mujoco_ros2_control<br/>Calibrated against the real robot"]
    MCU --> HW["<b>Motors and sensors</b>"]

    classDef agent fill:#ffffff,stroke:#555555,color:#222222
    classDef pi fill:#1f6f43,stroke:#0f3d24,color:#ffffff
    classDef safety fill:#c0392b,stroke:#7b1d14,color:#ffffff
    classDef mcu fill:#2b5797,stroke:#15315c,color:#ffffff
    classDef sim fill:#7a4ea3,stroke:#4b2d66,color:#ffffff
    classDef hw fill:#f2f2f2,stroke:#888888,color:#222222
    class AGENT agent
    class BRIDGE,NAV,HWIF pi
    class SAFETY safety
    class MCU mcu
    class TWIN sim
    class HW hw
```

*Agents reach the motors only through the safety layer.*

The same ROS 2 stack drives either the real robot or the MuJoCo twin; only the hardware interface changes. The agent never sends motor commands directly.
