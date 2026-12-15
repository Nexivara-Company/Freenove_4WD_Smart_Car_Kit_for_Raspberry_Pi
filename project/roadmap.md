# Roadmap — Agent-Driven Mecanum Robot

The program runs in five phases, Foundation → Calibration → Control → Agents → Learning, and each phase closes only when its gate criteria are met. The order is set by one rule from the [Program Charter](https://claude.ai/artifact/Svq5ZK9hGRyTMXRyQgUxX7): no AI agent drives the real robot until the safety gate at the end of Phase 4 is passed.

## Roadmap Phases at a glance

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 440}}}%%
flowchart TB
    P1["<b>Phase 1 · Foundation</b> · 6–8 wk<br/>Project 1: ROS 2 driver · FreeRTOS firmware · MuJoCo model"]
    P2["<b>Phase 2 · Calibration</b> · 4–6 wk<br/>Projects 2, 5: IMU + encoders · sim-vs-real data · sensor fusion"]
    P3["<b>Phase 3 · Control</b> · 6–8 wk<br/>Projects 3, 4, 6: line following · path tracking · camera follow"]
    P4["<b>Phase 4 · Agents</b> · 8–10 wk<br/>Project 7: lidar + Nav2 · agent bridge · safety layer"]
    P5["<b>Phase 5 · Learning</b> · 6–8 wk<br/>Project 8: RL in MuJoCo · ONNX on the Pi · agent benchmark"]

    P1 -- "Gate 1 · same launch, sim and real" --> P2
    P2 -- "Gate 2 · sim-real error under 10 cm" --> P3
    P3 -- "Gate 3 · controllers pass sim + real" --> P4
    P4 == "<b>Gate 4 · safety sign-off, agents on hardware</b>" ==> P5

    classDef phase fill:#f2f2f2,stroke:#888888,color:#222222
    classDef agents fill:#fbe9e7,stroke:#c0392b,stroke-width:2px,color:#222222
    class P1,P2,P3,P5 phase
    class P4 agents
```

*Agents drive the real robot only after the safety gate. Proposed durations, not to scale.*

Phases run in order; work on the next phase can be prepared early, but it is not started on hardware until the gate before it passes.

## Project dependencies

```mermaid
flowchart LR
    P1["<b>Project 1</b><br/>Driver + twin"]
    P2["<b>Project 2</b><br/>Calibration"]
    P3["<b>Project 3</b><br/>Line follower"]
    P4["<b>Project 4</b><br/>Path tracking"]
    P5["<b>Project 5</b><br/>Sensor fusion"]
    P6["<b>Project 6</b><br/>Camera follow"]
    P7["<b>Project 7</b><br/>Lidar + Nav2"]
    P8["<b>Project 8</b><br/>RL policy"]
    AT["<b>Agent track</b><br/>Bridge + safety"]

    P1 --> P3
    P1 --> P2
    P1 --> P5
    P1 --> P6
    P2 --> P4
    P5 --> P4
    P4 --> P7
    P4 --> P8
    P7 --> AT
    P6 --> AT

    classDef proj fill:#f2f2f2,stroke:#888888,color:#222222
    classDef hinge fill:#e3edf9,stroke:#2b5797,stroke-width:2px,color:#222222
    classDef agent fill:#fbe9e7,stroke:#c0392b,stroke-width:2px,color:#222222
    class P1,P2,P3,P5,P6,P7,P8 proj
    class P4 hinge
    class AT agent
```

*Every project builds on Project 1; the agent track comes last. An arrow means "needed before".*

Project 4 is the hinge: it needs both a calibrated twin (2) and real odometry (5), and it unlocks navigation (7) and the RL policy (8). The agent track needs Nav2 for `move_to` and the camera node for `find_object`.

## Phase details

Each phase has one goal, a set of projects, and a gate that must pass before the next phase starts.

| Phase | Goal | Projects | Key deliverables | Gate criteria | Proposed duration |
|---|---|---|---|---|---|
| 1 — Foundation | The robot is driven by ROS 2, in sim and for real, from the same code | 1 | ros2_control hardware interface; FreeRTOS + micro-ROS firmware with watchdog; MuJoCo model; teleop launch files | Same launch file drives sim and real with one argument; watchdog stops motors within 200 ms of lost link | 6–8 weeks |
| 2 — Calibration | The twin matches the real robot and position is known | 2, 5 | Overhead-camera ground truth; fitted MuJoCo parameters; IMU + encoders or optical flow; robot_localization setup | Sim-vs-real position error under 10 cm after a 2 m path; fused odometry drift reported | 4–6 weeks |
| 3 — Control | Reliable motion behaviours, proven in sim first | 3, 4, 6 | Strafing line follower; heading-locked path tracker (pure pursuit vs. MPC); camera-following node | Each controller passes its test suite in sim and on the robot, with results published | 6–8 weeks |
| 4 — Agents | Agents drive the robot through safe, limited tools | 7, agent track | Lidar + slam_toolbox + Nav2; agent bridge (MCP / ROS 2 actions); C++ safety layer; first local and cloud agents | Safety owner sign-off: every unsafe command in the test suite blocked, e-stop and watchdog verified, agent tasks pass in sim | 8–10 weeks |
| 5 — Learning | Learned policies and a fair local-vs-cloud comparison | 8, agent track | MuJoCo RL environment; ONNX policy node on the Pi; agent benchmark report | Policy meets its sim target and runs on the robot under the safety layer; benchmark published | 6–8 weeks |
