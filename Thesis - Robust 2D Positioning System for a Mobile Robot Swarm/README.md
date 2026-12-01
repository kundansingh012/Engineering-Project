# Thesis: Robust 2D Positioning System for a Mobile Robot Swarm

Master's thesis (Macquarie University, November 2026). Supervisor: Dr Subhas Mukhopadhyay. Co-supervisor: Meer Shadman Saeed.

Indoor robot swarms usually locate their robots with an overhead camera and a central computer, so every robot depends on that infrastructure. This thesis moves positioning onto the robot itself. A mecanum-wheeled robot estimates its own 2D position and heading by fusing wheel-encoder odometry with absolute heading from a BNO055 IMU, all on an 8-bit Arduino Mega. It uses that estimate for closed-loop driving, return to home, and map-based navigation around obstacles, with no external positioning system.

<p align="center">
  <img src="images/rover-nrf-link.jpg" alt="Thesis robot with its nRF24L01 radio, and the PC-side bridge transmitter on an Arduino Mega" width="640">
</p>

## Key results

| Test | Result |
|---|---|
| 4 m open-loop square, IMU-fused estimate vs tape-measured pose | **0.4 cm and 0.3°** error. The robot itself drifted 21.4 cm, and the wheel-only estimate could not track it |
| Closed-loop return to home over an 8-leg round trip | **5.0 cm** return error |
| Waypoint mission of 3.5 m with final target convergence | **1.4 cm** estimated final error |
| Map-based navigation | Drove around a mapped obstacle; raising the planner's collision cost removed the one observed collision |

The validation process also found six faults that would otherwise have produced plausible but wrong results.

<p align="center">
  <img src="images/poster-preview.jpg" alt="Thesis B poster" width="760">
</p>

## My contribution

This is my individual thesis. I:

- Designed the on-board positioning architecture and the PC ↔ robot radio protocol
- Wrote the robot firmware: per-wheel PI speed control, calibrated odometry, IMU fusion, closed-loop drive and turn commands, and a radio watchdog
- Wrote the PC-side tools in Python: teleoperation, automated test routines, waypoint and homing missions, map builder, A* path planner, live pose visualiser and analysis plots
- Designed and ran every validation test against tape-measured ground truth
- Wrote the thesis report and poster

The robot platform and its custom ATmega2560 controller board were provided by the university lab.

## System overview

<p align="center">
  <img src="images/system-overview.png" alt="System overview: PC (Python) to bridge transmitter over USB serial, bridge to rover over 2.4 GHz nRF24L01, telemetry returned on the ACK payload" width="760">
</p>

| Part | Role |
|---|---|
| **PC (Python)** | Sends commands, runs teleoperation, waypoint and homing missions, builds the map and plans paths with A*, shows the live pose and logs everything to CSV |
| **Bridge transmitter** (Arduino Mega + nRF24L01+PA+LNA) | Relays commands from USB serial over 2.4 GHz radio, and returns pose and wheel-speed telemetry in the radio's ACK payload |
| **Rover** (ATmega2560 board, 4 mecanum wheels) | Per-wheel PI speed control at 10 Hz, mecanum kinematics, IMU-fused dead reckoning, closed-loop `F(d)` drive and `T(θ)` turn commands, and a 400 ms radio watchdog that stops the motors |

**How the pose is estimated:** translation comes from the wheel encoders through the mecanum forward kinematics, and heading comes from the BNO055's on-chip sensor fusion. No Kalman filter is needed.

## Development and validation

**1. Wheel speed control and calibration.** Each wheel has its own PI speed loop. The encoder ticks per revolution were calibrated on the floor so that commanded and measured distances agree.

<p align="center">
  <img src="images/pid-step-response.png" alt="Per-wheel PI speed step response" width="420">
  <img src="images/calibration-accuracy.png" alt="Drive calibration accuracy" width="420">
</p>

**2. Wheel-only vs IMU-fused odometry.** On a 1 m square, the wheel-only estimate accumulates heading error at every turn, while the IMU-fused estimate stays on the measured path.

<p align="center">
  <img src="images/ground-truth-square.png" alt="Commanded vs IMU-fused vs wheel-only vs measured pose on a 1 m square" width="420">
  <img src="images/wheel-vs-imu.png" alt="Wheel-only vs IMU heading comparison" width="420">
</p>

**3. Homing.** The robot drives an outbound sequence, records its waypoints, and then re-aims at each one in reverse to return home. This reduced the return error to 5 cm over 8 legs.

<p align="center">
  <img src="images/homing-outbound.png" alt="Homing test outbound leg" width="420">
  <img src="images/homing-return.png" alt="Homing test return leg" width="420">
</p>

**4. Waypoint missions.** A final convergence step re-aims at the target until it is inside the acceptance radius.

<p align="center">
  <img src="images/waypoint-convergence.png" alt="Waypoint convergence on a rectangle mission" width="420">
  <img src="images/error-progression.png" alt="Position error across development stages" width="420">
</p>

**5. Mapping and obstacle-aware navigation.** The map builder records static obstacles into a costmap. An A* planner inflates them by the robot's size and plans a path that the robot follows using its own pose estimate.

<p align="center">
  <img src="images/path-planning.png" alt="A* path planner self-test on an inflated costmap" width="420">
  <img src="images/navigation-obstacle-avoidance.png" alt="Click-to-navigate run around a mapped obstacle, returning home" width="420">
</p>

## Repository contents

```
firmware/
  rover_nrf_movement_control_corrected/   rover firmware (PI control, odometry, IMU fusion, F/T commands, watchdog)
  nrf_bridge_transmitter/                 PC-side USB ↔ nRF24L01 bridge
scripts/
  keyborad_gem.py          keyboard teleoperation with logging
  square_test.py           automated square test
  homing_test.py           outbound sequence + waypoint homing
  waypoint_mission.py      multi-waypoint missions with final convergence
  map_builder.py           records obstacles into a map
  path_planning.py         A* planner with obstacle inflation
  map_navigator.py         click-to-navigate on the map
  mecanum_kinematics.py    forward / inverse mecanum kinematics
  pose_visualizer.py       live commanded vs estimated pose
  *_plot.py                analysis plots used in the thesis
Thesis Report.pdf          full thesis
Poster.pdf                 Thesis B poster
Schematic - Robot Controller Rev1.pdf
images/                    figures used in this README
```

**Running it:** flash `rover_nrf_movement_control_corrected` to the rover and `nrf_bridge_transmitter` to the bridge (both Arduino Mega). Then run the Python scripts on the PC with the bridge's COM port, for example `python scripts/square_test.py --side 1.0 --turn 90 --reps 1`.

## Future work

- Port the positioning system to the other robots and share poses over nRF24L01 for multi-robot coordination
- Add a range sensor to detect unknown and moving obstacles and re-plan during a leg
- Bound long-term drift with occasional absolute fixes (ArUco markers or UWB) in an extended Kalman filter
- Repeat the tests over longer paths and different floors to measure the spread of errors

## Related project

My [Vision-Based Lane-Following Mecanum Robot](../Vision-Based%20Lane-Following%20Mecanum%20Robot) is a mecanum robot I designed and built myself. It navigates autonomously with a camera, a Jetson Nano and YOLO, which complements the on-board positioning in this thesis.

## Technologies

Arduino Mega 2560 (C++) • BNO055 IMU • nRF24L01 radio • Mecanum kinematics • PI control • Dead reckoning / sensor fusion • A* path planning • Python (pyserial, NumPy, Matplotlib)
