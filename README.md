# Kundan Singh Shekhawat — Mechatronics & Automation Projects

I am a Master's student in Mechatronics and Automation Engineering at Macquarie University, with over **6 years of industry experience** in mechanical design and product development for **electronic medical devices and special-purpose machinery**. I build systems that combine mechanical design, electronics and software, and I am a co-author of a research paper accepted at **ICST 2026**.

This repository holds selected projects in robotics, industrial automation, embedded systems and machine learning.

## Projects

| | Project |
|---|---|
| <img src="IIOT%20-%20Condition%20Monitoring%20Of%20An%20Electric%20Motor/images/testbench.jpg" width="230" alt="Motor testbench with sensor node"> | **[IIoT Condition Monitoring of an Electric Motor](IIOT%20-%20Condition%20Monitoring%20Of%20An%20Electric%20Motor)**<br>Low-cost sensor node that extracts vibration features on the device and classifies motor faults in real time. An SVM reached **95.0% test accuracy** on healthy, loose-screw and misalignment conditions. **Paper accepted at ICST 2026.**<br>*Arduino Nano 33 IoT • MQTT • Node-RED • ThingSpeak • Python • scikit-learn* |
| <img src="Thesis%20-%20Robust%202D%20Positioning%20System%20for%20a%20Mobile%20Robot%20Swarm/images/rover-nrf-link.jpg" width="230" alt="Thesis mecanum robot with nRF24L01 radio link"> | **[Thesis: Robust 2D Positioning System for a Mobile Robot Swarm](Thesis%20-%20Robust%202D%20Positioning%20System%20for%20a%20Mobile%20Robot%20Swarm)**<br>Master's thesis. A mecanum robot estimates its own 2D pose by fusing wheel odometry with a BNO055 IMU on an 8-bit Arduino Mega, without any external positioning. It matched tape-measured ground truth to **0.4 cm and 0.3°** over a 4 m path, returned home within **5 cm** after 8 legs, and navigated around mapped obstacles with A*.<br>*Arduino Mega • C++ • BNO055 IMU • nRF24L01 • Python • A* path planning • Mecanum kinematics* |
| <img src="Vision-Based%20Lane-Following%20Mecanum%20Robot/images/live-run-with-app.jpg" width="230" alt="Home-built robot following blue tape lanes next to its live web app"> | **[Vision-Based Lane-Following Mecanum Robot](Vision-Based%20Lane-Following%20Mecanum%20Robot)**<br>A robot I designed in SolidWorks, 3D printed and built. It follows blue tape lanes through corners and junctions with OpenCV and pure pursuit, detects signs with YOLO on TensorRT (**~15 ms per frame**), maps the track and streams a live control app to a phone.<br>*Jetson Nano • Python • OpenCV • YOLO / TensorRT • Flask • Arduino Mega • SolidWorks • 3D printing* |
| <img src="Vision-Based%20Lane-Following%20Mecanum%20Robot/images/pcb-board-iso.jpg" width="230" alt="3D view of the rover control board from KiCad"> | **[Rover control and power board](https://github.com/kundansingh012/Jetty-Rover-Control-Board)** *(designed, not yet fabricated)*<br>A custom 4-layer KiCad board for the lane robot: an on-board ATmega2560 with USB-C programming (Arduino Mega compatible), a 5 V 5 A buck for the Jetson Nano, four DRV8874 H-bridges with current sense for the encoder motors, an on-board BMI088 IMU, level-shifted I2C and UART, and 67 test points with an in-circuit and functional test plan. Passes ERC and DRC with 0 errors.<br>*KiCad 10 • Python (pcbnew) • Freerouting • Power electronics • Motor drivers • Design for test • Arduino C++* |
| <img src="Autonomous%20Rover%20using%20ROS2%20%26%20SLAM/images/rover-waypoints.jpg" width="230" alt="Rover at its waypoints in the sandbox"> | **[Autonomous Rover using ROS 2 & SLAM](Autonomous%20Rover%20using%20ROS2%20%26%20SLAM)**<br>Rover that maps its environment with LiDAR, navigates between waypoints, picks up a block with a 6-DOF arm and passes an automatic boom gate to deliver it. I wrote the Python mission-control node and the boom gate logic.<br>*ROS 2 Humble • Nav2 • Python • Jetson Orin Nano • LiDAR • Arduino* |
| <img src="Ball-Beam%20Balancing%20with%20Cascaded%20PID%20Control/images/apparatus-labelled.jpg" width="230" alt="Labelled ball-beam apparatus"> | **[Ball-Beam Balancing with Cascaded PID Control](Ball-Beam%20Balancing%20with%20Cascaded%20PID%20Control)**<br>Ball balanced on a motor-driven beam using a cascaded PID controller (200 Hz angle loop inside a 50 Hz position loop). I identified the motor parameters by experiment and built a nonlinear Euler model that matched the hardware closely (**72.9% vs 72.4% overshoot**). A CNN on a webcam sends position setpoints. **Individual project.**<br>*Teensy 4.0 • C++ • MATLAB • PID control • System identification • Python • MobileNetV2 • KiCad* |
| <img src="PLC-Based%20Smart%20Stormwater%20Harvesting%20System/images/hmi-process-control.png" width="230" alt="HMI process control screen"> | **[PLC-Based Smart Stormwater Harvesting System](PLC-Based%20Smart%20Stormwater%20Harvesting%20System)**<br>Ladder-logic control of a storage, filtration and UV treatment process with safety interlocks, a preventive-maintenance counter, a self-test routine and a two-screen HMI. A binary input scheme gives **16 virtual inputs from 4 pushbuttons**.<br>*Omron NX1P2 PLC • Sysmac Studio • Ladder logic • NA5 HMI • Pneumatics* |
| <img src="ABB%20IRB120%20Robotic%20Arm%20Simulation/images/writing-path.png" width="230" alt="Robot writing path in RobotStudio"> | **[ABB IRB120 Robotic Arm Simulation](ABB%20IRB120%20Robotic%20Arm%20Simulation)**<br>Offline programming of an industrial robot to write a name with a pen tool: tool building, TCP calibration, path generation, and transfer of the RAPID program to the physical robot.<br>*ABB RobotStudio • RAPID • IRC5 FlexPendant • TCP calibration* |
| <img src="EEG%20%26%20EMG%20Signal-Driven%20Rover/images/rover.jpg" width="230" alt="EEG and EMG controlled rover"> | **[EEG & EMG Signal-Driven Rover](EEG%20%26%20EMG%20Signal-Driven%20Rover)**<br>Rover driven by brain and muscle signals over Bluetooth Low Energy: focus moves it forward and flexing an arm steers it. I built and wired the rover, integrated the sensing board, and wrote the lesson plan.<br>*ESP32 • BLE • Arduino IDE • MX1508 motor driver • EEG/EMG electrodes* |

More of my data analysis and machine learning work is in the [DATA-PROJECTS](https://github.com/kundansingh012/DATA-PROJECTS) repository.

## Skills

| Area | Tools and methods |
|---|---|
| **Robotics & autonomous systems** | ROS 2, Nav2, SLAM, LiDAR integration, mecanum kinematics, dead reckoning and IMU fusion, A* path planning, pure pursuit, ABB RobotStudio, RAPID |
| **Computer vision** | OpenCV, YOLO, TensorRT on Jetson Nano |
| **Industrial automation** | PLC programming (Omron NX1P2), ladder logic, HMI development, pneumatics |
| **Control systems** | PID and cascaded control, system identification, dynamic modelling, MATLAB simulation |
| **Embedded systems & IoT** | Arduino, ESP32, STM32, Teensy, sensor integration, MQTT, BLE, UART / SPI / I2C |
| **Programming & data** | Python, C / C++, scikit-learn, pandas, data visualisation |
| **Mechanical design** | SolidWorks, CATIA V6, AutoCAD, GD&T, FEA / CFD simulation, prototyping, DFM / DFA |

## Contact

- LinkedIn: [linkedin.com/in/kundan-singh-shekhawat](https://linkedin.com/in/kundan-singh-shekhawat)
- Email: [kunalshekhawat33@gmail.com](mailto:kunalshekhawat33@gmail.com)
