# Kundan Singh Shekhawat — Mechatronics & Automation Projects

I am a Master's student in Mechatronics and Automation Engineering at Macquarie University, with over **6 years of industry experience** in mechanical design and product development for **electronic medical devices and special-purpose machinery**. I build systems that combine mechanical design, electronics and software, and I am a co-author of a research paper accepted at **ICST 2026**.

This repository holds selected projects in robotics, industrial automation, embedded systems and machine learning.

## Projects

| | Project |
|---|---|
| <img src="IIOT%20-%20Condition%20Monitoring%20Of%20An%20Electric%20Motor/images/testbench.jpg" width="230" alt="Motor testbench with sensor node"> | **[IIoT Condition Monitoring of an Electric Motor](IIOT%20-%20Condition%20Monitoring%20Of%20An%20Electric%20Motor)**<br>Low-cost sensor node that extracts vibration features on the device and classifies motor faults in real time. An SVM reached **95.0% test accuracy** on healthy, loose-screw and misalignment conditions. **Paper accepted at ICST 2026.**<br>*Arduino Nano 33 IoT • MQTT • Node-RED • ThingSpeak • Python • scikit-learn* |
| <img src="Autonomous%20Rover%20using%20ROS2%20%26%20SLAM/images/rover-waypoints.jpg" width="230" alt="Rover at its waypoints in the sandbox"> | **[Autonomous Rover using ROS 2 & SLAM](Autonomous%20Rover%20using%20ROS2%20%26%20SLAM)**<br>Rover that maps its environment with LiDAR, navigates between waypoints, picks up a block with a 6-DOF arm and passes an automatic boom gate to deliver it. I wrote the Python mission-control node and the boom gate logic.<br>*ROS 2 Humble • Nav2 • Python • Jetson Orin Nano • LiDAR • Arduino* |
| <img src="Ball-Beam%20Balancing%20with%20Cascaded%20PID%20Control/images/apparatus-labelled.jpg" width="230" alt="Labelled ball-beam apparatus"> | **[Ball-Beam Balancing with Cascaded PID Control](Ball-Beam%20Balancing%20with%20Cascaded%20PID%20Control)**<br>Ball balanced on a motor-driven beam using a cascaded PID controller (200 Hz angle loop inside a 50 Hz position loop). I identified the motor parameters by experiment and built a nonlinear Euler model that matched the hardware closely (**72.9% vs 72.4% overshoot**). A CNN on a webcam sends position setpoints. **Individual project.**<br>*Teensy 4.0 • C++ • MATLAB • PID control • System identification • Python • MobileNetV2 • KiCad* |
| <img src="PLC-Based%20Smart%20Stormwater%20Harvesting%20System/images/hmi-process-control.png" width="230" alt="HMI process control screen"> | **[PLC-Based Smart Stormwater Harvesting System](PLC-Based%20Smart%20Stormwater%20Harvesting%20System)**<br>Ladder-logic control of a storage, filtration and UV treatment process with safety interlocks, a preventive-maintenance counter, a self-test routine and a two-screen HMI. A binary input scheme gives **16 virtual inputs from 4 pushbuttons**.<br>*Omron NX1P2 PLC • Sysmac Studio • Ladder logic • NA5 HMI • Pneumatics* |
| <img src="ABB%20IRB120%20Robotic%20Arm%20Simulation/images/writing-path.png" width="230" alt="Robot writing path in RobotStudio"> | **[ABB IRB120 Robotic Arm Simulation](ABB%20IRB120%20Robotic%20Arm%20Simulation)**<br>Offline programming of an industrial robot to write a name with a pen tool: tool building, TCP calibration, path generation, and transfer of the RAPID program to the physical robot.<br>*ABB RobotStudio • RAPID • IRC5 FlexPendant • TCP calibration* |
| <img src="EEG%20%26%20EMG%20Signal-Driven%20Rover/images/rover.jpg" width="230" alt="EEG and EMG controlled rover"> | **[EEG & EMG Signal-Driven Rover](EEG%20%26%20EMG%20Signal-Driven%20Rover)**<br>Rover driven by brain and muscle signals over Bluetooth Low Energy: focus moves it forward and flexing an arm steers it. I built and wired the rover, integrated the sensing board, and wrote the lesson plan.<br>*ESP32 • BLE • Arduino IDE • MX1508 motor driver • EEG/EMG electrodes* |

More of my data analysis and machine learning work is in the [DATA-PROJECTS](https://github.com/kundansingh012/DATA-PROJECTS) repository.

## Skills

| Area | Tools and methods |
|---|---|
| **Robotics & autonomous systems** | ROS 2, Nav2, SLAM, LiDAR integration, ABB RobotStudio, RAPID |
| **Industrial automation** | PLC programming (Omron NX1P2), ladder logic, HMI development, pneumatics |
| **Control systems** | PID and cascaded control, system identification, dynamic modelling, MATLAB simulation |
| **Embedded systems & IoT** | Arduino, ESP32, STM32, Teensy, sensor integration, MQTT, BLE, UART / SPI / I2C |
| **Programming & data** | Python, C / C++, scikit-learn, pandas, data visualisation |
| **Mechanical design** | SolidWorks, CATIA V6, AutoCAD, GD&T, FEA / CFD simulation, prototyping, DFM / DFA |

## Contact

- LinkedIn: [linkedin.com/in/kundan-singh-shekhawat](https://linkedin.com/in/kundan-singh-shekhawat)
- Email: [kundansingh.shekhawat@students.mq.edu.au](mailto:kundansingh.shekhawat@students.mq.edu.au)
