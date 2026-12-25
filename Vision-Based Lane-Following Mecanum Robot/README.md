# Vision-Based Lane-Following Mecanum Robot

A mecanum-wheeled robot that I designed in SolidWorks, 3D printed and wired myself. It drives itself along a track made of two blue tape lanes, using a USB camera and a Jetson Nano. It handles corners, S-bends, T junctions and + junctions, detects road signs with YOLO running on TensorRT, builds a 2D map of the track, and is controlled from a phone or laptop through a live web app.

<p align="center">
  <img src="images/live-run-with-app.jpg" alt="The robot following the blue-tape track, next to the live web app showing the camera view, bird's-eye view, track map and drive controls" width="760">
</p>

**Demonstration video:** [Watch the robot run the track with the live web app](https://kundansingh012.github.io/video/lane-demo.mp4) ([download](video/lane-demo.mp4))

## My contribution

The lane-following software started from our Group 14 course project (MTRN, Macquarie University), which ran on a university robot with a Jetson Orin Nano. I then built my own robot and took the software further on my own:

- **Robot design and build:** designed the chassis, covers, camera mount and brackets in SolidWorks, 3D printed them, and wired the Jetson Nano, Arduino Mega, H-bridge motor drivers, GMR encoders and 4S battery
- **Port to the Jetson Nano:** made the code run on the original Jetson Nano (Python 3.6, JetPack 4), recalibrated the encoders (15,470 ticks/rev) and re-tuned the wheel PI gains
- **Centre-path steering (v2):** replaced lane-offset PD steering with a remembered centre path, wheel odometry and pure pursuit, which fixed the swinging in corners
- **Junction handling:** T and + junctions detected from the stem and from the side, with a question on the web page about 1 m before, then an encoder-measured 90° turn at the junction centre
- **Sign detection:** exported the YOLO model to ONNX and built an FP16 TensorRT engine on the Nano (about 15 ms per image), running in its own thread
- **Power fixes:** found why the Nano shut down on battery under full GPU load and fixed it with low-ESR capacitors at the barrel jack
- **Testing tools:** recording, replay scripts that compare old and new rules on the same videos, track mapping, localisation and obstacle detection

## How it works

```
USB webcam (640×480, MJPG, ~30 fps)
   ├── blue tape mask ──► lane finder ──► left / right lanes, centre Xc, width W
   │                  └─► junction detector ──► vote over last 8 checks ──► junction plan
   ├── centre path (breadcrumbs) + wheel odometry ──► pure pursuit ──► vx, vy, wz
   └── YOLO sign thread (TensorRT FP16, ~5×/s) ──► boxes on the web page only
                       │
          mecanum inverse kinematics ──► FL, FR, BL, BR rpm ──► Arduino Mega (serial, 10 Hz)
                                                                 └► per-wheel PI speed control
```

**Lane finding uses classical computer vision, not machine learning.** The frame is converted to HSV and the blue tape is thresholded, cleaned with morphological opening and closing, and split into separate tape pieces. A second "local blueness" mask picks up thin, faint tape far away. Each piece gets a fitted line, and the way the two lanes end or bend tells corners apart from T junctions and + junctions.

**Staying centred with one lane:** when both lanes are visible, the lane width W is learned. When only one is visible, the centre is that lane ± W/2.

**Steering:** pure pursuit along the remembered centre path with a 45 cm lookahead. Mecanum inverse kinematics turn (vx, vy, wz) into four wheel speeds.

**Safety:** the Mega stops all wheels if no command arrives for 500 ms, so a crashed Nano or dropped USB link stops the robot.

<p align="center">
  <img src="images/track-map.png" alt="2D map of the university track built from the camera and wheel odometry" width="480">
</p>

*Track map built while driving: tape seen by the camera is projected onto the floor and placed at the robot's odometry pose.*

## Hardware

| Part | Purpose |
|---|---|
| Jetson Nano (JetPack 4, MAXN mode) | Vision, steering, YOLO on the GPU, Flask web app |
| Arduino Mega 2560 | Encoder interrupts, per-wheel PI speed control at 10 Hz, safety stop |
| H-bridge motor drivers + 4 DC gear motors with GMR encoders | Mecanum drive |
| 4 × 75 mm mecanum wheels | Omnidirectional motion |
| USB webcam | Lane and sign detection |
| 4S LiPo battery + DC-DC buck converters | Power for the motors and the Jetson |
| 3D-printed chassis, covers and mounts | Designed in SolidWorks (STEP files in `cad/`) |

<p align="center">
  <img src="images/robot-cad-render.jpg" alt="SolidWorks render of the robot with Jetson Nano, camera mount and mecanum wheels" width="480">
</p>

## Results

| Test | Result |
|---|---|
| Wheel speed hold | All wheels 38 ± 1 rpm for 15 s; 77 rpm target held at 77–78 rpm |
| Wheel PI step response | Target reached in ~0.3–0.5 s with 0% steady-state error |
| Safety stop | Wheels report 0 rpm 0.91 s after commands stop |
| Battery + full GPU load + motors | No shutdown after the capacitor fix |
| Odometry | 100 cm by encoders ≈ 105 cm measured |
| 90° turns by encoder (uni floor) | 362° by encoders ≈ 358° measured |
| YOLO inference (TensorRT FP16) | 14.9 ms mean |
| Full program | 22.4 fps with the web page and sign detection running |
| Test recordings | 35 runs, 74 minutes, each with a per-frame CSV log, used to replay rule changes |

## Web app

A Flask server on the Nano streams the camera, a bird's-eye view and the track map to a phone or laptop. It has:
- a drive pad, a speed slider and an Auto on/off switch
- Record, Snapshot, Problem! and Not junction buttons
- junction questions with arrow buttons

## Repository contents

```
jetson/
  lane_live_path.py      main program: lanes, centre path, junctions, signs, web app
  lane_lib.py            camera, tape mask, lane finding, floor calibration
  centre_path.py         centre-path memory, odometry, pure pursuit
  junctions_v2.py        corner / T / + junction detection and turn planning
  sign_trt.py            YOLO sign detection with TensorRT
  stream_view.py         Flask live view and controls
  track_map.py, locate.py, obstacle.py   mapping, localisation on a saved map, obstacle check
  step0_…  step4_…       step-by-step bring-up scripts (motors, camera, mask, lanes, centre)
  replay_*.py            replay rule changes on recorded runs
  step_response.py, load_test*.py, turn_test.py, odo_test.py   tests
  stream.sh              start / stop the robot programs
arduino/rover_arduino/   Mega firmware: wheel PI control, serial protocol, safety stop
model/best.onnx          YOLO sign detector (exported for TensorRT)
cad/                     STEP files of the 3D-printed parts
circuit/Rover_1.eprj2    circuit design (EasyEDA Pro)
data/                    wheel PI step-response logs
images/                  figures used in this README
```

**Running it:** flash `arduino/rover_arduino` to the Mega, copy `jetson/` to the Nano, build the TensorRT engine once with `trtexec --onnx=best.onnx --saveEngine=best_fp16.engine --fp16`, then start the robot with `./stream.sh path` and open `http://<nano-ip>:5000` on a phone.

## Limitations and next steps

- Junction direction is chosen by an operator on the web page, not planned by the robot
- Thresholds are tuned for this track; glare on the floor can still hide the lanes in a corner
- Odometry drifts when spinning and is trusted only over a few metres. The IMU-fused positioning from my [thesis](../Thesis%20-%20Robust%202D%20Positioning%20System%20for%20a%20Mobile%20Robot%20Swarm) is the natural next step
- A rigid camera mount and quadrature encoders would remove the remaining calibration issues

## Control board (designed, not yet fabricated)

The rover runs on loose wiring today. To replace it I designed a control and power board in KiCad 10. Rev A was a shield for the Arduino Mega; rev B is a fully custom board with the Mega's processor, the ATmega2560, on the board, keeping the Mega's pin mapping and bootloader so the rover firmware in `arduino/` runs unchanged. The full project, with schematics, layout, Gerbers, BOM, STEP model, design notes and test plan, is in its own repository: **[Jetty-Rover-Control-Board](https://github.com/kundansingh012/Jetty-Rover-Control-Board)**.

<p align="center">
  <img src="images/pcb-board-iso.jpg" width="760" alt="Rev B control board in 3D, exported from KiCad with the component models">
</p>

**Key design decisions**

| Block | Design |
| --- | --- |
| Input protection | 4S LiPo (12.8 to 16.8 V) through an XT60, a 15 A fuse, a P-FET reverse-polarity block and a TVS |
| Jetson supply | TPS54560B buck, 5 V at 5 A on its own rail, so motor noise and logic load never brown out the Jetson |
| Microcontroller | ATmega2560 with a 16 MHz crystal and an ISP header for the bootloader; USB-C through a CH340C with auto-reset, so the Arduino IDE uploads as it does to a Mega, and USB alone powers the MCU for flashing |
| Logic supply | LMR33630A buck, 5 V at 3 A for the MCU, encoders and ten 3-pin IO ports; AMS1117 for 3.3 V |
| Motor drivers | Four DRV8874 H-bridges, one per geared motor, with current sense back to the MCU and a 3 A current limit; each motor and its encoder share one connector |
| IMU | BMI088 on board, on 3.3 V I2C, level-shifted to the 5 V MCU, plus a Qwiic port |
| Jetson link | Level-shifted UART between the Jetson Nano (3.3 V) and the MCU (5 V) |
| Layout | 130 x 95 mm, four layers: a solid ground plane on layer 2, layer 3 split into 5 V logic, MCU 5 V, 3.3 V and battery regions; VBAT copper along the driver row with each driver's capacitors at its pins; thermal vias under the bucks and drivers |
| Testability | 67 labelled test points on every rail, motor output, encoder and bus, for in-circuit and functional test |

<table>
  <tr>
    <td><img src="images/pcb-board-top.jpg" alt="Top view of the board: motor connectors and drivers along the top edge, power section on the right, ATmega2560 and USB-C bottom left, IO headers along the bottom edge"></td>
    <td><img src="images/pcb-layout-front-copper.jpg" alt="Front copper layer: signal routing and the power pours"></td>
  </tr>
  <tr>
    <td align="center">Top view</td>
    <td align="center">Front copper</td>
  </tr>
</table>

<p align="center">
  <img src="images/pcb-schematic-power.png" width="760" alt="Power schematic: battery protection, Jetson and logic buck converters, 3.3 V regulator">
</p>
<p align="center">
  <img src="images/pcb-schematic-motors.png" width="760" alt="Motor schematic: four DRV8874 H-bridges with current sense and encoder connectors">
</p>

**Checks so far.** The KiCad electrical rules check and design rules check (JLCPCB 4-layer rules) both report 0 errors and 0 warnings, every net is routed and the board matches the schematic. These are software checks only: the board has not been made or measured yet. Rev A is kept in the board repository under the tag `rev-A`. When it arrives it will go through the written test plan (unpowered checks, powered rail checks on a current-limited supply, protection tests) and an Arduino functional-test sketch that prints PASS or FAIL for each block. Both are in the [board repository](https://github.com/kundansingh012/Jetty-Rover-Control-Board).

## Related project

My [thesis](../Thesis%20-%20Robust%202D%20Positioning%20System%20for%20a%20Mobile%20Robot%20Swarm) solves the complementary problem: an accurate 2D position from wheel encoders and an IMU, with waypoint homing and A* navigation.

## Technologies

Jetson Nano • Python • OpenCV • NumPy • YOLO (ONNX → TensorRT FP16) • Flask • Arduino Mega (C++) • Mecanum kinematics • Pure pursuit • PI control • SolidWorks • 3D printing
