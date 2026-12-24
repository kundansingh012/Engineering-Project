# Ball-Beam Balancing with Cascaded PID Control

A digital control system that holds a steel ball at a chosen position on a tilting beam, using a single geared DC motor. I identified the motor and mechanical parameters by experiment, derived the equations of motion, built a numerical (Euler) model in MATLAB, validated it against the real rig, and implemented a cascaded PID controller on a Teensy 4.0. A CNN running on a laptop webcam recognises cards and sends the ball to a different position for each card.

Individual project for MTRN8066 Advanced Mechatronics at Macquarie University (2026).

**Demonstration video:** [Watch the ball-beam controller in action](https://kundansingh012.github.io/video/ball-beam-demo.mp4) ([download](video/ball-beam-demo.mp4))

<p align="center">
  <img src="images/apparatus-labelled.jpg" alt="Labelled ball-beam apparatus: Teensy 4.0, L298N driver, NeveRest gear motor, encoder, beam and linear displacement sensor" width="560">
</p>

## My contribution

I completed this project on my own, from hardware to software:

- Assembled and wired the rig, and drew the circuit schematic in KiCad
- Ran the bench tests that identify the motor, friction and mechanical parameters
- Derived the equations of motion and built the Euler simulation in MATLAB
- Wrote the Teensy firmware for the cascaded PID controller, deadband compensation and gravity feedforward, and tuned it on the hardware
- Validated the model against open-loop and closed-loop experiments
- Built the CNN card-recognition pipeline (data collection, training and live classification) and its serial link to the Teensy
- Wrote the final report

## Highlights

- **Simulation matches hardware:** the closed-loop Euler model and the real rig give almost the same overshoot (72.9% vs 72.4%) and peak position (69 vs 70 mm) for a 0 → 40 mm step.
- **Cascaded PID:** an inner beam-angle loop at 200 Hz inside an outer ball-position loop at 50 Hz.
- **Physics-based model:** a 5-state nonlinear model (ball position and velocity, beam angle and angular velocity, motor current) with friction, viscous damping and gravity terms fitted to experiments.
- **Vision commands:** a MobileNetV2 CNN classifies four cards and sends position setpoints to the Teensy over serial.

## How it works

The beam pivots at its centre on the motor shaft. Tilting the beam by angle θ makes the ball roll, so the controller moves the ball (x) only indirectly, by controlling θ. Without feedback the ball rolls off the end, so the system must run in closed loop.

<p align="center">
  <img src="images/ball-free-body-diagram.jpg" alt="Free-body diagram of the ball on the tilted beam" width="420">
</p>

For small angles, the ball's acceleration along the beam is

&nbsp;&nbsp;&nbsp;&nbsp;**ẍ = −(5g/7)·θ ≈ −7.0·θ**

and the beam and motor are modelled as

&nbsp;&nbsp;&nbsp;&nbsp;**θ̈ = (K<sub>t</sub>·I − τ<sub>f</sub> − B·θ̇ − m·g·x) / (J<sub>c</sub> + m·x²)**  
&nbsp;&nbsp;&nbsp;&nbsp;**İ = (V − R·I − K<sub>e</sub>·θ̇) / L**

### Control loops

<p align="center">
  <img src="images/control-flow.jpg" alt="Control flow: setpoint to outer position loop, inner angle loop, motor driver, motor, ball-beam, with encoder and potentiometer feedback" width="600">
</p>

| Loop | Rate | Input → output | Gains |
|---|---|---|---|
| Outer (ball position) | 50 Hz | position error (mm) → target angle (°) | K<sub>P</sub> = 0.22 °/mm, K<sub>D</sub> = 0.001 °/(mm/s); angle limited to ±10° |
| Inner (beam angle) | 200 Hz | angle error (°) → motor PWM | K<sub>p</sub> = 65 PWM/°; PWM limited to ±200 |

- **Deadband compensation:** any non-zero command is mapped into the 50–200 PWM range so the motor always overcomes static friction.
- **Gravity feedforward:** adds V = m·g·x·R / K<sub>t</sub> (up to ±0.19 V) to hold the ball off-centre with less beam tilt.

## System identification

I measured the motor parameters on the bench instead of relying only on the datasheet.

| Parameter | Value | How it was found |
|---|---|---|
| Back-EMF / torque constant K<sub>e</sub> = K<sub>t</sub> | 0.36 V·s/rad | Slope of voltage vs speed |
| Terminal resistance R | 1.3 Ω | Multimeter across a stationary motor |
| Mechanical time constant T | 0.19 s | Time to 63.2% of steady-state speed |
| Motor inertia J<sub>m</sub> | 0.019 kg·m² | J = T·K<sub>e</sub>·K<sub>t</sub> / R |
| Stall torque | 3.31 N·m | K<sub>t</sub> · I<sub>stall</sub> |
| Static / dynamic friction torque | 0.072 / 0.075 N·m | Lowest voltage and current that start / keep the shaft turning |
| Beam inertia J<sub>beam</sub> | 4.23 × 10⁻⁴ kg·m² | From the CAD model |

<p align="center">
  <img src="images/back-emf-constant.png" alt="Voltage vs angular speed with linear fit giving Ke = 0.36" width="420">
  <img src="images/motor-time-constant.jpg" alt="Measured motor speed step response vs first-order model" width="420">
</p>

## Model validation (open loop)

The model was solved with forward Euler at dt = 0.1 ms, well below the electrical time constant L/R ≈ 0.67 ms. Two open-loop tests were used to tune the unknown friction terms (viscous damping B = 1.0 N·m·s/rad, effective friction torque 0.6 N·m, J<sub>m</sub> raised to 0.025 kg·m² to account for the gearbox).

<p align="center">
  <img src="images/open-loop-ball-position.jpg" alt="Open-loop ball position: Euler model vs experiment" width="420">
  <img src="images/open-loop-motor-speed.jpg" alt="Motor speed for CW and CCW PWM steps: Euler model vs experiment" width="420">
</p>

The motor speed test matched the model's steady-state speed to within 0.2 RPM in both directions (+66.6 / −66.3 RPM modelled vs +66.8 / −66.2 RPM measured).

## Results (closed loop)

Step response for the ball moving from x = 0 to x = 40 mm:

<p align="center">
  <img src="images/closed-loop-step-response.jpg" alt="Closed-loop step response: Euler model vs experiment, 40 mm setpoint" width="620">
</p>

| Metric | Model | Experiment |
|---|---|---|
| Settling time T<sub>s</sub> | 1.93 s | 2.95 s |
| Overshoot | 72.9% | 72.4% |
| Peak position | 69.0 mm | 70.0 mm |
| Steady-state error | −0.1 mm | 3.8 mm |

Adding a rolling-friction term on the ball (b = 2 N·s/m) brought the simulation in line with the hardware. The integral terms are not used, so a small steady-state error of a few millimetres remains.

## Vision-guided setpoints

A CNN classifies cards held up to the laptop webcam and sends the matching position to the Teensy over serial (115200 baud).

| Card | Target position | Recognition |
|---|---|---|
| GameTrader | 0 mm | ~99% |
| Medibank | 15 mm | ~85% |
| NRMA | 30 mm | 75–85% |
| RSA | 45 mm | ~85% |

- **Model:** MobileNetV2 pretrained on ImageNet, fine-tuned on 80 images per card with flip, rotation, translation and zoom augmentation. Adam optimiser (learning rate 0.001), 80/20 split, up to 25 epochs with early stopping.
- **False-trigger protection:** a command is sent only when at least 7 of the last 10 frames agree with over 70% confidence, with at least 1 s between commands.

## Hardware

| Part | Purpose |
|---|---|
| Teensy 4.0 | Runs both control loops |
| NeveRest Orbital 20 gear motor (19.2:1) with quadrature encoder (537.6 counts/rev) | Tilts the beam and measures the beam angle |
| L298N H-bridge driver | Drives the motor in both directions |
| Vishay linear membrane potentiometer | Measures ball position (±68.5 mm range) |
| DC-DC buck regulator, 18 V supply | Sets the motor supply voltage |
| Aluminium bracket, 175 mm beam, 27 mm steel ball | Mechanical rig |

<p align="center">
  <img src="images/circuit-schematic.jpg" alt="KiCad schematic: Teensy 4.0, L298N motor driver, encoder, motor and potentiometer" width="700">
</p>

## Running the controller

1. Open `Arduino/5_ball_beam_controller/5_ball_beam_controller.ino` in the Arduino IDE with Teensyduino installed, select **Teensy 4.0** and upload.
2. Open the Serial Monitor at 115200 baud and type `?` for help.
3. Tune the inner loop first with the outer loop off (`o0`), commanding angles such as `a10` and `a-10`.
4. Turn the outer loop on (`o1`) and command ball positions such as `x0`, `x40` and `x-40`.

| Command | Action |
|---|---|
| `p` `i` `d` + value | Inner-loop gains, e.g. `p65` |
| `P` `I` `D` + value | Outer-loop gains, e.g. `P0.22` |
| `a<deg>` / `x<mm>` | Beam angle / ball position setpoint |
| `o1` / `o0` | Outer loop on / off |
| `cw<v>` / `cc<v>` | Deadband PWM for each direction |
| `f<v>` | Gravity feedforward |
| `z` / `s` / `v` | Zero encoder / stop / toggle CSV plot output |

## Future improvements

- Add integral action in the outer loop to remove the steady-state error
- Reduce the 72% overshoot with more derivative action or a model-based (LQR) controller
- Add a viscous friction term from a measured torque–speed curve
- Improve recognition of the NRMA card with more varied training images

## Repository contents

- `Final Report.pdf`: full report with derivations, parameters and results
- `Arduino/5_ball_beam_controller/`: final cascaded PID controller
- `Arduino/Motor_test_RPM_t/`, `Arduino/Time_Constant/`, `Arduino/Volatage_PWM_RPM_COUNTS/`: motor characterisation sketches
- `Data/`: open-loop and closed-loop logs as CSV
- `CAD/`: STEP models and PDF drawings of the rig
- `Schematic/`: KiCad schematic of the control circuit
- `images/`: figures used in this README

## Technologies

Teensy 4.0 • Arduino / C++ • MATLAB (Euler simulation) • Cascaded PID control • System identification • Python • TensorFlow / Keras (MobileNetV2) • OpenCV • KiCad • Creo
