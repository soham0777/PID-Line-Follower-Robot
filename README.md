# Autonomous PID Line Follower Robot

[![Platform: Arduino / ATmega328P](https://img.shields.io/badge/Platform-Arduino%20%2F%20ATmega328P-blue.svg)](https://www.arduino.cc/)
[![Sensors: 8-IR MUX Array](https://img.shields.io/badge/Sensors-8--Channel%20IR%20Array-brightgreen.svg)](hardware/)
[![Control: Proportional-Integral-Derivative](https://img.shields.io/badge/Control-Closed%20Loop%20PID-orange.svg)](firmware/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> A high-speed, closed-loop autonomous line-following robot engineered using discrete **Proportional-Integral-Derivative (PID)** control algorithms and an 8-channel multiplexed infrared reflectance sensor bar. Engineered for zero-oscillation tracking on complex competition tracks featuring 90° sharp turns, cross junctions, and acute curves.

---

## ⚡ Technical Overview

Line tracking at high speeds requires instantaneous error estimation and proportional corrective actuation. This system samples an 8-channel infrared sensor array, computes a weighted position error relative to the track center, and dynamically modulates dual DC motor PWM duty cycles using a tuned PID loop.

### PID Mathematical Formulation
The motor differential correction value is calculated continuously:

$$\text{Error} = \sum_{i=1}^{8} (w_i \cdot S_i) - \text{Setpoint}$$

$$\text{Correction} = K_p \cdot e(t) + K_i \int e(t) \, dt + K_d \frac{de(t)}{dt}$$

Where:
- $K_p$: Proportional gain for rapid response to line displacement.
- $K_i$: Integral gain to eliminate steady-state drift on prolonged curvature.
- $K_d$: Derivative gain to prevent overshoot and dampen oscillatory hunting.

---

## 🖼️ Circuit & Wiring

<div align="center">

<img src="hardware/Circuit-Diagram.jpg" width="90%" alt="Complete circuit diagram: 8-channel IR array, Arduino Nano, TB6612FNG driver, 3S LiPo and two micro metal gearmotors"/>

*Complete wiring: 8-channel IR array → analog MUX → Arduino Nano → TB6612FNG → two micro metal gearmotors, powered by a 3S 1000 mAh LiPo.*

<img src="hardware/Diagram 1.jpg" width="45%" alt="Left motor wiring"/> <img src="hardware/Diagram 2.jpg" width="45%" alt="Right motor wiring"/>

</div>

| Motor | Forward | Backward | Speed (PWM) |
|:---|:---:|:---:|:---:|
| **Left** | D5 | D6 | D9 |
| **Right** | D2 | D4 | D3 |

---

## 🏗️ Repository Architecture

```
PID-Line-Follower-Robot/
├── firmware/
│   ├── 8IR_MUX_PID_Turns/            # The sketch that builds: open this one
│   │   ├── 8IR_MUX_PID_Turns.ino     # Entry point: calibration, PID loop, turn handling
│   │   ├── PID_Controller.ino        # PID error and motor correction, side calibration
│   │   ├── read_sensor.ino           # Multiplexed 8-IR sensor reading
│   │   ├── motor.ino                 # Dual H-bridge PWM motor actuation
│   │   └── Turns.ino                 # Turns and hard stop
│   └── earlier_stages/               # Step-by-step and incomplete sketches (do not build, see its README)
├── hardware/
│   └── Circuit-Diagram.jpg        # Complete schematic wiring diagram
└── docs/                          # Pin mapping and calibration notes
```

---

## 🔧 Hardware Specifications & Pin Mapping

| Component | Specification | Function |
| :--- | :--- | :--- |
| **Microcontroller** | Arduino Nano / Uno (ATmega328P) | 16 MHz control computation |
| **Sensor Array** | 8-Channel Analog IR Reflectance Bar | Ground reflectivity polling |
| **Multiplexer** | 74HC4051 / Analog MUX | Efficient ADC channel expansion |
| **Motor Driver** | Dual H-Bridge (L298N / TB6612FNG) | Bi-directional high-current motor control |
| **Motors** | Micro Metal Gearmotors (12V, 600–1000 RPM) | Low-inertia high-torque propulsion |
| **Power Source** | 2S/3S LiPo Battery (7.4V – 11.1V) | Low internal resistance high-discharge bus |

---

## 🚀 Calibration & Flashing

1. Open [`firmware/8IR_MUX_PID_Turns/8IR_MUX_PID_Turns.ino`](firmware/8IR_MUX_PID_Turns/8IR_MUX_PID_Turns.ino) in the Arduino IDE; the four helper tabs open with it.
2. Board: **Arduino Nano** (ATmega328P). Checked with arduino-cli: it compiles to 6,362 bytes (20% of flash). It has not been re-tested on the robot since the files were reorganised.
3. Calibrate black/white surface thresholds by reading raw values via `read_sensor.ino`.
4. Tune $K_p$, $K_i$, and $K_d$ gains iteratively using the serial monitor:
   - Start with $K_i = 0$ and $K_d = 0$. Increase $K_p$ until the robot follows the line with slight oscillation.
   - Increase $K_d$ to dampen oscillation and stabilize tracking on straightaways.
   - Add a small $K_i$ if the robot cuts inside sharp continuous curves.

---

## 📄 License
This project is open-source under the [MIT License](LICENSE).

## Credits

The firmware follows the 8-IR multiplexer line-follower tutorial series by **Robotech Innovator** (Aslam Hossain); their header is kept in `8IR_MUX_PID_Turns.ino`. The MIT license in this repository covers our own additions, not their code.

The original line-follower design and code are theirs, not ours. In December 2025 we wrote to the creator, offering full credit, to ask about representing this line follower at IIT Bombay Techfest 2025–26 (Meshmerize). Our part is preparing and running the robot for that event, this documentation, and the firmware layout in this repository.
