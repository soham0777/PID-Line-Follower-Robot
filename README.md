<div align="center">

# 🏁 PID Line Follower Robot

**An Arduino Nano racer that reads the floor through 8 infrared eyes, hundreds of times a second, and steers with a PD controller.**

[![Arduino Nano](https://img.shields.io/badge/Arduino-Nano_(ATmega328P)-00979D?style=for-the-badge&logo=arduino&logoColor=white)](firmware/8IR_MUX_PID_Turns/)
[![Sensors](https://img.shields.io/badge/Sensors-8×_IR_via_MUX-brightgreen?style=for-the-badge)](firmware/8IR_MUX_PID_Turns/read_sensor.ino)
[![Control](https://img.shields.io/badge/Control-PD_(Kp_8,_Kd_100)-orange?style=for-the-badge)](firmware/8IR_MUX_PID_Turns/PID_Controller.ino)
[![Simulation](https://img.shields.io/badge/Simulation-Python-3776AB?style=for-the-badge&logo=python&logoColor=white)](simulation/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow?style=for-the-badge)](LICENSE)

<img src="docs/media/pid_simulation.gif" width="95%" alt="Simulated top-down run: the robot follows a closed track with a hairpin, an S-bend and two 90-degree corners, while plots show the steering error and both motor PWM values"/>

<sub>Simulation of the firmware's own control law ([`simulation/line_follower_sim.py`](simulation/line_follower_sim.py)). Robot size, motor speed and the track are assumptions, so this shows how the controller behaves, not lap times of the real robot.</sub>

</div>

---

## 📸 The real robot

<p align="center">
<img src="docs/media/robot_top.jpg" width="40%" alt="The built line follower from above: 8-sensor IR bar at the front, Arduino Nano and motor driver on the chassis, yellow gearmotor wheels, Techfest card on top">
<img src="docs/media/robot_front.jpg" width="40%" alt="The built line follower from the front, with the IR sensor bar LEDs lit and the Techfest card on the chassis">
<br><sub>Our build of Robotech Innovator's design, prepared for Meshmerize at IIT Bombay Techfest 2025–26. Our own photos.</sub>
</p>

## 🧭 At a glance

| | |
|---|---|
| **Brain** | Arduino Nano (ATmega328P, 16 MHz). The sketch compiles to 6,362 bytes, 20% of flash. |
| **Eyes** | 8 IR reflectance sensors read through one analog multiplexer into a single ADC pin (A7) |
| **Muscles** | TB6612FNG dual H-bridge driving two micro metal gearmotors, 3S LiPo |
| **Control** | PD on a weighted line position. Kp = 8, Kd = 100, base PWM = 255, no integral term. |
| **Corners** | Remembers which side the line left from, then spins on the spot until the middle sensor finds it again |
| **Event** | Prepared for the Meshmerize line-follower competition at IIT Bombay Techfest 2025–26 |

## ⚙️ How it works

```mermaid
flowchart LR
    A[8 IR sensors] -->|MUX S0-S3| B[ADC A7]
    B --> C{"reading > 500?"}
    C -->|1 = black line| D["position = Σ wᵢ·sᵢ / Σ sᵢ<br/>weights 10…80"]
    D --> E["error = 45 − position"]
    E --> F["correction = 8·error + 100·Δerror"]
    F --> G["left = 255 − correction<br/>right = 255 + correction"]
    G -->|clamp ±255| H[TB6612FNG → motors]
    C -->|all sensors white| T[Corner logic]
    T --> H
```

### 1. Reading the line

`read_sensor.ino` selects each of the 8 channels on the multiplexer, waits 20 µs and reads the ADC. Each reading becomes a 1 (black line) or a 0 (white floor), and from those bits it builds three numbers:

| Sensor | 0 (left) | 1 | 2 | 3 | 4 | 5 | 6 | 7 (right) |
|---|---|---|---|---|---|---|---|---|
| Weight | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 |
| Bit | 128 | 64 | 32 | 16 | 8 | 4 | 2 | 1 |

- **Line position:** the average weight of the sensors that see black. With the line centred under sensors 3 and 4 it is (40 + 50) / 2 = **45**, the set-point.
- **Bit pattern:** one byte showing every sensor at once, for example `00011000` when centred. The corner logic reads this.
- **Count:** how many sensors see black.

### 2. Steering: PD, not full PID

`PID_Controller.ino` computes `error = 45 − position`, so the error runs from −35 to +35. The correction is

$$u = K_p \cdot e + K_d \cdot (e_k - e_{k-1}), \qquad K_p = 8,\; K_d = 100$$

and is applied in opposite directions: `right = 255 + u`, `left = 255 − u`. There is no integral term in this firmware.

### 3. Corners: remember, then spin

```mermaid
stateDiagram-v2
    [*] --> Following
    Following --> SawLeft: pattern 11111000 / 11110000 / 11111100
    Following --> SawRight: pattern 00011111 / 00001111 / 00111111
    SawLeft --> SpinLeft: all sensors white
    SawRight --> SpinRight: all sensors white
    SpinLeft --> Following: sensor 4 finds the line
    SpinRight --> Following: sensor 4 finds the line
```

A sharp corner first lights up one whole side of the bar, and then the line disappears. The robot remembers the side, waits 100 ms, and spins in place at PWM 80 until sensor 4 sees black again.

## 🔬 What the simulation shows

The simulator ports the firmware's logic line by line: the sensor weights, the integer division, the bit patterns, the PD law, the clamp and the corner spin. You can watch the controller's real habits:

- **Only the inner wheel slows down.** The base speed is already 255, the PWM maximum, so `255 + u` is clipped and the outer wheel never speeds up. Every turn comes from braking the inside wheel.
- **The derivative term kicks hard.** The sensors are digital, so the position jumps in steps of 5 or 10. A single step multiplied by Kd = 100 gives a correction of 500 or more, which drives one motor to full reverse for one loop. This is the spiky PWM trace in the animation; real gearmotors smooth it out because they cannot change speed in a few milliseconds.
- **The position is quantised.** `sensorWight / sumOnSensor` is integer division on the AVR, so the controller sees positions like 40, 45 and 50, never 42.7.

```bash
pip install numpy pillow matplotlib scipy
python simulation/line_follower_sim.py --check   # self-check: the robot must stay on the line
python simulation/line_follower_sim.py           # also writes docs/media/pid_simulation.gif
```

Every assumption (sensor pitch, wheel base, top speed, motor lag, loop time) sits at the top of the script, so you can change one and see what happens. With the signs of Kp and Kd flipped, the robot leaves the line almost at once and the self-check fails.

## 🖼️ Circuit and wiring

<div align="center">
<img src="hardware/Circuit-Diagram.jpg" width="90%" alt="Complete circuit diagram: 8-channel IR array, Arduino Nano, TB6612FNG driver, 3S LiPo and two micro metal gearmotors"/>

<img src="hardware/Diagram 1.jpg" width="45%" alt="Left motor wiring"/> <img src="hardware/Diagram 2.jpg" width="45%" alt="Right motor wiring"/>
</div>

| Signal | Pin | | Signal | Pin |
|---|---|---|---|---|
| Right motor fwd / back / PWM | D2 / D4 / D3 | | MUX S0 / S1 / S2 / S3 | D11 / D10 / D8 / D7 |
| Left motor fwd / back / PWM | D5 / D6 / D9 | | MUX signal | A7 |
| Button 1: sensor check | A0 | | Button 2: run | A1 |
| Status LED (lights during a corner) | D13 | | Button 3 | D12 (unused) |

## 🚀 Build and run

1. Open [`firmware/8IR_MUX_PID_Turns/8IR_MUX_PID_Turns.ino`](firmware/8IR_MUX_PID_Turns/8IR_MUX_PID_Turns.ino) in the Arduino IDE. The four helper tabs open with it.
2. Board: **Arduino Nano**, then Upload.
3. **Button 1:** sensor check. Open the Serial Monitor at 9600 baud and move the bar over the line; the bit pattern should change, for example `00011000`. If a sensor never switches, adjust the `200 / 300 / 500` thresholds in `read_sensor.ino` for your floor.
4. **Button 2:** run.
5. Tuning: raise `kp` until the robot follows with a slight wobble, then raise `kd` until the wobble dies. Lower `base_speed` first if it overshoots corners.

## 📁 Repository layout

```
PID-Line-Follower-Robot/
├── firmware/
│   ├── 8IR_MUX_PID_Turns/     ← the sketch to build (entry, PD controller, sensors, motors, corners)
│   └── earlier_stages/        ← main tabs of the tutorial's earlier steps, for reading only:
│                                 their helper tabs were not kept, so they do not compile on their own
├── simulation/
│   └── line_follower_sim.py   ← top-down simulator of the same control law
├── hardware/                  ← circuit and motor wiring diagrams
└── docs/
    ├── media/                 ← simulation animation
    └── motor_simulation_proteus.pdsprj   ← Proteus model of the motor driver stage
```

## 🙏 Credits

The line-follower design and firmware follow the 8-IR multiplexer tutorial series by **Robotech Innovator** (Aslam Hossain); their header is kept in `8IR_MUX_PID_Turns.ino`. The original design and code are theirs, not ours. In December 2025 we wrote to the creator, offering full credit, to ask about representing this line follower at IIT Bombay Techfest 2025–26 (Meshmerize).

Our part: building and preparing the robot for that event, the simulator, this documentation, the firmware layout, and a one-line fix (the right motor's PWM pin is now set as an output; the left one was set twice). The MIT licence covers these additions, not the original code.
