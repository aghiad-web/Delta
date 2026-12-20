# Delta — a low-cost, open-source delta robot

[العربية](README.ar.md)

<p align="center"><img src="images/delta-front.jpg" alt="Delta robot, front view" width="420"></p>

A delta robot built from 3D-printed parts, NEMA 17 steppers and an Arduino Mega, designed as an affordable teaching platform that students and researchers can build, use and modify.

Delta robots are known for speed and precision and are widely used for pick-and-place in packaging and electronics manufacturing. Their parallel design keeps the moving mass low, which allows high acceleration and accuracy. Commercial units are expensive; this project brings the same kinematics to a classroom budget.

## Goals

- Give students and researchers a working robot they can use hands-on and modify for their own needs.
- Cut cost compared with commercial systems by using 3D printing and locally available parts.
- Provide an applied platform for learning mechanical design, embedded programming and robot kinematics.

## Hardware

| Part | Details |
| --- | --- |
| Controller | Arduino Mega 2560 + RAMPS 1.4 |
| Motor drivers | 3 × TMC2209 in UART mode (single wire on pin 63/A9, addresses 0/1/2 set by MS1/MS2), R_sense 0.11 Ω, 1.7 A RMS |
| Motors | 3 × 17HS4401S (NEMA 17) |
| Transmission | Gear reduction on each upper arm; the firmware assumes 4:1 (200 × microsteps × 4 steps per arm revolution) |
| Homing | Mechanical microswitch on each arm, wired to the X/Y/Z MIN endstop inputs (D3, D14, D18) |
| Tool output | PWM output for a coil or electromagnet gripper (`COIL_PIN`, pin 9 in the firmware) |
| Frame and arms | 3D-printed parts designed in SolidWorks (see `Designs/`) |

### Geometry (mm)

| Parameter | Firmware name | Value |
| --- | --- | --- |
| Base triangle side | `f` | 252.9 |
| End-effector triangle side | `e` | 80.0 |
| Upper arm (bicep) length | `rf` | 190.0 |
| Lower arm (forearm) length | `re` | 239.8 |
| Home position (x, y, z) | `HOME_X/Y/Z` | (0, 0, −266) |

If you change the arm lengths or the gear ratio, update these constants and `stepRevFromMicrosteps()` in `Code/Delta.ino`.

### Photos

| Angled view | Side view | Top: motors, gear reduction and RAMPS board |
| --- | --- | --- |
| <img src="images/delta-angle.jpg" alt="Delta robot, angled view" width="260"> | <img src="images/delta-side.jpg" alt="Delta robot, side view" width="260"> | <img src="images/delta-top-electronics.jpg" alt="Top plate with three geared stepper motors and the RAMPS 1.4 board" width="260"> |

## Firmware features

- **Inverse kinematics:** `ik x y z` converts Cartesian targets in mm into joint angles, then into relative step moves.
- **Motion queue:** up to 64 queued moves, executed with trapezoidal acceleration and deceleration, synchronized across all three arms.
- **Homing:** each arm drives up to its microswitch with a fast seek, then a slow re-approach, with debounced switch inputs. The firmware also supports TMC2209 StallGuard (sensorless) homing if you wire the drivers' DIAG pins to the same inputs instead.
- **Live tuning over serial:** speed, acceleration, microstepping, homing speeds, StallGuard thresholds, TPWMTHRS and TCOOLTHRS, all without re-flashing.
- **Tool control:** on/off or PWM duty for the gripper coil.
- **Safety:** `estop` disables all drivers immediately.
- **Demo:** `dance` homes the robot and runs a short motion sequence.

## Getting started

1. Install the Arduino IDE and these libraries from the Library Manager: **TMCStepper** and **AccelStepper** (MultiStepper is included with AccelStepper; SoftwareSerial is built in).
2. Open `Code/Delta.ino`, select **Arduino Mega 2560** as the board, and upload.
3. Open the Serial Monitor at **115200 baud** with line ending set to **Newline**, then type `help`.
4. Home the robot, queue a few small moves and run them:

```
home
ik 0 0 -290  30 0 -290  0 30 -290  0 0 -290
start
```

Start with small moves close to the home position, and keep `estop` ready the first time you home and move the arms.

## Serial commands

| Command | What it does |
| --- | --- |
| `<dX> <dY> <dZ>` | Queue one relative move in steps (paste several triples to queue many) |
| `ik x y z [x y z ...]` | Inverse kinematics: queue moves to Cartesian targets in mm |
| `start` | Run all queued moves |
| `list` / `clear` | Show / empty the queue |
| `speed <v>` / `accel <a>` | Default speed (steps/s) / acceleration (steps/s²) |
| `mstep <n>` | Microstepping, 1–256 |
| `status` / `p` | Show settings / current step positions |
| `home` | Home all three arms against their microswitches |
| `homems <n>`, `homev <fast> <slow>`, `homea <a>`, `homeback <steps>` | Homing microsteps, speeds, acceleration, back-off |
| `sgfast <x> <y> <z>` / `sgslow <x> <y> <z>` | StallGuard thresholds (0–255) for the fast / slow pass; only used for sensorless homing |
| `sgmin <sps>` | Minimum speed at which StallGuard is trusted (sensorless homing only) |
| `tpwm <n>` / `tcool <n>` | TPWMTHRS / TCOOLTHRS registers |
| `endi <0\|1>` | Invert endstop polarity, if a switch reads triggered when open |
| `coil on`, `coil off`, `coil <0..255>`, `coil <0..100>%` | Gripper coil control |
| `stepsmm <x> <y> <z>` | Steps per mm (utility) |
| `estop` | Disable all drivers immediately |
| `dance` | Demo sequence |
| `help` | List all commands |

## Repository layout

```
Code/
  Delta.ino        Arduino firmware (kinematics, motion queue, homing, serial console)
Designs/           SolidWorks parts and assemblies: base, biceps with gear, forearms,
                   ball joints, end effector, brackets, stepper motor model
images/            Photos of the built robot
LICENSE            MIT License
```

## Roadmap

- Python + OpenCV vision on a host computer, sending `ik` targets over serial for camera-guided pick-and-place.
- STL exports of all printed parts and a bill of materials.

## Why it matters for education

Studies of educational robotics in STEM report a moderate positive effect on students' knowledge, skills and attitudes (effect size g ≈ 0.6). A delta robot that students can build and program themselves puts that hands-on learning within reach of schools and universities with small budgets.

## License

Released under the [MIT License](LICENSE).

## Author

Aghiad Jomah · [GitHub](https://github.com/aghiad-web) · [LinkedIn](https://www.linkedin.com/in/aghiadjomah/)
