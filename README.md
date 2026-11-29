# Robotic Arm – ART Competition

A 4-DOF robotic arm controlled over Bluetooth from a phone, built with an Arduino Nano for the **Arduino Robotic Training (ART) 2026** competition, where our team finished **4th**.

The arm supports two control modes:

- **Angle control**: move each joint directly from a phone app (Challenges 1 and 2).
- **Inverse kinematics**: send an `x,y,z` target in cm and the arm computes the joint angles itself (Challenge 3).

<!-- TODO: add a photo or GIF of the arm here -->
<!-- ![Robotic arm](media/arm.jpg) -->

---

## The Competition

| Challenge | Task |
|-----------|------|
| **1. Angle Control via Bluetooth** | Send angle commands to the servos to pick specific shapes and place them in predefined positions. |
| **2. Cube Stacking** | Using angle-based control, manipulate cubes and stack them to form a required word. |
| **3. Inverse Kinematics** | Control the arm with X, Y, Z coordinates, compute the joint angles, and reach the target with maximum accuracy. |

**Result: 4th place** (team of 4).

---

## Hardware

| Component | Quantity | Role |
|-----------|----------|------|
| Arduino Nano | 1 | Main controller |
| HC-05 Bluetooth module | 1 | Wireless link to the phone |
| MG996R servo | 3 | Arm joints |
| SG90 servo | 1 | Joint or gripper |
| Blue LED | 1 | Bluetooth status |
| Green LED | 1 | Power status |
| Buzzer | 1 | Connection feedback / manual beep |
| Mini power switch | 1 | Main power on/off |
| Female DC barrel jack | 1 | External power input |

### Pin mapping

| Function | Arduino pin |
|----------|-------------|
| Base servo | D9 |
| Shoulder servo | D10 |
| Elbow servo | D11 |
| Gripper servo | D5 |
| Buzzer | D2 |
| Bluetooth status LED | D13 |
| HC-05 STATE pin | D7 |
| HC-05 RX / TX | D0 / D1 (see [Known limitations](#known-limitations)) |

> **Power note:** MG996R servos draw high current. Power them from the external supply (through the barrel jack), not from the Arduino 5V pin, and share a common ground with the Arduino.

<!-- TODO: add wiring diagram: media/wiring.png -->

---

## Software

- Language: C++ (Arduino)
- IDE: Arduino IDE
- Libraries: `Servo.h`, `SoftwareSerial.h` (both included with the Arduino IDE)
- Phone app: <!-- TODO: app name --> (Bluetooth serial controller)

### Repository structure

```
Robotic-Arm-ART/
├── README.md
├── LICENSE
├── .gitignore
├── src/
│   ├── angle_control/
│   │   └── angle_control.ino          # Challenges 1 and 2
│   └── inverse_kinematics/
│       └── inverse_kinematics.ino     # Challenge 3
└── media/                             # photos and diagrams
```

---

## Mode 1: Angle Control (Challenges 1 and 2)

The phone sends single-character commands over Bluetooth (9600 baud). A joint keeps moving while its command is active and stops when `S` is received, so the app should send the command on button press and `S` on release.

| Command | Action |
|---------|--------|
| `L` | Base angle +1° per step |
| `R` | Base angle −1° per step |
| `F` | Shoulder angle +1° per step |
| `M` | Shoulder angle −1° per step |
| `Y` | Elbow angle +1° per step |
| `Z` | Elbow angle −1° per step |
| `P` | Close gripper |
| `p` | Open gripper |
| `E` | Buzzer on |
| `S` | Stop all movement and buzzer |

Movement is smoothed: angles change by 1° every 15 ms, and each joint is limited to 0–180°. The gripper moves gradually between its open (85°) and closed (5°) positions.

**Status feedback**

- **LED:** solid when a phone is connected, blinking (1 s) when not.
- **Buzzer:** a 3-second beep when a phone connects, and a 1 s on/off blink while disconnected.

---

## Mode 2: Inverse Kinematics (Challenge 3)

Send a target position as text over Bluetooth, ending with a newline:

```
x,y,z
```

Values are integers in **cm**, with `z = 0` at ground level. Example: `15,10,5`

The arm replies over Bluetooth with the computed angles (`IK OK → B:.. S:.. E:..`), or an error message (`IK: Out of reach`, `Invalid input`).

### How it works

The arm is modelled as a planar two-link arm sitting on a rotating base.

| Parameter | Value |
|-----------|-------|
| Link 1 (L1) | 14 cm |
| Link 2 (L2) | 24 cm |
| Base height | 6 cm |

1. **Base rotation:** `θ_base = atan2(y, x)`
2. **Reach and height:** `r = √(x² + y²)`, `z' = z − 6`
3. **Distance to target:** `d = √(r² + z'²)`. If `d > L1 + L2` the target is out of reach.
4. **Shoulder** (law of cosines):
   `cos A = (L1² + d² − L2²) / (2·L1·d)`, `θ_shoulder = acos(A) + atan2(z', r)`
5. **Elbow** (law of cosines):
   `cos C = (L1² + L2² − d²) / (2·L1·L2)`, `θ_elbow = acos(C)`

Angles are converted to degrees and limited to safe ranges (base 0–180°, shoulder 20–160°, elbow 30–150°). The servos then move smoothly toward the target (max 3° per 60 ms step, with a 2° deadzone).

---

## Getting Started

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Wire the components following the pin mapping above.
3. **Disconnect the HC-05 from pins D0/D1** while uploading, since they share the USB serial lines.
4. Open the sketch for the mode you want (`src/angle_control` or `src/inverse_kinematics`), select **Arduino Nano** and the right processor/port, then upload.
5. Pair your phone with the HC-05 (default PIN is usually `1234` or `0000`).
6. Open your Bluetooth serial app, connect, and send commands.

---

## Known limitations

- The HC-05 is wired to D0/D1 (the hardware serial pins) and `SoftwareSerial` is declared on the same pins. It works for our setup, but moving the HC-05 to other pins (for example D3/D4) would be more robust and would allow uploading and debugging with the module connected.
- The IK sketch does not control the gripper (it stays at 90°).
- The IK input accepts integer coordinates only.

---

## Team

Team of 4 members:

- <!-- TODO: Name 1 -->
- <!-- TODO: Name 2 -->
- <!-- TODO: Name 3 -->
- <!-- TODO: Name 4 -->

---

## License

This project is licensed under the [MIT License](LICENSE).
