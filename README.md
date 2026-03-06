# ESP32 Closed-Loop Actuator System

A closed-loop stepper motor controller for a dual-Z gantry + horizontal X axis actuator system, built on ESP32 with quadrature encoder feedback and real-time position correction.

---

## Overview

This project controls three NEMA23 stepper motors:

- **Z1 + Z2** — vertical gantry axis, synchronized to drive a slider
- **X** — horizontal axis, mutually exclusive with Z

Each motor has a dedicated quadrature encoder. The system continuously compares the stepper's commanded position against the encoder's measured position and issues correction moves to eliminate slip. Z1 and Z2 additionally run a gantry sync pass to eliminate rack error between the two sides.

---

## Hardware

| Component | Specification |
|---|---|
| MCU | ESP32 DevKit 38-pin |
| Stepper motors | NEMA23, 200 step/rev, bipolar |
| Drivers | 3× TB6560 (one per motor) |
| Encoders | 3× 1000 PPR quadrature |
| Microstepping | 1/8 (set via TB6560 DIP switches) |

---

## Pin Assignment

### Z1 Motor
| Signal | GPIO | Board Label |
|---|---|---|
| Encoder A | 32 | 32 |
| Encoder B | 33 | 33 |
| STEP | 18 | 18 |
| DIR | 19 | 19 |
| EN | 21 | 21 |

### Z2 Motor
| Signal | GPIO | Board Label |
|---|---|---|
| Encoder A | 34 | 34 |
| Encoder B | 35 | 35 |
| STEP | 22 | 22 |
| DIR | 23 | 23 |
| EN | 25 | 25 |

### X Motor
| Signal | GPIO | Board Label |
|---|---|---|
| Encoder A | 36 | VP |
| Encoder B | 39 | VN |
| STEP | 26 | 26 |
| DIR | 27 | 27 |
| EN | 14 | 14 |

> **TB6560 Enable Polarity:** Active LOW by default (EN LOW = motor energized).  
> If your board uses active HIGH, change `TB6560_EN_ON` to `HIGH` and `TB6560_EN_OFF` to `LOW` at the top of the sketch.

---

## Wiring Notes

### External Pull-up Resistors (Required)

GPIO 34, 35, 36 (VP), and 39 (VN) have no internal pull-up resistor on the ESP32. You **must** add external pull-ups on all four encoder lines that use these pins, or you will get garbage encoder counts.

| Pin | Encoder line | Pull-up required |
|---|---|---|
| GPIO 32 | Z1 Enc A | No — internal pull-up works |
| GPIO 33 | Z1 Enc B | No — internal pull-up works |
| GPIO 34 | Z2 Enc A | **Yes — 4.7kΩ to 3.3V** |
| GPIO 35 | Z2 Enc B | **Yes — 4.7kΩ to 3.3V** |
| GPIO 36 (VP) | X Enc A | **Yes — 4.7kΩ to 3.3V** |
| GPIO 39 (VN) | X Enc B | **Yes — 4.7kΩ to 3.3V** |

### Z Motor Orientation

Z1 and Z2 face the **same direction** (both CW = up). Both receive identical STEP/DIR signals for base movement. If your gantry racks, swap the Z2 motor coil wires on the driver — do not change the code.

### Pins to Avoid

| GPIOs | Reason |
|---|---|
| 6, 7, 8, 9, 10, 11 | Internal flash — will crash ESP32 |
| 12 | Boot strapping pin — must be LOW at boot |
| 15 | Outputs PWM signal at boot |

---

## Mechanical Config

```
Steps per revolution  : 200 × 8 (microstepping) = 1600 steps
Encoder CPR           : 1000 PPR × 4 (quadrature) = 4000 counts
ENC_PER_STEP          : 4000 / 1600 = 2.5 counts per step
STEP_PER_ENC          : 1600 / 4000 = 0.4 steps per count
```

---

## Serial Commands

Connect at **115200 baud**, send commands with a newline (`\n`).

| Command | Action |
|---|---|
| `F` | Jog active axis forward |
| `R` | Jog active axis reverse |
| `S` | Smooth stop (deceleration ramp) |
| `T` | Toggle active axis (Z ↔ X) — waits for full stop |
| `Z` | Zero active axis position and encoder counts |
| `P` | Print full system status |
| `V###` | Set max speed — e.g. `V1500` |
| `A###` | Set acceleration — e.g. `A600` |
| `D###` | Set correction deadband — e.g. `D3` |

---

## How Correction Works

The stepper is open-loop by nature — it moves the commanded number of steps but has no way to detect a missed step under load. The encoder measures where the shaft *actually* went. Correction closes that gap.

Every main loop cycle, when the motor is fully stopped:

1. **Expected encoder position** is calculated from the stepper's commanded step count  
   `expected = stepPosition × 2.5`

2. **Error** is the difference between expected and actual encoder count  
   `error = expected − encoder.getCount()`

3. If the error exceeds the **deadband** (default 3 counts), a correction move is issued

4. A **float accumulator** carries sub-step remainders across cycles so nothing is lost to integer truncation — important because `STEP_PER_ENC = 0.4`, meaning most individual errors don't convert to whole steps cleanly

### Z Gantry Sync

After individual Z1 and Z2 corrections, a third sync pass compares the two encoder counts directly. If Z1 and Z2 have drifted apart (rack error), the leading side is trimmed back toward the average by half the delta per cycle. Trimming the leader back rather than pushing the lagger forward avoids overcurrent risk on a stalled side.

---

## State Machine

Each axis runs an independent state machine:

```
IDLE ──── F / R command ────► JOGGING
JOGGING ── S / limit hit ───► DECELERATING
DECELERATING ── speed==0 ───► IDLE
IDLE ──── error > deadband ─► CORRECTING
CORRECTING ── move done ────► IDLE
```

Correction only runs in `IDLE`. The toggle command (`T`) requests a stop on the active axis and waits for `IDLE` before switching — no abrupt cuts.

---

## Axis Toggle Behaviour

- Only one axis is active (energized) at a time
- Sending `T` initiates a smooth stop on the current axis
- Once fully stopped, drivers are swapped — current axis disabled, new axis enabled
- Position and encoder counts are preserved through the toggle

---

## Software Dependencies

Install via Arduino Library Manager:

- [AccelStepper](https://www.airspayce.com/mikem/arduino/AccelStepper/) by Mike McCauley
- [ESP32Encoder](https://github.com/madhephaestus/ESP32Encoder) by Kevin Harrington

---

## First Power-Up Checklist

```
1. Send P
   → All encoders should read 0, all states IDLE

2. Turn Z1 shaft by hand → Send P
   → Z1 Enc Count should change, Z2 and X should not

3. Turn Z2 shaft by hand → Send P
   → Z2 Enc Count should change

4. Turn X shaft by hand → Send P
   → X Enc Count should change

5. Send F → wait → Send S → wait for "Z IDLE"
   → CORR lines should appear in Serial Monitor
   → Send P, Error should be 0 or within deadband

6. Send T → Send F → Send S
   → Same correction behaviour on X axis

7. If correction hunts (oscillates), increase deadband: D5 or D8
```

---

## Tuning

| Parameter | Default | Effect |
|---|---|---|
| Max speed (`V`) | 1500 steps/s | Higher = faster jog, harder for encoder to keep up |
| Acceleration (`A`) | 600 steps/s² | Lower = smoother ramp, less mechanical shock |
| Deadband (`D`) | 3 counts | Higher = less sensitive correction, less hunting |

Start with a low speed (`V500`) and low acceleration (`A300`) on first bench test. Increase once correction is confirmed stable.

---

## Project Structure

```
full_closed_loop_system.ino   ← main sketch (single file)
README.md                     ← this file
```

---

## Development Stages

This code was built and validated in three stages:

| Stage | File | Status |
|---|---|---|
| 1 — X axis single motor, real-time correction | `X_axis_closed_loop.ino` | ✓ Validated |
| 2 — Z1 + Z2 sync added | integrated into full system | ✓ Integrated |
| 3 — Full system with axis toggle | `full_closed_loop_system.ino` | ✓ Current |

---
