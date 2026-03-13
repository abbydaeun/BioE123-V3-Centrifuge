# BioE123 V3 Centrifuge Controller

A closed-loop PID centrifuge control system for Arduino, featuring Hall effect sensor feedback, an LCD display, and serial command interface.

## Features

- **Closed-loop PID control** — Maintains target RPM using real-time feedback from a Hall effect sensor
- **Smooth ramping** — 5-second ramp-up and ramp-down phases prevent mechanical stress
- **16x4 LCD display** — Shows current state, target RPM, actual RPM, and time remaining
- **Serial command interface** — Set parameters and control the motor via serial monitor
- **Calibration mode** — PWM sweep to help characterize your motor
- **Emergency stop** — Physical cancel button with hardware interrupt

## Hardware Requirements

| Component | Specification |
|-----------|---------------|
| Microcontroller | Arduino (Uno, Nano, etc.) |
| Motor Driver | PWM-compatible DC motor driver |
| Hall Effect Sensor | Digital output (e.g., A3144) |
| Magnets | 2× mounted on rotor |
| LCD Display | 16x4 I2C (address 0x27) |
| Cancel Button | Momentary push button |

## Wiring Diagram

| Connection | Arduino Pin |
|------------|-------------|
| Motor driver PWM input | **5** |
| Cancel button | **3** (other leg → GND) |
| Hall effect sensor OUT | **7** (VCC → 5V, GND → GND) |
| LCD SDA | **A4** |
| LCD SCL | **A5** |
| LCD VCC | 5V |
| LCD GND | GND |
| Motor driver GND | GND |

> **Note:** The code comments mention A2/A3 for LCD, but standard I2C on most Arduinos uses A4 (SDA) and A5 (SCL). Verify your board's pinout.

## Serial Commands

Connect via Serial Monitor at **9600 baud**:

| Command | Description | Example |
|---------|-------------|---------|
| `rpm <value>` | Set target RPM (0–2000) | `rpm 1500` |
| `time <seconds>` | Set run duration (0 = unlimited, max 600s) | `time 120` |
| `start` | Begin ramp-up sequence | `start` |
| `stop` | Ramp down and stop motor | `stop` |
| `status` | Print current system state | `status` |
| `cal` | Run calibration PWM sweep | `cal` |

## Operating States

```
┌──────────────────────────────────────────────────────────────────┐
│                                                                  │
│   IDLE ──(start)──► RAMP_UP ──► HOLD ──(time elapsed)──► RAMP_DOWN ──► IDLE
│    ▲                                       │                      │
│    │                                       │                      │
│    └───────────────(stop)──────────────────┴──────────────────────┘
│
│   IDLE ──(cal)──► CALIBRATE ──(sweep complete)──► IDLE
│
└──────────────────────────────────────────────────────────────────┘
```

| State | Description |
|-------|-------------|
| **IDLE** | Motor stopped, awaiting commands |
| **RAMP_UP** | Open-loop acceleration over 5 seconds |
| **HOLD** | PID controller maintains target RPM |
| **RAMP_DOWN** | Controlled deceleration over 5 seconds |
| **CALIBRATE** | PWM sweep (15 PWM increments, 2s each) |

## Configuration

Key parameters can be adjusted at the top of the sketch:

```cpp
const int MAX_RPM         = 2000;   // Maximum allowable RPM
const int MIN_PWM         = 30;     // Minimum PWM to start motor
const int MAX_RUN_SECONDS = 600;    // Maximum run duration (10 min)

// Ramp timing
const unsigned long RAMP_UP_MS   = 5000;  // 5 second ramp-up
const unsigned long RAMP_DOWN_MS = 5000;  // 5 second ramp-down

// PID tuning
const float Kp = 0.05;   // Proportional gain
const float Ki = 0.001;  // Integral gain
const float Kd = 0.0;    // Derivative gain
```

## Calibration

Run calibration to determine the correct `MAX_RPM` value for your motor:

1. Ensure the motor is stopped (`stop` command if running)
2. Send `cal` via serial
3. The system sweeps PWM from 30 → 255 in increments of 15
4. Record the RPM at PWM=255 — this is your `MAX_RPM`
5. Update the constant and re-flash

## Usage Example

```
rpm 1200        // Set target to 1200 RPM
time 60         // Run for 60 seconds
start           // Begin operation
```

The LCD will display:
```
       HOLD        
TAR: 1200  RPM     
CUR: 1198  RPM     
Time Rem:  0:45    
```

## Dependencies

- **Wire.h** — I2C communication (built-in)
- **LiquidCrystal_I2C** — LCD library ([install via Library Manager](https://www.arduino.cc/reference/en/libraries/liquidcrystal-i2c/))

## Troubleshooting

| Issue | Solution |
|-------|----------|
| RPM reads 0 | Check Hall sensor wiring and magnet alignment |
| Motor doesn't spin | Verify motor driver connections and power supply |
| LCD shows nothing | Confirm I2C address (try 0x3F if 0x27 doesn't work) |
| RPM unstable | Adjust PID gains; increase `Kp` for faster response |
| Motor overshoots | Reduce `Kp` or add small `Kd` value |

## License

Part of the BioE123 course materials.
