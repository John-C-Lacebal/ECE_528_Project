# Odometry and Waypoint Navigation on the TI-RSLK MAX

**Course:** ECE 528/L Robotics and Embedded Systems, Fall 2026, CSUN
**Author:** John Lacebal
**Platform:** TI-RSLK MAX chassis with an MSP432P401R LaunchPad

---

## Project Overview

### Goals

- Estimate the robot's pose (x, y, heading) in real time from the wheel encoders (differential-drive dead reckoning).
- Control each wheel's speed with a closed-loop PI controller so the robot follows commanded speeds despite motor mismatch and battery sag.
- Drive waypoint paths autonomously (square, triangle, circle) and run turn and turn-and-drive commands, both from code and from a phone over Bluetooth.
- Measure the odometry error with experiments and reduce its systematic part with UMBmark calibration.

### Problem statement

Wheel odometry drifts: unequal wheel diameters and an uncertain wheelbase make the robot's estimate of its own position wrong, and the error grows with every meter driven. This project builds a complete odometry and navigation stack on a small embedded platform, measures how wrong it is, and calibrates it.

### Device

The MSP432P401R microcontroller (Arm Cortex-M4F with hardware floating point, 48 MHz) on its LaunchPad, mounted on the TI-RSLK MAX chassis. A single MCU runs everything; the PC and phone are used only for logging and commands. No other MCU was used.

### High-level block diagram

```mermaid
flowchart LR
    W["Waypoints and<br/>motion commands"] --> G["Go-to-goal navigation<br/>outputs v and w"]
    G --> P["PI wheel-speed control<br/>left and right"]
    P --> M["PWM + H-bridge<br/>motor drivers"]
    M --> R["Motors and wheels"]
    R --> T["Tachometers<br/>Timer_A3 capture"]
    T --> O["Odometry<br/>x, y, theta"]
    T --> P
    O --> G
    O -.-> U["USB UART log to PC"]
```

### Repository contents

| Path | Contents |
|---|---|
| `main.c` | Initialization, the 100 Hz control task, and the BLE command loop |
| `src/`, `inc/` | Drivers and modules (listed below) |
| `src/Clock.c` | 48 MHz clock setup (SMCLK = 12 MHz) |
| `src/Timer_A0_PWM.c`, `src/Motor.c` | Motor PWM, direction and sleep control, per-wheel `Motor_SetWheels()` |
| `src/Tachometer.c` | Timer_A3 edge capture, signed tick counters |
| `src/Timer_A1_Interrupt.c` | 100 Hz periodic interrupt |
| `src/Odometry.c` | Midpoint dead reckoning |
| `src/WheelControl.c` | Per-wheel PI speed controller |
| `src/Navigation.c` | Go-to-goal waypoint navigation |
| `src/MotionControls.c` | Blocking commands: turn, turn-and-drive, square, triangle, circle |
| `src/BLE_UART.c`, `src/Process_BLE_UART_Data.c` | Bluetooth UART driver and the text command processor |
| `src/EUSCI_A0_UART.c`, `src/GPIO.c`, `src/CortexM.c` | USB UART (printf), GPIO helpers, interrupt helpers |
| `umbmark_analysis.py`, `umbmark_data_template.csv` | UMBmark analysis script and data format |

### Build and run

1. Open the project in Code Composer Studio 12.6 and build the `Debug` configuration.
2. Flash the LaunchPad. Open a serial terminal on the XDS110 application UART at 115200 baud, 8N1, to see status output.
3. Connect a phone to the Bluefruit module (for example with the Bluefruit Connect UART tab, with a line feed appended to each message) and send a command from the table in System Architecture.

---

## System Architecture

### Control flow

A single fixed-rate interrupt does all of the real-time work, so every sample has the same time step:

1. **Timer_A1 interrupt at 100 Hz** (priority 2) runs, in this order: read the tick counters, `Odometry_Update()`, `Nav_Update()`, `WheelControl_Update()`.
2. **Timer_A3 capture interrupts** (priority 1) only update a signed tick counter for each wheel. They preempt the control loop but do almost no work.
3. **The main loop** handles Bluetooth messages and the blocking motion commands. It never touches the motors directly; only the control interrupt writes motor outputs.

### Design choices

| Choice | Why |
|---|---|
| One 100 Hz control interrupt | A constant dt for odometry and the PI loop. 100 Hz gives about 6 ticks per cycle at 200 mm/s, enough resolution to filter, and the motors cannot respond faster than that anyway. |
| Count signed ticks in the capture ISRs, use tick deltas per cycle | Keeps the ISRs short, and speed and distance both come from the same quantity. A period measurement is also available for low-speed diagnostics. |
| Both edges of encoder channel A, direction from channel B | 720 ticks per wheel revolution (measured). Direction is decoded in the ISR at the moment of the edge, with a per-wheel polarity setting because the motors are mirrored. |
| Speed loop underneath navigation | Navigation only commands body speed `v` and turn rate `omega`; the PI loops make the wheels follow. This hides motor mismatch from the navigator. |
| PI with feedforward, anti-windup and an acceleration limit | Feedforward lets the integral only trim; anti-windup stops the integral growing while the output is saturated; the 800 mm/s^2 limit reduces wheel slip. |
| Per-wheel diameters and a wheelbase constant | Calibration (UMBmark) gives each wheel its own effective diameter and corrects the wheelbase, so the constants live in one config header. |
| Telemetry buffered and printed after a run | No blocking I/O in the ISR, and no USB cable dragging on the robot during an accuracy test. |
| A stall check on every run | If the pose does not change for 3 s the move is aborted, so a blocked robot is never left pushing against a stall. |

### Odometry

Midpoint dead reckoning, updated every control cycle from the tick deltas:

```
dL, dR = tick delta * (pi * wheel diameter / 720)      per wheel
dS     = (dR + dL) / 2
dTheta = (dR - dL) / b                                 b = wheelbase
x     += dS * cos(theta + dTheta / 2)
y     += dS * sin(theta + dTheta / 2)
theta += dTheta                                        wrapped to [-pi, pi]
```

The frame is x forward and y left of the start pose, with heading counter-clockwise positive. The pose is readable from any context through a sequence-counter snapshot, so the main loop never sees a half-updated pose.

### Wheel-speed control

Per wheel, every cycle: measured speed = tick delta converted to mm/s and low-pass filtered; the reference speed slews toward the commanded speed at the acceleration limit; output = feedforward + deadband offset + Kp x error + integral, clamped to the PWM range, with the integral frozen while saturated.

### Navigation

Waypoints are visited in order using the distance `rho` and the heading error `alpha` to the next goal:

- **Turn-then-drive:** stop at each waypoint, turn in place until `|alpha|` is under about 2 degrees, then drive while steering. Used for squares and triangles.
- **Continuous:** no turn-in-place phase; forward speed drops as `|alpha|` grows and intermediate waypoints are captured within 40 mm. Used for the circle.
- Speed is `v = clamp(1.5 x rho, 40, 200) mm/s`, scaled down when the heading error is large; a waypoint counts as reached within 10 mm.

### Motion commands and Bluetooth interface

`MotionControls.c` provides blocking functions that start from the robot's current pose and release the motors when finished. Any bump switch stops a move, and a move with no progress for 3 s aborts. The Bluetooth message processor maps text messages onto them:

| Message | Action |
|---|---|
| `square` | `Motion_Square()`, side 600 mm, counter-clockwise |
| `triangle` | `Motion_Triangle()`, equilateral, side 600 mm |
| `circle` | `Motion_Circle()`, radius 300 mm |
| `T X` | `Motion_Turn(X)`: turn X degrees in place, positive = left |
| `TNM X Y` | `Motion_Turn_And_Drive(X, Y)`: turn X degrees, then drive Y mm straight |
| `stop` | Cancel any move and stop the motors (takes effect when the robot is idle, see Known limitations) |

Messages are not case-sensitive, and the sizes are constants at the top of `Process_BLE_UART_Data.c`.

### Calibration (UMBmark)

The robot drives a square clockwise and counter-clockwise (alternating, 5 runs each), the real end position is measured, and `umbmark_analysis.py` fits the wheel-diameter ratio and wheelbase errors that explain the end-point clusters. It prints new `WHEEL_DIAMETER_LEFT_MM`, `WHEEL_DIAMETER_RIGHT_MM` and `WHEEL_BASE_MM` values for the config header. The script was validated in a simulation with known injected errors before it was used on the robot.

---

## Interfaces and Peripherals Used

### MCU peripherals

| Peripheral | Purpose |
|---|---|
| Clock System | 48 MHz MCLK from the on-board crystal; SMCLK = 12 MHz |
| Timer_A0 (PWM) | Left and right motor PWM, 20 ms period, up/down mode |
| Timer_A1 | 100 Hz control-loop interrupt (SMCLK / 8, 15000 counts), priority 2 |
| Timer_A3 (capture) | Tachometer edge capture on both channels, both edges, priority 1 |
| eUSCI_A0 (UART) | USB back-channel: printf output at 115200 baud |
| eUSCI_A3 (UART) | Bluetooth module at 9600 baud (polled) |
| GPIO | Motor direction and sleep, tachometer channel B, bump switches, Bluetooth MOD pin |
| NVIC | Interrupt priorities: tachometer capture 1, control loop 2 |
| FPU | Single-precision math in the control interrupt |

### Pins

| Function | Pin | Notes |
|---|---|---|
| Right / left motor PWM | P2.6 (TA0.3) / P2.7 (TA0.4) | Timer_A0 output |
| Left / right motor direction | P5.4 / P5.5 | GPIO out, set = backward |
| Right / left driver sleep | P3.6 / P3.7 | GPIO out, high = enabled |
| Right / left tachometer A | P10.4 (TA3.0) / P10.5 (TA3.1) | Timer_A3 capture |
| Right / left tachometer B | P5.0 / P5.2 | GPIO in, direction |
| Bump switches | P4.0, P4.2, P4.3, P4.5, P4.6, P4.7 | GPIO in, pull-up, active low |
| USB UART RX / TX | P1.2 / P1.3 | eUSCI_A0, 115200 baud |
| Bluetooth UART RX / TX | P9.6 / P9.7 | eUSCI_A3, 9600 baud |
| Bluetooth MOD | P1.6 | GPIO out, low = data mode |

Port 9 is not used for anything else: the lab PMOD LED driver would take over P9.6 and P9.7, so it is never initialized.

### Components

| Component | Qty | Purpose |
|---|---|---|
| TI-RSLK MAX chassis kit | 1 | Chassis, two DC motors, wheels (70 mm), tachometers, motor driver board, bump switches |
| MSP432P401R LaunchPad | 1 | Microcontroller |
| Adafruit Bluefruit LE UART Friend | 1 | Wireless command link (BLE) |
| AA batteries | 6 | Motor and driver power (fresh cells for every calibration run) |
| USB cable | 1 | Programming and printf output |
| Tape measure, floor tape | | Ground truth for odometry experiments |
| PC with Python | 1 | UMBmark analysis |

### Connection diagram

```mermaid
flowchart TB
    PHONE["Phone app"] <-->|"BLE"| BLE["Bluefruit LE UART Friend"]
    BLE <-->|"UART 9600: P9.6, P9.7, MOD P1.6"| MCU["MSP432P401R LaunchPad"]
    MCU <-->|"USB UART 115200: P1.2, P1.3"| PC["PC terminal"]
    MCU -->|"PWM P2.6, P2.7, dir P5.4, P5.5, sleep P3.6, P3.7"| DRV["Chassis motor drivers"]
    DRV --> MOT["DC motors"]
    ENC["Tachometers"] -->|"A: P10.4, P10.5   B: P5.0, P5.2"| MCU
    BUMP["Bump switches"] -->|"P4.0, 2, 3, 5, 6, 7"| MCU
```

---

## Verification and Testing

### Strategy

The system was built and verified bottom-up, and each layer was tested before the next one was added: encoders by hand, then motors on a stand, then the speed loop, then floor runs for odometry, then navigation, then calibration. Floor tests print nothing while the robot moves; results are printed afterward. Hardware tests used a tape measure and a ruler as ground truth.

### Hardware tests and results

| Test | Purpose | Result |
|---|---|---|
| Encoder hand rotation | Check that edges are counted, forward counts up, and find ticks per revolution | About 7200 ticks in 10 wheel turns, so **720 ticks per revolution** (not 360). Direction polarity flipped to make forward positive. |
| Open-loop motor test on a stand | Check PWM, direction and sleep pins, loop timing, and sign on reversal | Pins work; 100 Hz timing confirmed. At equal duty the right motor ran about 4 to 9% faster than the left, which motivates closed-loop control. |
| Tachometer diagnostic | Tell a wiring fault from a firmware fault when ticks read zero | Pin polling saw thousands of edges while the capture registers were unset: a stale build, not wiring. A clean rebuild fixed it. |
| Speed step response (on a stand) | Check that the PI loop tracks, and tune gains | Wheels settled within about 2% of a 150 mm/s step. Gains were retuned after an overshoot at 300 mm/s and a weak integral term. |
| Straight-line distance (floor, target 500 mm) | Check the distance scale and its repeatability | Before the 720 fix odometry read 535 mm for a real 267 mm (a factor of two). After it, 5 runs gave a mean of **528 mm, standard deviation 6 mm**, against about 533 mm measured with a ruler: roughly 1% error. |
| 1 m square (turn-then-drive) | Check the navigator's turn, drive and arrive sequence | All four corners reached; odometry turns within about 0.3 degrees of ideal; tape measurements confirmed a closed square. |
| Stall detection | Make sure a blocked robot is not left pushing | A run with dead encoders aborted after 3 s with "NO MOTION DETECTED". |
| Triangle, circle, turn, turn-and-drive, Bluetooth commands | Check the new motion commands end to end | **TODO: fill in results from the hardware tests** (what was run, what happened, any problems). |

### Software-side tests

- **Calibration simulation:** the odometry and navigation logic were simulated with known wheel-diameter and wheelbase errors. The analysis script recovered the injected errors to within about 0.3%, and a single correction pass left only the navigator's own 10 mm stopping tolerance. The simulation also showed that the correction factors in Borenstein's UMBmark paper must be applied in the opposite order for this robot's coordinate frame.
- **Path geometry and parsing:** the square, triangle and circle waypoint generators were checked on a PC with stand-in hardware functions, including a rotated and offset start pose and clockwise mirroring; the Bluetooth message parser was tested against 21 messages (valid commands, extra spaces, lower case, missing numbers, look-alike words).

### UMBmark results

| | Baseline | After calibration |
|---|---|---|
| Systematic error E_max,syst (mm) | **TODO** | **TODO** |
| Mean end-point error (mm) | **TODO** | **TODO** |
| Worst end-point error (mm) | **TODO** | **TODO** |
| Wheel diameters (left / right, mm) | 70.0 / 70.0 | **TODO** |
| Wheelbase (mm) | 140.0 | **TODO** |

Procedure: 1 m square, 5 clockwise and 5 counter-clockwise runs alternating, fresh batteries, the same start mark every run.

### Known limitations

- The Bluetooth driver is the polled lab driver with no receive buffer, and the motion commands block until the move ends. A message sent during a move is lost, so `stop` only takes effect when the robot is idle. A bump switch is the way to stop a move in progress.
- The circle is a 16-sided polygon driven in continuous mode, and the robot cuts each vertex by up to 40 mm, so the real path runs slightly inside the ideal circle.
- Dead reckoning drifts: errors that calibration does not remove (wheel slip, floor surface) still grow with distance.

---

## Project Demonstration (Video Links)

| Video | What it shows | Link |
|---|---|---|
| Square run | The robot driving a 1 m square from a taped start mark, with the terminal output | **TODO: YouTube link** |
| Bluetooth commands | `T`, `TNM`, `square`, `triangle` and `circle` sent from the phone app | **TODO: YouTube link** |
| UMBmark run (optional) | One calibration run and the end-point measurement | **TODO: YouTube link** |

**Inputs:** a bump-switch press or a Bluetooth text message. **Expected behavior:** the robot carries out the command and ends at the expected pose. **Outputs:** the pose printed on the USB terminal and a status reply over Bluetooth.

---

## Conclusion

### What was accomplished

- A complete odometry and navigation stack on one MSP432P401R: interrupt-driven encoder capture, per-wheel PI speed control at 100 Hz, midpoint dead reckoning, and go-to-goal navigation.
- Distance odometry within about 1% over a 0.5 m straight run, and a 1 m square driven and verified.
- A command layer (turn, turn-and-drive, square, triangle, circle) reachable from code and from a phone over Bluetooth.
- A UMBmark procedure with an analysis script, validated in simulation before use on the robot.

### Challenges and lessons

- **A wrong constant halved every distance.** Ticks per revolution was 720, not the 360 assumed. Lesson: measure physical constants and check them with a ground-truth run before building on them.
- **Encoders read zero after a stale build.** Polling the pins directly, independent of the timer and interrupt, separated a wiring fault from a firmware fault in one test.
- **A blocked robot kept pushing.** The speed loop pushed harder against a stall, so every run now has a no-motion check.
- **A published formula did not match this robot's frame.** A simulation showed the UMBmark correction factors apply in the opposite order here, which would have doubled the error. Lesson: validate calibration math against a simulation with known errors before trusting it on hardware.
- **Blocking code and wireless control do not mix.** Making the motion commands blocking kept them simple but means the robot cannot hear a stop command mid-move, which is the main limitation of the current design.
