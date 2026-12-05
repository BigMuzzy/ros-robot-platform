# ROS2-AP Board — Functional Specification

**Status:** Draft. This document defines what the board must do, as a set of functional modules. Component selection, circuit design, pin assignment and connector types are left to the electrical engineer unless stated otherwise.

## 1. Overview

ROS2-AP (ROS2 Autonomous Platform) is a bridge board between a ROS2 master computer and a robot's actuators. It takes commands from two sources — a ROS2 master (over USB) and an RC receiver (SBUS, CRSF or PWM) — decides which source is in control, and sends one command stream to the actuators over PWM or CAN bus.

The board also provides an auxiliary serial port and a small GPIO expansion header for user peripherals.

### Target platforms

| Platform | Actuator channels |
|---|---|
| Ackermann steering | 2: throttle ESC + steering servo |
| Differential drive | 2: left motor + right motor |
| Mecanum / omni wheels | 4: one motor per wheel |

### Use case 1: RC platform conversion

An existing RC vehicle keeps its servo and ESC. The board sits between the receiver and the actuators.

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In              PWM Out ch1 ───────▶ Steering Servo/M1
                                         │   (SBUS/CRSF/PWM)    PWM Out ch2 ───────▶ Throttle ESC/M2
                                         │                      PWM Out ch3 ───────▶ Aux 1/M3
                                         │                      PWM Out ch4 ───────▶ Aux 2/M4
                                         │                                     │
                         ROS2 Master ◀─────▶ USB                               │
                        (RPi / Jetson)   │                                     │
                                         └─────────────────────────────────────┘
```

### Use case 2: New build with CAN motor drivers

Motors are driven by motor drivers connected over a shared CAN bus (VESC is one example). Motor power goes from the battery directly to the drivers, not through this board.

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │      ┌──────────┐
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In                             │  ┌──▶│ Driver 1 │──▶ Motor L
                                         │  (SBUS/CRSF/PWM)  CAN Bus ─────────────┤   └──────────┘
                                         │                                     │  │   ┌──────────┐
                                         │                                     │  └──▶│ Driver 2 │──▶ Motor R
                         ROS2 Master ◀─────▶ USB                               │      └──────────┘
                        (RPi / Jetson)   │                                     │
                                         └─────────────────────────────────────┘
```

Not all interfaces are used at once; the set depends on the build.

## 2. Functional modules

![ROS2-AP Board functional diagram](ros2-ap-functional-diagram.svg)

| # | Module | Role |
|---|---|---|
| M1 | Controller | Runs the firmware |
| M2 | Host link | Connection to the ROS2 master |
| M3 | RC input | Manual-control command source |
| M4 | PWM actuator output | Drives servos and ESCs |
| M5 | CAN actuator output | Drives motor drivers connected over CAN bus |
| M6 | Auxiliary serial | User serial device |
| M7 | GPIO expansion | User peripherals |
| M8 | Power | Battery input, logic rails, servo power, lidar power, battery sensing |
| M9 | On-board service and configuration | Status indicators, reset, interface mode selectors |
| M10 | Command arbitration and failsafe | Chooses the active command source; defines safe behaviour |
| M11 | Accessory bus | Robot-level indicators and controls as separate CAN nodes |

Each module below lists its purpose, its external interfaces, its requirements, and constraints the electrical design must respect.

### M1 — Controller

**Purpose:** A single microcontroller that runs the firmware: protocol handling for every interface, command arbitration (M10) and the micro-ROS client.

**Requirements:**

- The MCU is not fixed yet. It must provide, at the same time:
  - a USB device interface (M2);
  - one serial port for RC input, including SBUS framing (M3);
  - four pulse-width capture inputs (M3, PWM mode);
  - four PWM outputs with servo-grade timing resolution (M4);
  - one CAN 2.0 controller (M5), and a second one if the accessory bus (M11) is a separate bus;
  - one serial port for the auxiliary serial interface (M6);
  - one analogue input for battery voltage (M8);
  - general-purpose pins for M7, M9, the lidar power switch (M8) and the M10 heartbeat and cut-off status.
- It must be able to run a micro-ROS client.
- **Timekeeping:**
  - The controller keeps its clock synchronised to the ROS2 master over the host link (M2). Synchronisation repeats periodically while the link is up, not only at power-on, to correct clock drift.
  - Target accuracy relative to the master is about 1 ms.
  - Data is timestamped when it is acquired, using a local hardware timer, and converted to master time. It is not timestamped on arrival at the master.
  - Before the first successful synchronisation, data is either not published or is marked as unsynchronised.
  - No real-time clock (RTC) or backup battery is required. The board does not need to know the time when no master is connected.
  - The MCU must have a hardware timer with edge-capture capability available for an external time pulse (see M7).
- Wireless (WiFi / Bluetooth) is not required and is not used.
- A debug/console access point for firmware development must be available (it may share the USB port or be a separate header or test pads).
- Firmware must be updatable over the host USB port without opening an enclosure or using a programmer.

**Constraints:**

- Pin assignment is left to the electrical engineer. The final pin map must be documented and handed to firmware.

### M2 — Host link

**Purpose:** The data connection to the ROS2 master (Raspberry Pi, Jetson or similar).

**External interface:** One USB port, board as USB device.

**Requirements:**

- Carries a serial (CDC) stream for micro-ROS.
- Carries time synchronisation between the master and the controller (see M1).
- Used for firmware update (see M1).
- Can power the board on its own for development and bench work, with actuators unpowered (see M8).

**Constraints:**

- The board must never feed power back into the USB host.
- The port must withstand normal handling (ESD) and hot-plugging.

### M3 — RC input

**Purpose:** Receives manual-control commands from a standard RC receiver.

**External interface:** Signal, +5 V and ground for the receiver. Up to four signal lines.

**Requirements:**

- Three protocols, one active at a time:

  | Protocol | Signal lines | Notes |
  |---|---|---|
  | SBUS | 1 (receive only) | Inverted serial, 100 kbaud |
  | CRSF | 2 (transmit + receive) | Serial, 420 kbaud |
  | PWM | up to 4 (one per channel) | 50–400 Hz, 1–2 ms pulses |

- The active protocol is selected by the user on the board, without reflashing (see M9).
- The board powers the receiver from its 5 V rail.

**Constraints:**

- Signal inputs must tolerate 5 V logic levels from the receiver.
- A servo-style connector pinout (signal / +5 V / ground) is preferred so standard receiver leads plug in directly.

### M4 — PWM actuator output

**Purpose:** Sends position or speed commands to servos and ESCs. The target servos are high-voltage types (36–42 V supply) with a standard servo control signal.

**External interface:** Four signal outputs, each with signal and ground. Servo power is a separate output (see M8).

**Requirements:**

- Four independent channels, standard servo signal: 50–400 Hz, 1–2 ms pulse.
- Signal levels must be accepted by common servos and ESCs.
- Servo power is not carried on the signal connectors. It comes from the servo power output of M8.

**Constraints:**

- Outputs pass through the hardware cut-off defined in M10: no pulses unless the controller is running and healthy.
- The servo power voltage (36–42 V) must never appear on a connector that a standard 5 V servo or an RC receiver lead can plug into.
- If servo-style three-pin connectors are used for the signals, the centre pin is left unconnected, so an ESC's 5 V BEC output is not tied to anything on the board.

### M5 — CAN actuator output

**Purpose:** Commands motor drivers connected over CAN bus and reads their telemetry. The board is not tied to one driver family; the message protocol of a given driver is handled in firmware.

**External interface:** CAN high, CAN low, ground.

**Requirements:**

- CAN 2.0, up to 1 Mbit/s.
- Multi-drop bus with at least four motor-driver nodes.
- Bus termination on the board that the user can enable or disable.

**Constraints:**

- CAN transmission passes through the hardware cut-off defined in M10. Receiving may stay active.
- The motor drivers are normally powered from the same battery as this board; the design must account for the shared ground and for electrical noise from the drivers.

### M6 — Auxiliary serial

**Purpose:** A general serial port for a user device (GPS, Modbus device, other controller).

**External interface:** One port with data lines, power and ground.

**Requirements:**

- Three physical layers, one active at a time, selected by the user on the board without soldering:

  | Mode | Signals |
  |---|---|
  | TTL (3.3 V logic) | TX, RX |
  | RS-232 | TX, RX |
  | RS-485 (half-duplex) | A, B |

- RS-485 direction is controlled by the controller.
- RS-485 termination that the user can enable or disable.
- The port supplies 5 V and 3.3 V to the attached device.

**Constraints:**

- Only the selected physical layer may drive the connector and the controller's receive line; the unselected ones must not interfere.

### M7 — GPIO expansion

**Purpose:** Uncommitted pins for user-defined peripherals.

**External interface:** One header with seven GPIO pins, 3.3 V, 5 V and ground.

**Requirements:**

- Seven controller pins, usable as digital input or output.
- The set should allow at least one I²C bus and one SPI bus, and at least two analogue inputs.
- At least one pin supports hardware timer edge capture, so that a GNSS receiver's pulse-per-second (PPS) output can be timestamped precisely. Using PPS is optional and is a firmware feature; the hardware only has to make it possible.
- The header documents which pin supports which function.

### M8 — Power

**Purpose:** Powers the board, the servos and the lidar from the robot's battery, and the board's logic from USB during development.

**External interface:** Battery input, a servo power output and a lidar power output (two poles each). USB power comes through M2.

![M8 power diagram](ros2-ap-power-diagram.svg)

M8 consists of five blocks. The three supply blocks are separate so that servo and lidar load cannot disturb the logic rails.

| Block | Function |
|---|---|
| Input protection | Protects everything downstream from the battery input |
| Logic power | 5 V and 3.3 V rails for the board's own electronics and low-power attached devices |
| Servo power | Supply output for the high-voltage servos driven by M4 |
| Lidar power | Switched supply output for a lidar |
| Battery voltage sensing | Battery voltage measurement for the controller |

**Battery input and input protection:**

- Input range 7–60 V (2S LiPo up to 13S Li-ion). The target battery is 48 V nominal (13S, 39–55 V).
- Protected against reverse battery connection.
- Tolerates the voltage spikes and noise of a battery shared with motor controllers (regenerative braking, load dump).
- Tolerates hot-plugging the battery at 48 V.

**Logic power:**

- Rails: 5 V and 3.3 V (or whatever the chosen MCU needs).
- Sources: the battery, or USB 5 V with no battery. Both may be connected at the same time, in any order.
- With USB only, the board has full logic function.
- Rails stay in regulation in both battery and USB-only operation, and during servo and lidar load steps.
- Load estimate (to be refined once the MCU is chosen):

  | Consumer | Typical | Peak |
  |---|---|---|
  | Controller | 250 mA | 500 mA |
  | RC receiver | 50 mA | 100 mA |
  | CAN and serial interfaces | 70 mA | 105 mA |
  | LEDs | 20 mA | 40 mA |
  | GPIO expansion and serial-port devices | 50 mA | 150 mA |
  | **Total** | **~440 mA** | **~0.9 A** |

**Servo power:**

- A supply output for the servos, within their 36–42 V rating.
- Must hold the output inside that range across the whole target battery range (39–55 V). A low battery is below 42 V and a full one is above it, so the battery cannot simply be passed through.
- Output current is open (see open questions).
- Runs from the battery only. Below the battery voltage needed to hold the output in range, the output switches off cleanly; it must not sag.
- An overload or short circuit on the output must not disturb the logic rails.
- Tolerates energy fed back by the servos when they brake or are back-driven.

**Lidar power:**

- A supply output for a Livox Mid-360 lidar. The lidar's data connection (Ethernet) goes to the ROS2 master, not to this board.
- 12 V nominal. The lidar accepts 9–27 V.
- At least 1.5 A continuous. The lidar draws about 6.5 W in normal operation and up to about 14 W while heating itself in the cold; the engineer must confirm these figures and the start-up current against the Livox manual.
- Runs from the battery only, across the whole target battery range.
- The controller can switch the output on and off, so the ROS2 master can stop the lidar to save power.
- An overload or short circuit on the output must not disturb the logic rails.

**Battery voltage sensing:**

- The controller measures battery voltage across the full input range, accurate enough for a low-battery warning (about ±2 %).

**Power indication:** see M9.

### M9 — On-board service and configuration

**Purpose:** The minimum needed on the board itself to bring it up, service it and configure its interfaces. Robot-level indicators and controls (lights, buttons, displays) are not on this board; they are separate nodes on the accessory bus (M11).

**Requirements:**

| Element | Function |
|---|---|
| Power indicator | Board is powered. Independent of firmware. |
| Status indicator | Two states at least: healthy (heartbeat) and fault |
| Reset button | Restarts the controller |
| Firmware-update control | Whatever the chosen MCU needs to enter update mode (for example a boot button), if anything |
| RC mode selector | Selects SBUS / CRSF / PWM (M3); one spare position reserved |
| Serial mode selector | Selects TTL / RS-232 / RS-485 (M6) |
| Termination selectors | CAN (M5, M11) and RS-485 (M6) termination |

**Constraints:**

- The RC mode selector must not interfere with the controller's start-up or firmware-update mode in any position.
- No other indicators or user controls are placed on the board.

### M11 — Accessory bus

**Purpose:** Connects robot-level indicators and controls to the board as separate CAN nodes, in the way automotive body electronics are built. Examples: a stop-light or signal-light module, a status beacon, a button panel, a display. This replaces dedicated pins on the board for such functions; adding a function means adding a node, not changing the board.

**External interface:** CAN high, CAN low, ground. Whether the interface also supplies power to the nodes is open.

**Requirements:**

- CAN 2.0, multi-drop, at least eight accessory nodes.
- Bus termination on the board that the user can enable or disable.
- The controller publishes its state on the bus (for example: active command source, fault, braking, battery level) and receives inputs from nodes (for example: button presses).
- The controller sends a periodic heartbeat on the bus. Accessory nodes are expected to fall back to a defined default state on their own when the heartbeat stops.
- Accessory-bus transmission is not blocked by the M10 cut-off, so the board can still signal a fault state.

**Constraints:**

- A fault on the accessory bus or in any accessory node must not disturb motor control (M5).

**Open:** whether the accessory bus is a second, physically separate CAN bus or shares the motor-driver bus of M5; the message protocol; node power. See open questions.

### M10 — Command arbitration and failsafe

**Purpose:** Decides which command source drives the actuators, and what happens when something fails. This is mostly firmware, but it sets hardware requirements.

**Requirements (firmware):**

- RC has priority: the operator can take control from the ROS2 master at any time using the transmitter.
- If the active source stops sending valid commands, the actuators are commanded to a safe state (stop) within a defined timeout.
- If the RC link is lost, the board reports it to the ROS2 master and applies a configurable policy (stop, or continue under ROS control).

**Requirements (hardware):**

- A watchdog restarts the controller if the firmware hangs.
- **Hardware-forced safe state:** an output cut-off circuit, independent of the firmware, monitors a heartbeat signal from the controller. If the heartbeat stops, the circuit itself blocks all PWM output pulses and blocks CAN transmission from the board. Actuators then stop through their own signal-loss timeout.
- The cut-off is also active whenever the controller is unpowered, in reset or in firmware-update mode, so the outputs are safe by default and are released only by a running, healthy firmware.
- The cut-off must not be defeatable by a single firmware fault, such as a pin stuck high or low; the heartbeat must be a changing signal, not a static level.
- The controller can read the cut-off state, and the status indicator (M9) shows it as a fault.
- The cut-off time from heartbeat loss to outputs blocked is at most 100 ms (provisional).

**Open:** whether an emergency-stop input is needed. If so, it would trigger the same cut-off circuit. See open questions.

## 3. External interfaces — summary

Connector types are chosen by the electrical engineer. The table fixes the signals each interface must expose.

| Interface | Module | Signals |
|---|---|---|
| Host USB | M2 | USB data, 5 V in, ground |
| RC input | M3 | 4× signal, +5 V, ground (servo-style pinout preferred) |
| PWM outputs | M4 | 4× (signal, ground) |
| Servo power | M8 | Servo supply + (36–42 V), ground |
| CAN bus | M5 | CAN high, CAN low, ground |
| Auxiliary serial | M6 | 2 data lines (TX/RX or A/B), +5 V, +3.3 V, ground |
| GPIO expansion | M7 | 7× GPIO, +3.3 V, +5 V, ground |
| Accessory bus | M11 | CAN high, CAN low, ground (node power: open) |
| Battery input | M8 | Battery +, battery − |
| Lidar power | M8 | Lidar supply + (12 V), ground |

## 4. Deliverables expected from the electrical design

- Component selection, including the MCU, against the requirements above.
- Final pin map (MCU pin to function) for firmware.
- Connector types and pinouts.
- Confirmed power budget for the chosen parts.

## 5. Open questions

1. **MCU selection.** Not final. The leading candidate is the Baikal Electronics BE-U1000 (Baikal-U): two 200 MHz RISC-V cores plus a 100 MHz auxiliary core, USB 2.0 OTG, two CAN FD controllers, eight UARTs (two with RS-485 mode), QFN-88. A trial pin assignment against datasheet v1.4.1 shows all M1 requirements can be met at once. The fallback is the NIIET K1921VG015 (single 50 MHz RISC-V core, 1 MB flash, two classic CAN nodes, LQFP100), which also fits. To confirm before committing to the BE-U1000:
   - Timer capture and PWM details, from the BE-U1000 Reference Manual (available on request from the vendor). The datasheet confirms the features but not the channel-level behaviour.
   - Program memory: internal flash is 256 KB, so external flash is probably needed for micro-ROS.
   - Boot-mode pins: five GPIOs are sampled at reset and must not be driven by external devices at that moment.
   - Firmware update over USB uses the chip's USB boot mode, which is selected by those boot-mode pins.
   - Inputs are not 5 V tolerant; the chip needs an external 25 MHz clock; it can draw up to 250 mA on each of two supply domains.
   - The datasheet is marked preliminary, and availability in small quantities is unconfirmed.
   - micro-ROS has no ready-made port; the vendor SDK provides a GCC toolchain, an RTOS and USB and CAN FD drivers to build on.
2. **Emergency stop.** Does the board need an E-stop input that triggers the M10 cut-off? An E-stop button could also be an accessory node (M11), but then it depends on firmware; a hard-wired input to the cut-off does not.
3. **CAN FD.** M5 specifies classic CAN 2.0. Some motor drivers use CAN FD only. The leading MCU candidate supports CAN FD on both controllers, so the remaining decision is whether to require CAN FD-rated transceivers; the fallback MCU is classic CAN only.
4. **Accessory bus topology.** Is M11 a second, separate CAN bus, or does it share the motor-driver bus (M5)? A separate bus keeps accessory faults and traffic away from motor control and avoids clashes with the motor drivers' message protocol, but needs an MCU with two CAN controllers (or an added one). Both MCU candidates have two.
5. **Accessory bus protocol.** Which message protocol the accessory nodes use (for example CANopen, DroneCAN/Cyphal, or a project-specific one).
6. **Accessory node power.** Do nodes take power from the bus connector, and at what voltage and current, or are they powered separately?
7. **Cut-off timing.** The 100 ms cut-off time in M10 is provisional.
8. **Mechanical.** Board size, mounting and enclosure are not defined yet.
9. **Environment.** Operating temperature range and any ingress or vibration requirements are not defined yet.
10. **Servo power.** Which servo model, how many, and what continuous and peak current do they draw? This sets the size of the servo power block, which at 36–42 V could be the largest part of the board. If the total is large, it may be better to power the servos from a separate converter outside this board and keep only the signals here.
11. **Servo control signal.** M4 assumes the 36–42 V servos take a standard servo PWM signal. If they are commanded over CAN or RS-485 instead, they belong on M5 or M6.
12. **Low-voltage batteries.** The battery input range is 7–60 V, but the servo output needs roughly 39 V or more and the lidar output roughly 13 V or more. Is running on a small battery without servos (and without lidar below about 13 V) acceptable, or can the input range be narrowed to the 48 V battery?
