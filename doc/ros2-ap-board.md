# ROS2-AP Board — Hardware Specification

## Overview

ROS2-AP (ROS2 Autonomous Platform) is a bridge board between a ROS2 master computer and robot actuators/sensors. It multiplexes commands from a ROS2 master (via USB) and an RC receiver (via SBUS/CRSF/PWM), outputting a single control stream to actuators via PWM or CAN bus.

The board also provides a universal serial port (TTL/RS-232/RS-485) and a 7-GPIO breakout for user-defined peripherals.

## Target Platforms

- **Ackermann steering** — 2 channels: throttle ESC + steering servo
- **Differential drive** — 2 channels: left motor + right motor
- **Mecanum/omni wheels** — 4 channels: one motor per wheel

## MCU

**Module:** ESP32-S3-WROOM-1-N16R8

| Parameter | Value |
|---|---|
| CPU | Dual-core Xtensa LX7 @ 240 MHz |
| SRAM | 512 KB |
| PSRAM | 8 MB (OPI) |
| Flash | 16 MB |
| USB | Native USB OTG 1.1 (GPIO19, GPIO20 — fixed) |
| WiFi | 802.11 b/g/n, 2.4 GHz |
| BLE | 5.0 |
| Antenna | U.FL connector (external antenna variant) |
| Temp range | -40 to +85 °C |

**Note:** The N16R8 module uses Octal SPI for flash/PSRAM, consuming GPIO26-GPIO37 internally. These GPIOs are not available. Of the 33 GPIOs broken out on the module, 29 are usable (25 safe + 4 strapping pins usable with care).

# System Architecture

## Use Case 1: RC platform conversion

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In              PWM Out ch1 ───────▶ Steering Servo/M1
                                         │   (SBUS/CRSF/PWM)    PWM Out ch2 ───────▶ Throttle ESC/M2
                                         │                      PWM Out ch3 ───────▶ Aux 1/M3
                                         │                      PWM Out ch4 ───────▶ Aux 2/M4
                                         │                                     │
                         ROS2 Master ◀─────▶ USB (OTG)                         │
                        (RPi / Jetson)   │                                     │
                                         └─────────────────────────────────────┘
```

## Use Case 2: New build with VESC motor controllers

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │      ┌──────────┐
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In                             │  ┌──▶│ VESC #1  │──▶ Motor L
                                         │  (SBUS/CRSF/PWM)  CAN Bus ─────────────┤   └──────────┘
                                         │                    (TWAI)           │  │   ┌──────────┐
                                         │                                     │  └──▶│ VESC #2  │──▶ Motor R
                         ROS2 Master ◀─────▶ USB (OTG)                         │      └──────────┘
                        (RPi / Jetson)   │                                     │
                                         │                                     │
                                         └─────────────────────────────────────┘
```

## Full board connections

Not all interfaces are used simultaneously — the set depends on the build configuration.

```
                              ┌─────────────────────────────────────────────────────┐
                              │          ROS2-AP Board (ESP32-S3)                   │
                              │                                                     │
                              │ SBUS/CRSF/PWM In             PWM ch1-ch4            │      Servos / ESCs
RC Receiver ────────────────────▶                                      ──────────────────▶ (drive motors)
                              │ (UART1/RMT) [J2a-d]          [J3-J6]                │
                              │                                                     │
                              │ USB OTG                                             │      VESC motor
ROS2 Master   ◀─────────────────▶                           CAN Bus (TWAI) ──────────────▶ controllers
(RPi / Jetson)                │ (CDC serial) [J1]           [J7]                    │
                              │                                                     │
                              │ Serial Port (UART2)                                 │
Serial Device ◀─────────────────▶                           GPIO Breakout ───────────────▶ (7 GPIOs)
(GPS/Modbus/…)                │ (TTL/232/485) [J8]          [J10]                   │
                              │                                                     │
                              │ XT30 Power In                                       │
Battery  ───────────────────────▶                                                   │
(7-60V)                       │ [J9]                                                │
                              │                                                     │
                              │ 5V also via USB-C [J1]                              │
                              │ (dev / bench power)                                 │
                              │                                                     │
                              │ Internal: MUX logic, DIP switch (RC mode),          │
                              │ pin jumper (serial mode), 2x status LEDs,           │
                              │ RESET + BOOT buttons, ADC (V_BAT),                  │
                              │ Buck (7-60V to 5V), LDO (3.3V)                      │
                              │                                                     │
                              └─────────────────────────────────────────────────────┘
```

# Interfaces

## RC Input — SBUS / CRSF / PWM

Three protocols supported, one active at a time, selected by 2-bit DIP switch:

| Protocol | Electrical | Baud / Frequency | Wires | Peripheral |
|---|---|---|---|---|
| SBUS | Inverted UART | 100 kbaud | 1 (RX only) | UART1 (HW inversion) |
| CRSF | UART | 420 kbaud | 2 (TX + RX) | UART1 |
| PWM Input | 50-400 Hz pulse, 1-2 ms | — | Up to 4 | RMT (4 RX channels, 12.5 ns resolution) |

### DIP Switch Encoding

| DIP [1:0] | Mode | Active Pins |
|---|---|---|
| `00` | SBUS | GPIO4 |
| `01` | CRSF | GPIO4, GPIO5 |
| `10` | PWM Input | GPIO4, GPIO5, GPIO6, GPIO7 |
| `11` | Reserved | — |

### Shared GPIO Scheme

4 data GPIOs are shared between UART1 and RMT via ESP32-S3 GPIO matrix (runtime reassignment):

| Physical GPIO | SBUS Mode | CRSF Mode | PWM Input Mode | Connector |
|---|---|---|---|---|
| GPIO4 | UART1_RX (inverted) | UART1_RX | RMT_RX_CH0 | J2a signal |
| GPIO5 | unused | UART1_TX | RMT_RX_CH1 | J2b signal |
| GPIO6 | unused | unused | RMT_RX_CH2 | J2c signal |
| GPIO7 | unused | unused | RMT_RX_CH3 | J2d signal |

**GPIO count:** 4 data + 2 DIP switch = 6 GPIOs total.

## PWM Actuator Output

4 channels, standard servo/ESC PWM signal.

| Parameter | Value |
|---|---|
| Channels | 4 (ch1-ch4) |
| Signal | 50-400 Hz, 1-2 ms pulse |
| Peripheral | MCPWM (2 groups × 3 timers × 2 operators = 12 available) |
| GPIOs | 4 |

## CAN Bus

| Parameter | Value |
|---|---|
| Controller | ESP32-S3 built-in TWAI (CAN 2.0) |
| Transceiver | External — SN65HVD230 or MCP2551 |
| GPIOs | 2 (TX + RX) |
| Primary use | VESC motor controllers (multi-drop, unique IDs) |

## Serial Port (UART2 — TTL / RS-232 / RS-485)

Selectable physical layer via pin jumper header. All three transceiver circuits are populated on PCB; jumper routes one to connector J8.

| Mode | Transceiver IC | Electrical |
|---|---|---|
| TTL (3.3V) | None (direct) | 3.3V logic, TX + RX |
| RS-232 | MAX3232 / SP3232 | ±3-12V, TX + RX |
| RS-485 | MAX485 / SP3485 | Differential A + B (half-duplex) |

### Signal Routing

```
ESP32-S3 UART2
    │
    ├─ TX ──┬── [direct] ─────────────────── TTL TX  (3.3V)
    │       ├── [MAX3232 T_IN → T_OUT] ───── RS-232 TX (±12V)
    │       └── [MAX485 DI] ──────────────── RS-485 A/B (via DE)
    │            Selected by pin jumper
    │
    ├─ RX ──┬── [direct] ─────────────────── TTL RX  (3.3V)
    │       ├── [MAX3232 R_OUT ← R_IN] ───── RS-232 RX (±12V)
    │       └── [MAX485 RO] ──────────────── RS-485 A/B (via RE)
    │            Selected by pin jumper
    │
    └─ DE/RE GPIO ──▶ MAX485 DE + RE pins (active only in RS-485 mode)
```

### RS-485 Direction Control

DE and RE pins tied together, driven by dedicated GPIO:
- **High** → transmit (driver enabled)
- **Low** → receive (receiver enabled)

**GPIO count:** 2 (UART2 TX + RX) + 1 (DE/RE) = 3 GPIOs. Pin jumper requires no GPIO.

## USB OTG

| Parameter | Value |
|---|---|
| Function | ROS2 master link (USB CDC serial via micro-ROS) + firmware flashing |
| GPIOs | 2 (GPIO19, GPIO20 — fixed) |
| Speed | USB 1.1 Full Speed (12 Mbps) |

# GPIO Budget

| # | Interface | GPIOs | Notes |
|---|---|---|---|
| 1 | USB OTG | 2 | GPIO19, GPIO20 (fixed) |
| 2 | UART0 (debug) | 2 | GPIO43, GPIO44 (fixed) |
| 3 | RC input data lines | 4 | Shared UART1/RMT via GPIO matrix |
| 4 | RC mode select (DIP switch) | 2 | GPIO21 + GPIO46 (input-only strapping) |
| 5 | UART2 (serial port) | 2 | TX + RX through transceiver |
| 6 | RS-485 DE/RE | 1 | MAX485 direction control |
| 7 | CAN bus (TWAI) | 2 | TX + RX to transceiver |
| 8 | PWM actuator outputs | 4 | ch1-ch4 |
| 9 | LED TX/RX | 1 | USB activity |
| 10 | LED Status | 1 | Bi-color LED |
| 11 | ADC battery voltage | 1 | Resistor divider input |
| | **Total allocated** | **22** | |
| | **Available on module** | **29** | 25 safe + 4 strapping |
| | **GPIO breakout (J10)** | **7** | Uncommitted — user-defined I/O |

## MCU Pin Assignment

Recommended GPIO-to-function mapping. ESP32-S3 GPIO matrix allows runtime remapping of UART, MCPWM, RMT, TWAI, I2C, and SPI to any GPIO — only USB (GPIO19/20) is physically fixed. The assignments below are chosen to avoid strapping pin conflicts and ADC2/WiFi contention.

**Strapping pins** (active during boot only, safe for general use after boot):
- GPIO0 — boot mode select (1=normal, 0=download). Used for BOOT button.
- GPIO3 — JTAG signal source (default high=disabled). Leave unloaded or pull high.
- GPIO45 — VDD_SPI voltage (must be low for 3.3V on N16R8). Pull low externally.
- GPIO46 — boot log verbosity (input-only). Safe for DIP switch.

**ADC note:** ADC2 (GPIO11-20) cannot operate while WiFi is active. Battery voltage sensing uses ADC1 (GPIO1-10).

| GPIO | Board Function | Dir | Peripheral | Connector / Component |
|---|---|---|---|---|
| GPIO0 | BOOT button | In | Strapping | Tactile switch (10k pull-up, 100nF) |
| GPIO1 | ADC battery voltage | In | ADC1_CH0 | Resistor divider from V_BAT |
| GPIO2 | PWM ch1 | Out | MCPWM0 | J3 signal |
| GPIO3 | (reserved) | — | Strapping | NC — pull high (10k) to disable JTAG |
| GPIO4 | RC data A | I/O | UART1_RX / RMT_CH0 | J2a signal |
| GPIO5 | RC data B | I/O | UART1_TX / RMT_CH1 | J2b signal |
| GPIO6 | RC data C | In | RMT_CH2 | J2c signal |
| GPIO7 | RC data D | In | RMT_CH3 | J2d signal |
| GPIO8 | RS-485 DE/RE | Out | GPIO | MAX485 DE+RE (active in RS-485 mode) |
| GPIO9 | CAN TX | Out | TWAI_TX | CAN transceiver TXD → J7 |
| GPIO10 | CAN RX | In | TWAI_RX | CAN transceiver RXD → J7 |
| GPIO11 | PWM ch2 | Out | MCPWM0 | J4 signal |
| GPIO12 | PWM ch3 | Out | MCPWM1 | J5 signal |
| GPIO13 | PWM ch4 | Out | MCPWM1 | J6 signal |
| GPIO14 | GPIO breakout 1 | I/O | User-defined | J10 pin 1 |
| GPIO15 | GPIO breakout 2 | I/O | User-defined | J10 pin 2 |
| GPIO16 | GPIO breakout 3 | I/O | User-defined | J10 pin 3 |
| GPIO17 | UART2 TX | Out | UART2_TX | Serial transceiver TX path → J8 |
| GPIO18 | UART2 RX | In | UART2_RX | Serial transceiver RX path → J8 |
| GPIO19 | USB D− | I/O | USB_OTG | J1 USB-C (fixed — not remappable) |
| GPIO20 | USB D+ | I/O | USB_OTG | J1 USB-C (fixed — not remappable) |
| GPIO21 | DIP switch bit 1 | In | GPIO | DIP switch (RC mode select) |
| GPIO26-37 | — | — | Octal SPI | Internal flash/PSRAM (N16R8) — not available |
| GPIO38 | GPIO breakout 4 | I/O | User-defined | J10 pin 4 |
| GPIO39 | GPIO breakout 5 | I/O | User-defined | J10 pin 5 |
| GPIO40 | GPIO breakout 6 | I/O | User-defined | J10 pin 6 |
| GPIO41 | GPIO breakout 7 | I/O | User-defined | J10 pin 7 |
| GPIO42 | LED TX/RX | Out | GPIO | Blue LED (USB activity) |
| GPIO43 | UART0 TX | Out | UART0_TX | Debug console (fixed by convention) |
| GPIO44 | UART0 RX | In | UART0_RX | Debug console (fixed by convention) |
| GPIO45 | (reserved) | — | Strapping | NC — pull low (10k) for 3.3V VDD_SPI |
| GPIO46 | DIP switch bit 0 | In | GPIO | DIP switch (RC mode select). Input-only. |
| GPIO47 | LED Status | Out | GPIO | Bi-color LED (heartbeat / fault) |
| GPIO48 | (reserved) | — | — | NC or test pad |

**Totals:** 22 allocated + 7 breakout (J10) + 1 BOOT + 3 reserved = 33 module pins.

## UART Budget

| UART | Allocation |
|---|---|
| UART0 | Debug console / firmware flashing |
| UART1 | RC input — SBUS or CRSF (GPIOs shared with RMT for PWM mode) |
| UART2 | Serial port (J8) — TTL / RS-232 / RS-485 |

# Connectors

## Summary

| Connector | Type | Pins | Purpose |
|---|---|---|---|
| J1 | USB-C | — | ROS2 master + 5V power + flashing |
| J2a-J2d | 4× 3-pin JR header (2.54 mm) | 3 each | RC input (SBUS/CRSF/PWM) |
| J3-J6 | 3-pin JR header (2.54 mm) | 3 each | PWM actuator outputs ch1-ch4 |
| J7 | JST-GH 4-pin (1.25 mm) | 4 | CAN bus |
| J8 | JST-GH 5-pin (1.25 mm) | 5 | Serial port (TTL/RS-232/RS-485) |
| J9 | XT30 male | 2 | Battery power input |
| J10 | 2×5 pin header (2.54 mm) | 10 | GPIO breakout |

## J1 — USB-C

USB CDC serial for ROS2 master link. Also provides:
- 5V power input during development (from host USB)
- Firmware flashing and debug console (UART0)

When battery is connected (J9), USB provides data only. ORing circuit prevents conflict (see Power section).

## J2a-J2d — RC Input (4× JR headers)

Pin order: Signal / +5V / GND (JR/Hitec standard). All four headers share +5V and GND rails.

| Mode | Headers Used | Signal routing |
|---|---|---|
| SBUS | J2a only | J2a signal → UART1_RX (inverted) |
| CRSF | J2a + J2b | J2a signal → UART1_RX, J2b signal → UART1_TX |
| PWM | J2a-J2d | J2a-J2d signals → RMT_RX_CH0-CH3 |

2-bit DIP switch near J2a-J2d selects mode.

## J3-J6 — PWM Actuator Outputs (JR headers)

Pin order: Signal / +5V / GND. Four identical servo/ESC outputs.

+5V servo rail on J3-J6 is connected together. Powered from board regulator or external BEC. **Solder jumper** option to isolate servo +5V rail from board +5V (prevents back-feeding from external BEC).

## J7 — CAN Bus (JST-GH 4-pin)

| Pin | Signal |
|---|---|
| 1 | +5V |
| 2 | CANH |
| 3 | CANL |
| 4 | GND |

## J8 — Serial Port (JST-GH 5-pin)

Signals on pins 1-2 depend on physical layer selected by pin jumper:

| Pin | TTL Mode | RS-232 Mode | RS-485 Mode |
|---|---|---|---|
| 1 | TX (3.3V) | TX (±12V) | A (differential +) |
| 2 | RX (3.3V) | RX (±12V) | B (differential −) |
| 3 | +5V | +5V | +5V |
| 4 | +3.3V | — | — |
| 5 | GND | GND | GND |

**RS-485 termination:** 120 Ω solder jumper between pins 1 and 2 (A/B) for end-of-bus termination.

## J9 — Battery Power Input (XT30)

| Parameter | Value |
|---|---|
| Connector | XT30 male |
| Input range | 7-60V (2S LiPo through 13S Li-ion) |
| Target battery | 48V nominal (13S Li-ion, 39-55V actual) |
| Rating | 30A continuous |

Drive motor power goes directly to VESCs, not through this board.

## J10 — GPIO Breakout (2×5 pin header)

| Pin | Signal |
|---|---|
| 1-7 | GPIO 1-7 (uncommitted) |
| 8 | +3.3V |
| 9 | +5V |
| 10 | GND |

# On-board Components

## Status LEDs

| LED | Color | Function | GPIO |
|---|---|---|---|
| Power | Green | Board powered. Hardwired to power rail via resistor. | None |
| TX/RX | Blue | USB communication activity | 1 |
| Status | Red/Green | Green blink = heartbeat. Red = fault. | 1 (bi-color LED) |

## Push Buttons

| Button | Connection | Function |
|---|---|---|
| RESET | EN pin (active low, 10k pull-up to 3.3V, 100 nF decoupling) | Board reset |
| BOOT | GPIO0 (active low, 10k pull-up to 3.3V, 100 nF decoupling) | Hold during RESET → USB download mode |

GPIO0 is a strapping pin — not consumed from the application GPIO budget.

## DIP Switch (2-bit)

Near J2a-J2d. Selects RC input protocol (see RC Input section). 2 GPIOs, active at boot.

## Pin Jumper Header (3-position)

Selects serial port physical layer: TTL / RS-232 / RS-485 (see Serial Port section). No GPIO required.

# Power System

## Power Architecture

```
                    ┌─────────────────────────────────────────────────────┐
                    │                  ROS2-AP Board                      │
                    │                                                     │
 Battery ──XT30──▶  │ ─▶ Reverse polarity protection ─▶ V_BAT bus         │
 (7-60V)            │                                      │              │
                    │                                      │              │
                    │                                      ▼              │
                    │                                Buck converter       │
                    │                                (7-60V → 5V)         │
                    │                                      │              │
                    │                                      ▼              │
 USB-C ──────────▶  │ ─▶ 5V_USB ──▶ OR gate ──▶ 5V rail                   │
 (5V, data+power)   │                              │                      │
                    │                    ┌─────────┤                      │
                    │                    ▼         ▼                      │
                    │               LDO (3.3V)  Servo rail (J3-J6)        │
                    │                    │        (isolatable via         │
                    │                    ▼         solder jumper)         │
                    │              3.3V rail                              │
                    │              (ESP32-S3, serial port, GPIO breakout) │
                    │                                                     │
                    │   ADC ◀── resistor divider ◀── V_BAT                │
                    └─────────────────────────────────────────────────────┘
```

## Power Rails

| Rail | Voltage | Source | Consumers |
|---|---|---|---|
| V_BAT | 7-60V | J9 (XT30) | ADC voltage sense only |
| 5V | 5.0V | Buck from V_BAT, or USB 5V (ORing) | ESP32-S3, servo rail, RC receiver (J2), CAN transceiver, serial transceivers |
| 3.3V | 3.3V | LDO from 5V | ESP32-S3 core, TTL serial, GPIO breakout peripherals |

## 5V Current Budget

| Consumer | Typical | Peak |
|---|---|---|
| ESP32-S3 module | 250 mA | 500 mA |
| RC receiver (J2 +5V) | 50 mA | 100 mA |
| CAN transceiver | 50 mA | 75 mA |
| Serial transceivers (MAX3232 + MAX485) | 20 mA | 30 mA |
| Status LEDs | 20 mA | 40 mA |
| GPIO breakout peripherals (via 3.3V LDO) | 50 mA | 150 mA |
| **Board total (no servos)** | **~440 mA** | **~895 mA** |
| Servos (if on board rail) | 500 mA | 3 A+ |
| **Board total (with servos)** | **~1 A** | **~4 A** |

## Buck Converter (V_BAT → 5V)

| Parameter | Specification |
|---|---|
| Input voltage | 7-60V |
| Output voltage | 5.0V |
| Output current | 3A minimum (5A recommended for servo margin) |
| Efficiency | >85% across load range |
| Switching frequency | 500 kHz+ |

Candidate parts:

| Part | Manufacturer | V_in max | I_out |
|---|---|---|---|
| TPS54560 | TI | 60V | 5A |
| MP9486 | MPS | 80V | 3.5A |
| LMR36015 | TI | 60V | 1.5A |

## 3.3V LDO (5V → 3.3V)

| Parameter | Specification |
|---|---|
| Input | 5V rail |
| Output | 3.3V |
| Current | 500 mA minimum |
| Dropout | <500 mV |

External LDO powers the 3.3V rail for expansion peripherals — avoids overloading the module's internal regulator.

Candidate: AMS1117-3.3 or AP2112K-3.3.

## USB Power ORing

Schottky diode or ideal diode controller selects between USB 5V and buck converter 5V:

- **Battery connected:** Buck supplies 5V. Diode prevents back-feeding USB host.
- **USB only:** USB 5V powers board for development/flashing. Servos unavailable (insufficient current).
- **Both connected:** Buck wins (higher voltage after diode drop).

## Reverse Polarity Protection

N-channel MOSFET on the low side (ground path), gate driven by V_BAT.

| Parameter | Requirement |
|---|---|
| V_DS | ≥100V |
| R_DS(on) | Low (minimize drop and heat) |
| Candidate | SQJ482EP or similar |

## Battery Voltage Sensing

| Parameter | Value |
|---|---|
| Method | Resistor divider → ESP32-S3 ADC (12-bit, 0-3.3V) |
| Divider ratio | 20:1 (190k + 10k) — maps 0-60V to 0-3V |
| Filtering | 100 nF on ADC pin |
