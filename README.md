# Universal RC Transmitter & Receiver (Arduino + nRF24L01+)

[![Arduino CI](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/actions/workflows/ci.yml/badge.svg)](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/actions/workflows/ci.yml)
[![Firmware Release](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/actions/workflows/release.yml/badge.svg)](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/actions/workflows/release.yml)
[![Platform](https://img.shields.io/badge/Platform-Arduino%20Uno%20%2F%20Nano%20(ATmega328P)-00979D?logo=arduino)](https://www.arduino.cc/)
[![Radio](https://img.shields.io/badge/Radio-nRF24L01%2B%20PA%2BLNA%202.4GHz-blue)](#hardware-architecture--pinouts)
[![Companion App](https://img.shields.io/badge/PC%20Game%20Bridge-Universal--RC--PC--Gamepad--Bridge-f72585)](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)

A DIY, long-range **2.4 GHz 6/7-channel Universal RC Transmitter & Receiver** system built on **Arduino Uno R3 (Transmitter)** and **Arduino Nano (Receiver)** using **nRF24L01+ PA+LNA** transceivers, a **TM1637 4-digit 7-segment display**, dual **HW-504** analog joysticks, tactile navigation buttons, auxiliary switches, buzzer feedback, and persistent EEPROM configuration.

> **Companion Repository (PC Key-Mapping & Gaming Software):**
> Want to use this RC transmitter/receiver to play PC games (e.g., *Need for Speed* / car racing, FPS, or flight sims) via keyboard & mouse emulation?
> Visit the synchronized companion repository: **[Universal-RC-PC-Gamepad-Bridge](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)**.

---

## Download Firmware Packages (Releases)

Every firmware milestone—including compiled `.hex` binaries (Uno TX & Nano RX), `.ino` source bundles, and special variants—is published on the **[Releases](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/releases)** page:

| Version | Status | Highlights |
| :--- | :--- | :--- |
| **`v7.0.0`** *(Recommended)* | Production Release | V6–V7 upgrades: crisp 85 ms buzzer cues, 4-submenu `rAd1` config (`LUC0`, `rAn9`, `5PE0`, `Pour`), TX→RX EEPROM config sync, 50 Hz remote serial toggle (`D5` x 6) |
| **`v7.0.0-uat.1`** | Pre-release (UAT) | UAT verification build prior to `v7.0.0` production release |
| **`v5.1.0-morse`** | Pre-release (Variant) | Special V5 edition on [`variant/morse-test`](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/tree/variant/morse-test) adding Serial Morse transmission (`A1:`/`A2:`) on `CH5`/`CH6` |
| **`v5.0.0`** | Release | Remote Receiver Serial toggle (`D5` x 6) & dual-switch `CH7` (`SW1 && SW2`) |
| **`v4.0.0`** | Release | V2–V4 upgrades: state engine, LQI signal meter, throttle lockout, Auto-ESC (`E5CC`), Factory Reset (`FAct`) |
| **`v1.0.0`** | Release | First Universal Architecture release (`TM1637` UI + `Servo.h` 50 Hz PWM RX) |
| **`v0.14.0`** | Legacy Baseline | Early prototype evolution (`transmitter_1..14` & `receiver_1..5` preserved in Git history) |

---

## Companion Ecosystem (2 Synchronized Repositories)

| Repository | Purpose | Tech Stack | Release Packages |
| :--- | :--- | :--- | :--- |
| **[Universal-RC-Transmitter-Receiver](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver)** *(This Repo)* | 2.4 GHz wireless RC transmitter & receiver firmware, PWM/Aux outputs, LED menu UI, RF sync, & telemetry | Arduino C++ (`ATmega328P`), `RF24`, `TM1637`, `Servo`, `EEPROM` | Pre-compiled `.hex` (Uno/Nano) + `.zip` sketches |
| **[Universal-RC-PC-Gamepad-Bridge](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)** | Windows bridge converting Receiver USB serial telemetry into customizable Keyboard & Mouse inputs for PC games | Python 3, **Tkinter (`ttk`)**, `PySerial`, `PyDirectInput`, Win32 `ctypes` | Standalone Windows `.exe` + Portable `.zip` |

### End-to-End Architecture

```text
[ Mode 2 TX: Arduino Uno R3 ] ──(2.4 GHz nRF24L01+ Auto-Ack)──▶ [ RX: Arduino Nano ]
   • 4x Analog Axes (T, Y, P, R)                                    ├──▶ 4x 50Hz PWM (D6, D9, D5, D3) -> ESCs / Servos / FC
   • 2x Aux Switches (SW1, SW2)                                     ├──▶ 3x Digital Outputs (CH5=D2, CH6=D4, CH7=D7)
   • TM1637 Display + Buzzer + D4/D5                                └──▶ USB Serial @ 115200 baud (Toggled via TX: D5 x 6 clicks)
                                                                              │
                                                                              ▼
                                                 [ Universal-RC-PC-Gamepad-Bridge (PC) ]
                                                    • Maps 10 sub-channels -> WASD / Mouse / Any Key (e.g., NFS Racing)
```

---

## Hardware Showcase

| Transmitter (Mode 2, Arduino Uno R3 + nRF24L01+ PA+LNA) | Transmitter Powered (`----` Search / Live Display) |
| :---: | :---: |
| ![Transmitter Front](docs/images/transmitter_front.jpg) | ![Transmitter Powered](docs/images/transmitter_powered.jpg) |

| Transmitter Panel Markings & Pin Layout | Receiver (Arduino Nano + nRF24L01+ PA+LNA) |
| :---: | :---: |
| ![Transmitter Labeled](docs/images/transmitter_labeled.jpg) | ![Receiver Hardware](docs/images/receiver_hardware.jpg) |

---

## Production Firmware Highlights (`V7`)

- **4-Submenu Radio Configuration (`rAd1`)**:
  - `LUC0`: Real-time **Signal Quality (LQI)** (`0–99%`) with dynamic antenna bars (`||` strong, `|` weak).
  - `rAn9`: Range presets `rn_1` (`2M / PA_MIN`), `rn_2` (`1M / PA_LOW`), `rn_3` (`250K / PA_HIGH`), `rn_4` (`250K / PA_MAX` default), plus `rn_C` custom fallback.
  - `5PE0` / `Pour`: Independent RF Data Rate (`5P_1..5P_3`) & Power (`PA_1..PA_4`).
- **Bidirectional Remote Radio Sync & EEPROM Handshake**: Changing Range, Speed, or Power transmits `configSeq` to the Receiver at the active speed, saves to both EEPROMs, and switches both radios in lockstep.
- **Remote Receiver Serial Telemetry Toggle (`D5` x 6 Clicks)**: Streams `[RCV]` lines at `115200` baud (`20 ms` / ~50 Hz) when toggled ON—ready for **[Universal-RC-PC-Gamepad-Bridge](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)**.
- **Channel Tuning & Safety**: Per-axis exponential curves (`CUrU` `1–7`) & deadzones (`dEAd` `0–99`), menu throttle lockout (`1000 µs`), `1000 ms` receiver failsafe, Auto-ESC calibration (`E5CC`), Factory Reset (`FAct`), and 13 buzzer melodies.

---

## Hardware Architecture & Pinouts

### Transmitter (Arduino Uno R3 / ATmega328P)

| Component | Signal / Function | Arduino Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Left Joystick (J1)** | Throttle (Vertical) | `A3` | Self-centering analog pot |
| **Left Joystick (J1)** | Yaw / Rudder (Horizontal) | `A2` | Software inverted (`1023 - read`) |
| **Right Joystick (J2)** | Pitch / Elevator (Vertical) | `A1` | Software inverted (`1023 - read`) |
| **Right Joystick (J2)** | Roll / Aileron (Horizontal) | `A0` | Self-centering analog pot |
| **Aux Switch 1 / 2** | `SW1` (`CH5`) / `SW2` (`CH6`) | `D2` / `D3` | `INPUT_PULLUP` (Active `LOW`) |
| **Buttons** | `D4` (Menu/Select) / `D5` (Home/Special) | `D4` / `D5` | `INPUT_PULLUP` (Active `LOW`) |
| **TM1637 Display** | `CLK` / `DIO` | `D6` / `D7` | 4-Digit 7-Segment LED |
| **Buzzer** | Audio Feedback | `D8` | `tone()` / `noTone()` |
| **nRF24L01+ PA+LNA** | `CE` / `CSN` / `MOSI` / `MISO` / `SCK` | `D9` / `D10` / `D11` / `D12` / `D13` | Add `10–100 µF` cap across `3.3V`–`GND` |

### Receiver (Arduino Nano / ATmega328P)

| Component | Signal / Function | Arduino Pin | Notes |
| :--- | :--- | :--- | :--- |
| **nRF24L01+ PA+LNA** | `CE` / `CSN` / `MOSI` / `MISO` / `SCK` | `D8` / `D10` / `D11` / `D12` / `D13` | Regulated `3.3V` (AMS1117) + decoupling cap |
| **ESC / Servo PWM** | Throttle / Yaw / Pitch / Roll | `D6` / `D9` / `D5` / `D3` | `Servo.h` 50 Hz (`1000–2000 µs`) |
| **Aux Outputs** | `CH5` (`SW1`) / `CH6` (`SW2`) / `CH7` (`SW1 && SW2`) | `D2` / `D4` / `D7` | Digital `HIGH` / `LOW` |

---

## Transmitter Controls (`D4` & `D5`)

| Button | Action | Behavior |
| :--- | :--- | :--- |
| **D4** | `1 Click` / `2 Clicks` / `3 Clicks` | Enter or toggle edit / Next or decrement / Previous or increment |
| **D4** | `Hold (650 ms+)` | Cancel edit (reload EEPROM) / Back one menu level |
| **D5** | `1 Click` | Return to Home screen (or switch channel inside `CUrU` / `dEAd`) |
| **D5** | `2 Clicks` / `3 Clicks` | Decrease / Increase TM1637 brightness (`0–7`, saved to EEPROM) |
| **D5** | `5 Clicks` | Toggle **Transmitter** USB serial telemetry (`115200` baud) |
| **D5** | `6 Clicks` | Remotely toggle **Receiver** USB serial telemetry (`rxSerialActive`) |

---

## Radio Packet & USB Serial Telemetry Contract

Both repositories communicate around the `15-byte` packed `RadioPacket` (`PIPE = "00001"`, Auto-Ack enabled) and the Receiver's `115200` baud USB Serial stream:

```text
[RCV] T:1500 | Y:1500 | P:1500 | R:1500 | CH5:0 | CH6:0 | CH7:0
```

Consumed directly by **[Universal-RC-PC-Gamepad-Bridge](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)**.

---

## Flashing Guide & Documentation

1. Download the latest **`Universal-RC-Firmware-v7.0.0.zip`** from **[Releases](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver/releases)** (includes `.ino` sources + pre-compiled `.hex` binaries for Uno & Nano), OR clone `main` and open [`transmitter/transmitter.ino`](transmitter/transmitter.ino) and [`receiver/receiver.ino`](receiver/receiver.ino) in Arduino IDE with **RF24** (TMRh20) and **TM1637** (Avishay Orpaz) installed.
2. Original detailed Bengali manuals are preserved in `docs/`:
   - [`docs/Transmitter_User_Manual_BN.md`](docs/Transmitter_User_Manual_BN.md)
   - [`docs/Transmitter_Code_Evolution_Summary_BN.md`](docs/Transmitter_Code_Evolution_Summary_BN.md)
   - [`docs/Receiver_Documentation_BN.md`](docs/Receiver_Documentation_BN.md)
3. See [`CONTRIBUTING.md`](CONTRIBUTING.md) for the GitFlow PR -> UAT Pre-release -> Release workflow.
