
<h1 align="center">Aquarium Monitoring and Control System</h1>

<p align="center">
  Embedded Systems, Automatic Control and PCB Development
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ESP32-Embedded-E7352C?style=flat-square">
  <img src="https://img.shields.io/badge/ESP--IDF-Firmware-007ACC?style=flat-square">
  <img src="https://img.shields.io/badge/C-Programming-00599C?style=flat-square">
  <img src="https://img.shields.io/badge/Altium_Designer-PCB-A5915F?style=flat-square">
  <img src="https://img.shields.io/badge/HCMUT-Academic_Project-0055A4?style=flat-square">
</p>

## Overview

An ESP32-based aquarium monitoring and control system featuring water temperature sensing, LCD visualization, and relay-based actuator control.

The project combines embedded firmware development, automatic and manual control, circuit design, PCB fabrication, and hardware assembly.

## Key Features

- Water temperature monitoring using DS18B20
- Real-time LCD visualization
- Automatic and manual operating modes
- Push-button user interface
- Relay-based actuator control
- LED status indication
- ESP-IDF firmware development
- Custom PCB design and assembly

## System Architecture

![System Architecture](assets/images/system-architecture.jpg)

## Hardware Design

### Schematic

![Schematic](assets/images/schematic.jpg)

### PCB Layout

![PCB Layout](assets/images/pcb-layout.jpg)

### PCB Assembly

<p align="center">
  <img src="assets/images/pcb-assembly.jpg" width="450">
</p>

The custom PCB integrates an ESP32 mounting interface, push buttons, status LEDs, a relay switching circuit, and peripheral connectors.

## Implementation Results

<p align="center">
  <img src="assets/images/result.jpg" width="650">
</p>

## Hardware Components

| Component | Purpose |
| :--- | :--- |
| ESP32 | Embedded processing and control |
| DS18B20 | Water temperature measurement |
| LCD | Local information display |
| Relay | Actuator switching |
| Push Buttons | User input and mode selection |
| LEDs | System status indication |
| Custom PCB | Hardware integration |

## Operating Modes

| Mode | Description |
| :--- | :--- |
| AUTO | Automatic control based on system conditions |
| MANUAL | Manual actuator control |

## User Interface

| Button | Function |
| :--- | :--- |
| MODE | Mode selection |
| AUTO/MAN | Automatic and manual mode selection |
| MENU | Menu navigation |
| UP | Upward adjustment |
| DOWN | Downward adjustment |

## Tools

| Technology | Purpose |
| :--- | :--- |
| ESP-IDF | Embedded firmware development |
| C | Embedded programming |
| Altium Designer | Schematic and PCB design |
| CMake | Build configuration |
| Draw.io | System architecture |

## Project Files

- `firmware/` — ESP32 firmware and configuration
- `hardware/` — Altium schematic and PCB design
- `docs/` — Technical report and system diagram
- `assets/images/` — Hardware design and implementation results

---

<p align="center">
  Nguyen Minh Thanh
</p>
