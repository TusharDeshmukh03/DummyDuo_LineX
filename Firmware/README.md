
# DummyDuo | Firmware

Firmware for a high-speed autonomous line follower robot developed for **LineX – IIT Hyderabad**.

## Technical Specifications

- **Microcontroller:** ESP32-WROOM-32
- **Framework:** Arduino
- **Language:** C++
- **Development Environment:** PlatformIO
- **Motor Driver:** TB6612FNG
- **Sensor Array:** 16-channel IR with 74HC4067 multiplexer
- **Control Algorithm:** PID

## Features

- Automatic sensor calibration
- Adaptive speed control
- Sharp and acute-angle turn handling
- Autonomous line-loss recovery
- Quadrature encoder feedback
- Active suction control
- Wi-Fi-based monitoring and parameter tuning

## File Structure

| File | Description |
|---|---|
| `src/main.cpp` | Hardware interfacing and system control |
| `nav.h` | Navigation and control algorithms |
| `webpage.h` | Web-based tuning interface |
| `platformio.ini` | Build configuration |

## Build & Upload

1. Install VS Code and PlatformIO.
2. Open the Firmware directory.
3. Connect the ESP32 controller.
4. Build and upload the firmware.
5. Calibrate the sensor array before operation.

## Navigation Logic

Sensor Acquisition → Line Detection → PID Correction → Adaptive Speed Control → Motor Actuation

---

**Designed and developed by Team DummyDuo.**
