# ESP32 Smart Rover & 4-DOF Robotic Arm Controller

An integrated, smartphone-controlled robotics platform running on an **ESP32**, combining a **differential-drive rover car** with a **4-DOF robotic arm**. Control is managed via an on-chip, standalone Wi-Fi SoftAP web dashboard with no external apps or internet access required.

---

## System Overview

- **Microcontroller**: ESP32 Dev Module (Dual-core 240MHz)
- **Motor Driver**: L298N Dual H-Bridge Driver for high-current DC motors
- **Servo Driver**: PCA9685 16-Channel 12-bit I2C PWM Controller (Address: 0x40)
- **Communication**: Standalone Wi-Fi Access Point (Robotic_Arm_ESP32) serving an asynchronous, mobile-optimized HTML5 web dashboard.

---
<img width="987" height="1536" alt="WhatsApp Image 2026-12-21 at 00 21 40 (2)" src="https://github.com/user-attachments/assets/7ed28ca8-09a7-4255-9e7d-0aa9e87f7bc0" />
<img width="1600" height="1200" alt="WhatsApp Image 2026-12-21 at 00 21 40 (1)" src="https://github.com/user-attachments/assets/ee8b7f5e-f605-4912-9d5a-5330170cbd59" />
<img width="1600" height="1200" alt="WhatsApp Image 2026-12-21 at 00 21 40" src="https://github.com/user-attachments/assets/acaa008f-12f7-4c6c-9bf9-d986b8222262" />


## Key Features

### Rover Car Control
- **2D Touch Joystick**: Smooth directional control with deadband filtering and real-time heading readout.
- **Directional D-Pad**: Instant 1-touch directional commands (Forward, Reverse, Left, Right, Stop).
- **Differential Steering**: Proportional wheel-speed mixing for smooth turning arcs and fast pivot turns.
- **100% Unrestricted Power**: Full 8-bit dynamic range (0–255 PWM).
- **Safety Watchdog**: Auto-stop brake triggered if command ping ceases for longer than 600ms.
- **Direction Calibration**: On-the-fly UI toggles for Left/Right motor inversion and steering swapping without reflashing.

### 4-DOF Robotic Arm Control
- **Shoulder (CH 10)**: Exponential low-pass anti-jerk filter (0.82 / 0.18) with 5° step buttons and fine nudge slider.
- **Base Turntable (CH 11)**: Shoulder-style anti-jerk smoothing, 5° step buttons, and fine nudge slider.
- **Elbow (CH 12)**: Direct 5° step buttons.
- **Gripper Claw (CH 13)**: Position slider supporting 0° to 160° travel.
- **Zero-Shock Boot**: Servos start in a detached standby state until first command, preventing sudden jerks.
- **Emergency Stop**: Dedicated master E-STOP immediately de-energizes all servos and brakes the drive motors.

---

## Pinout and Wiring

### ESP32 to L298N Motor Driver
| L298N Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| **ENA** | GPIO 25 | Left Motors Speed (PWM via LEDC Ch 0) |
| **IN1** | GPIO 26 | Left Motors Direction |
| **IN2** | GPIO 27 | Left Motors Direction |
| **IN3** | GPIO 14 | Right Motors Direction |
| **IN4** | GPIO 32 | Right Motors Direction |
| **ENB** | GPIO 33 | Right Motors Speed (PWM via LEDC Ch 1) |
| **GND** | GND | Common System Ground |

> **Note**: Remove the jumper caps on ENA and ENB to allow hardware PWM speed control.

### ESP32 to PCA9685 PWM Driver
| PCA9685 Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| **SDA** | GPIO 21 | I2C Data |
| **SCL** | GPIO 22 | I2C Clock |
| **VCC** | 3.3V | Logic Power |
| **GND** | GND | Common System Ground |
| **V+** | External 5V/6V | Servo Power Rail (from buck converter) |

### PCA9685 Servo Channel Mapping
- **Channel 10**: Shoulder (MG996R)
- **Channel 11**: Base Turntable (MG996R)
- **Channel 12**: Elbow (MG996R)
- **Channel 13**: Gripper Claw (SG90)

---

## Getting Started

### Prerequisites
- [PlatformIO Core](https://platformio.org/) or PlatformIO IDE for VS Code

### Building & Flashing
1. Clone the repository:
   ```bash
   git clone https://github.com/Ankur1212s/ESP32-Rover-Robotic-Arm.git
   cd ESP32-Rover-Robotic-Arm
   ```
2. Build the firmware:
   ```bash
   pio run
   ```
3. Connect your ESP32 via USB and upload:
   ```bash
   pio run -t upload
   ```

### Connecting to the Web Dashboard
1. Power on the robot.
2. On your smartphone, connect to Wi-Fi network:
   - **SSID**: Robotic_Arm_ESP32
   - **Password**: 12345678
3. Open any web browser and navigate to:
   ```text
   http://192.168.4.1
   ```
