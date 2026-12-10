# ParkFNB – IoT-Based Smart Parking Barrier System

## Overview

ParkFNB is an IoT-based automated parking barrier system developed using ESP32, MPU6050 and a BTS7960 motor driver.

The system enables remote opening and closing of a parking barrier through a local web interface and Firebase Realtime Database. It uses accelerometer-based position feedback, motor stall detection, automatic position correction and buzzer alerts to monitor and control barrier movement.

## Features

- Remote parking barrier control using ESP32.
- Firebase Realtime Database integration.
- Local web interface for opening, closing and stopping the barrier.
- MPU6050-based angular position monitoring.
- Automatic barrier positioning at 0° and 90°.
- PWM-based bidirectional DC motor control.
- Finite State Machine (FSM) based motor control.
- Accelerometer data filtering using a low-pass filter.
- Motor stall-based obstacle detection.
- Automatic movement retry after an obstacle alarm.
- Unauthorized barrier movement detection.
- Automatic correction of the locked barrier position.
- Motor timeout and sensor failure handling.
- Buzzer alerts and LED status indication.

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32 | Main microcontroller and wireless communication |
| MPU6050 | Angular position feedback |
| BTS7960 | Bidirectional DC motor driver |
| DC Motor | Mechanical barrier movement |
| Buzzer | Obstacle and security alerts |
| Green LED | Authorized open position indication |
| Red LED | Closed or unavailable position indication |
| Power Supply | Motor and controller power |
| Mechanical Barrier | Physical parking access control |

## Software and Technologies

- Arduino IDE
- Embedded C/C++
- ESP32
- Firebase Realtime Database
- HTML and CSS
- HTTP REST API
- JSON
- I2C Communication
- Pulse Width Modulation (PWM)
- Finite State Machine (FSM)
- Feedback-based position control
- IoT and wireless communication

## System Architecture

```text
     Remote Application / Website
                  |
                  v
      Firebase Realtime Database
                  |
               Wi-Fi
                  |
                  v
                ESP32 <---- Local Web Interface
                  |
       +----------+----------+
       |          |          |
       v          v          v
    MPU6050    BTS7960    Buzzer & LEDs
   (Feedback)    |
                 v
              DC Motor
                 |
                 v
          Parking Barrier
```

## Pin Configuration

| Component | ESP32 GPIO |
|---|---|
| MPU6050 SDA | GPIO 21 |
| MPU6050 SCL | GPIO 22 |
| BTS7960 RPWM | GPIO 18 |
| BTS7960 LPWM | GPIO 19 |
| BTS7960 R_EN | GPIO 25 |
| BTS7960 L_EN | GPIO 26 |
| Buzzer | GPIO 27 |
| Red LED | GPIO 32 |
| Green LED | GPIO 33 |

## Working Principle

1. The ESP32 initializes the MPU6050, motor driver, buzzer and status LEDs.
2. The MPU6050 measures acceleration along the X and Z axes.
3. Sensor readings are filtered and used to calculate the current barrier position.
4. The ESP32 connects to Wi-Fi and initializes the local web server and Firebase communication.
5. During startup, the system automatically moves the barrier toward the locked 90° position if required.
6. Users can send OPEN or CLOSE commands through Firebase or the local web interface.
7. The ESP32 determines the required motor direction based on the current barrier position.
8. The motor stops when the target position is reached.
9. Motor movement is monitored for potential stalls and unauthorized displacement.
10. Barrier position and buzzer status are periodically updated in Firebase while the motor is stopped.

## Barrier Operating Positions

| Physical Position | Condition |
|---|---|
| 0° | Barrier open |
| 90° | Barrier closed and locked |
| Between 0° and 90° | Intermediate position |
| Above 90° | Reverse position correction required |

## Position Calculation

The barrier position is calculated using the X-axis and Z-axis accelerometer readings from the MPU6050.

```cpp
positionAngle = atan2(filteredAx, filteredAz) * 180.0f / PI;
```

A low-pass filter is implemented to reduce fluctuations in the accelerometer readings.

```cpp
filteredAx = (filteredAx * 0.70f) + (ax * 0.30f);
filteredAz = (filteredAz * 0.70f) + (az * 0.30f);
```

The reference angles are calibrated according to measurements obtained from the physical barrier mechanism.

| Physical Barrier Angle | Approximate Sensor Angle |
|---|---|
| 0° | -72.7° |
| 45° | -31° |
| 90° | +6.4° |
| 120° | +50° |
| 180° | +90° |

These calibration values depend on the mounting orientation of the MPU6050.

## Motor State Machine

The motor is controlled using four defined states:

```cpp
enum MotorState
{
    STOPPED,
    MOVING_TO_ZERO,
    MOVING_TO_NINETY,
    MOVING_DOWN_FROM_OVER_NINETY
};
```

The state machine manages motor direction, target position detection, movement monitoring and recovery operations.

## Obstacle Detection

The system detects potential obstacles by monitoring changes in the barrier angle while the motor is operating.

If insufficient angular movement is detected over consecutive checks:

- The motor is stopped.
- The motor driver is disabled.
- The buzzer is activated.
- The system retries the original movement after the alarm cycle.

| Parameter | Value |
|---|---|
| Stall check interval | 100 ms |
| Minimum angular movement | 0.20° |
| Consecutive stall checks | 3 |
| Buzzer duration | 5 seconds |
| Obstacle retry delay | 100 ms |
| Motor timeout per attempt | 15 seconds |

Obstacle detection is based on motor movement feedback rather than a dedicated proximity sensor.

## Security and Position Correction

When the barrier is locked at 90°, the ESP32 continuously monitors its position.

If the barrier is moved outside the calibrated tolerance range, the system activates the buzzer and attempts to restore the barrier to its locked position.

The motor direction is selected according to whether the barrier has moved above or below the target position.

A tolerance of approximately ±4° around the calibrated locked position is used to avoid triggering alarms due to minor fluctuations.

## Local Web Interface

The ESP32 hosts a local web server that allows users to control and monitor the barrier through a browser.

The interface provides:

- Current barrier status.
- Calculated position angle.
- Filtered X and Z accelerometer readings.
- OPEN button.
- CLOSE button.
- STOP button.

### Web Server Endpoints

| Endpoint | Function |
|---|---|
| `/` | Displays the control interface |
| `/zero` | Opens the barrier to 0° |
| `/ninety` | Closes the barrier to 90° |
| `/stop` | Stops the motor and cancels automatic recovery |

## Firebase Integration

Firebase Realtime Database is used for remote command execution and barrier status monitoring.

The ESP32 communicates with Firebase using HTTP REST API requests and JSON data.

### Database Structure

```text
barriers/
└── BARRIER_001/
    ├── device/
    │   ├── deviceId
    │   ├── status
    │   ├── wifiConnected
    │   └── uptimeMs
    ├── liveData/
    │   ├── barrierPosition
    │   ├── positionAngle
    │   └── buzzerActive
    └── command/
        └── action
```

### Supported Firebase Commands

| Command | Action |
|---|---|
| OPEN | Move barrier to 0° |
| CLOSE | Move barrier to 90° |

### Communication Intervals

| Operation | Interval |
|---|---|
| Firebase command polling | 2 seconds |
| Firebase live data update | 5 seconds |
| Serial status update | 300 ms |

Firebase command polling is performed when the motor is idle and no obstacle recovery or buzzer sequence is active. Periodic live data updates are performed while the motor is stopped.

## Required Libraries

```cpp
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
```

ArduinoJson can be installed through the Arduino IDE Library Manager. The remaining headers are provided by the ESP32 Arduino environment and standard libraries.

## Installation and Setup

1. Install Arduino IDE.
2. Install the ESP32 board package compatible with the `ledcAttach()` PWM API.
3. Install the ArduinoJson library.
4. Clone or download this repository.
5. Open `ParkBnB_Barrier_Controller.ino`.
6. Connect the hardware according to the pin configuration.
7. Configure your Wi-Fi credentials.
8. Configure the Firebase Realtime Database URL and barrier ID.
9. Calibrate the MPU6050 according to the physical barrier orientation.
10. Select the appropriate ESP32 board and COM port.
11. Upload the firmware.
12. Open the Serial Monitor at 115200 baud.
13. Access the ESP32 IP address through a browser connected to the same network.

### Wi-Fi and Firebase Configuration

```cpp
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

#define DATABASE_URL "YOUR_FIREBASE_DATABASE_URL"
#define BARRIER_ID "BARRIER_001"
```

Do not commit actual Wi-Fi credentials or other private configuration details to a public repository.

## Repository Structure

```text
ParkFNB/
├── ParkBnB_Barrier_Controller/
│   └── ParkBnB_Barrier_Controller.ino
└── README.md
```

## Applications

- Smart parking management systems.
- Automated parking space barriers.
- Residential parking access control.
- IoT-based access control prototypes.
- Remote electromechanical control systems.

## Learning Outcomes

- ESP32 firmware development using Embedded C/C++.
- Sensor interfacing using I2C communication.
- PWM-based DC motor control using BTS7960.
- Finite State Machine implementation.
- Accelerometer-based position feedback.
- Digital signal filtering.
- Motor stall detection and fault handling.
- Embedded web server development.
- Firebase cloud database integration.
- HTTP REST API and JSON communication.
- Hardware and software integration.

## Future Improvements

- Dedicated obstacle detection sensors.
- Motor current sensing.
- Physical limit switches.
- Hardware emergency stop mechanism.
- Firebase authentication and secure access control.
- TLS certificate verification.
- Limited automatic retry attempts.
- Non-blocking network communication.
- Power failure recovery.
- Multi-barrier management.

## Limitations and Safety

This project is an embedded systems prototype and is not a certified commercial parking barrier controller.

The current firmware uses movement-based stall detection, automatic motor retries and disabled TLS certificate verification. Dedicated safety sensors, hardware protection, authenticated communication and additional testing are required before real-world deployment.

## Author

Shubham Shah
