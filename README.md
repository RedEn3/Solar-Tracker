# Solar Tracker

A two-controller solar tracking system that uses a magnetometer and an accelerometer to determine orientation, then automatically adjusts the panel's azimuth using a serial bus servo.

## How it works

The system is split into two independent tasks:

### 1. ESP32-CAM — sensor unit

The ESP32-CAM reads:
- **QMC5883P** magnetometer — magnetic field measurements used to calculate heading.
- **ADXL345** accelerometer — acceleration measurements used to calculate pitch and roll.

The program applies magnetometer calibration offsets, converts sensor axes to a common FRD coordinate frame, and calculates pitch and roll. It then compensates the magnetic field for tilt before calculating the heading.

Sensor data is sent every 50 ms over UART at **115200 baud** in the following frame format:

`<heading,pitch,roll>`

Angles are sent in degrees.

### 2. Waveshare Servo Driver — tracking and control unit

The Waveshare ESP32 receives and parses the UART frames. It checks whether the measured tilt is within the accepted range (less than 65° for both pitch and roll), then calculates the shortest angular error between the current heading and the target heading.

The control logic:
- Uses **270° (west)** as the target heading.
- Applies an exponential moving average (EMA, α = 0.15) to smooth the heading error.
- Uses a **1.5° deadband** to avoid unnecessary servo movements.
- Converts the correction angle into servo position steps and limits movement to the configured 270° range.
- Drives the PAN servo (ID 1) using the ST servo interface.

## Communication

The controllers communicate through a one-way UART connection:

- ESP32-CAM TX: **GPIO 13**
- Waveshare UART2 RX: **GPIO 16**
- Baud rate: **115200**
- Frame: `<heading,pitch,roll>`

The Waveshare board uses a separate UART connection for the servo bus.

## Startup

1. Power on the ESP32-CAM sensor unit.
2. Power on the Waveshare Servo Driver.
3. Once valid sensor frames are received, the servo controller starts correcting the panel's azimuth toward the target heading.

In short: **the ESP32-CAM measures orientation, while the Waveshare board processes the measurements and moves the servo to track the selected direction.**
