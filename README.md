# BasketBot — Autonomous Basketball Robot

Senior design project (ELE 495) at TOBB University of Economics and Technology. BasketBot is an autonomous four-wheel robot that navigates a colored field, aligns itself in front of scoring zones using onboard sensors, and fires ping-pong balls into targets with a catapult mechanism.

## Final Product

![BasketBot](assets/robot-final.jpeg)

## Demo Video

[Watch the demo video](https://youtube.com/shorts/IvoNGjj8jA4?si=2sUGrFHcM0ds3GrV)

## How It Works

- **Controller:** ESP32-S3, running the control loop on one core and a WiFi/WebSocket manual-control interface on the other
- **Navigation:** Two TCS3200 color sensors (front + side) detect colored field zones; a gyroscope (MPU6050) provides heading correction for straight driving and 90° turns
- **Drive:** Differential drive via L298N motor drivers
- **Shooting:** A servo-actuated catapult fires at each scoring zone on a timed sequence
- **Modes:** Manual driving through a web interface, or fully autonomous run through a fixed state machine

![Field test](assets/field-test.jpeg)

## Scoring System (Independent Hoop Unit)

The basketball hoop is a separate, independent unit from the robot itself — 3D-printed for a low-cost, custom-fit design.

- **Score detection:** 5 pairs of laser sensors mounted around the hoop opening provide high-accuracy shot counting
- **Communication:** The hoop unit communicates with the robot wirelessly using the **ESP-NOW** protocol

## Low-Cost & Eco-Friendly Design

BasketBot was intentionally built with a low budget and repurposed waste materials wherever possible:

- The **catapult scoop** is made from a reused plastic PET bottle
- The **catapult arm** is built from waste plastic material
- The overall design favors affordable, off-the-shelf electronics over custom-fabricated parts, keeping both cost and material waste low

## Repository Structure

```
code/
├── src/main.cpp        # Main firmware — control loop, web interface, state machine wiring
├── include/             # Motor, catapult, gyro, sensor, and state machine headers
├── platformio.ini       # PlatformIO project config (ESP32-S3, Arduino framework)
└── robotv1/              # Earlier prototype iteration, kept for reference
```

## Getting Started

1. Open the `code/` folder in [PlatformIO](https://platformio.org/)
2. Connect the ESP32-S3 board
3. Build and upload:
   ```
   pio run --target upload
   ```
4. Connect to the `BasketBot` WiFi access point to access the manual control web interface

## Team

TOBB ETÜ — Electrical and Electronics Engineering, ELE 495 Senior Design
