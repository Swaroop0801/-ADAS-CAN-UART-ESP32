# ADAS – Advanced Driver Assistance System

An ESP32-based Advanced Driver Assistance System (ADAS) simulation integrating CAN communication, UART communication, and FreeRTOS for real-time automotive applications.

## Project Overview

This project demonstrates an embedded automotive system using ESP32. It integrates sensor-based monitoring, collision detection, brake control, and communication between system modules.

## Technologies Used

- ESP32
- Embedded C/C++
- FreeRTOS
- CAN Communication
- UART Communication
- Wokwi Simulator

## Key Features

- Distance monitoring using ultrasonic sensing.
- Collision detection with multiple safety states.
- Automatic brake control using servo motor.
- CAN communication for automotive data exchange.
- UART communication for serial data transmission.
- FreeRTOS-based multitasking.

## Project Structure

```text
ADAS-CAN-UART-ESP32/
├── sketch.ino
├── comms.h
├── config.h
├── modules.h
├── diagram.json
├── libraries.txt
├── wokwi-project.txt
└── README.md
```

## Hardware Components

- ESP32 development board
- Ultrasonic sensor
- Servo motor
- LEDs
- Resistors

## Software and Tools

- Wokwi Simulator
- Embedded C/C++
- FreeRTOS

## Simulation

The project is developed and tested using the Wokwi online simulator.

## Circuit Diagram

The following image shows the ADAS hardware
connections simulated using Wokwi.

![ADAS Circuit Diagram](adas-circuit.png)

## Future Improvements

- Integrate additional automotive sensors.
- Implement more ADAS safety features.
- Improve CAN-based communication.
- Add vehicle speed monitoring.
- Extend the system towards real-time automotive applications.

## Author

Swaroop K

Electronics and Communication Engineering

GitHub: [Swaroop0801](https://github.com/Swaroop0801)
