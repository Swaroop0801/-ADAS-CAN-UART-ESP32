# 🚗 ADAS – Advanced Driver Assistance System

### ESP32 | Embedded C++ | FreeRTOS | CAN | UART | Wokwi

An ESP32-based Advanced Driver Assistance System (ADAS) simulation designed to demonstrate real-time obstacle detection, collision monitoring, automatic braking, automotive communication protocols, and fault management using FreeRTOS.

---

## 📌 1. Project Overview

This project implements a real-time ADAS prototype using the ESP32 microcontroller.

The system continuously monitors obstacle distance using an ultrasonic sensor, processes sensor readings using a moving average filter, identifies collision conditions, and activates braking and alert mechanisms based on the detected state.

The application uses FreeRTOS multitasking to execute sensor acquisition, collision detection, display management, system monitoring, UART communication, and CAN communication independently.

It also incorporates diagnostic functionality, watchdog monitoring, and fault management to improve system reliability.

## 🎯 2. Project Objectives

- Implement real-time obstacle detection.
- Develop a multi-state collision detection algorithm.
- Implement automatic braking using a servo motor.
- Integrate CAN and UART communication.
- Implement multitasking using FreeRTOS.
- Monitor CPU utilization, heap memory, and task stack usage.
- Implement fault detection and system health monitoring.
- Develop an automotive diagnostic communication mechanism.

---

## ⚙️ 3. Technologies Used

| Category | Technology |
|---|---|
| Microcontroller | ESP32 DevKit |
| Programming Language | Embedded C/C++ |
| RTOS | FreeRTOS |
| Automotive Protocol | CAN (TWAI) |
| Serial Communication | UART2 |
| Sensor | HC-SR04 Ultrasonic |
| Display | SSD1306 OLED |
| Actuator | Servo Motor |
| Alert System | LEDs and Buzzer |
| Simulation | Wokwi |
| Development | Arduino Framework |

---

## 🔌 4. Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit | Main controller |
| HC-SR04 | Obstacle distance measurement |
| Servo Motor | Automatic braking simulation |
| OLED Display | System status monitoring |
| Red LED | Danger and critical indication |
| Green LED | Safe and warning indication |
| Buzzer | Audio warning and alert |

---

## 📷 5. Circuit Diagram

The complete circuit is designed and simulated using Wokwi.

![ADAS Circuit Diagram](adas-circuit.png)

### System Architecture

![ADAS System Architecture](ADAS_System_Architecture.png)

---

## 🧠 6. System Working Principle

The ADAS system operates through the following stages:

1. The HC-SR04 ultrasonic sensor measures obstacle distance.
2. Raw sensor readings are collected periodically.
3. A five-sample moving average filter reduces measurement fluctuations.
4. The collision detection algorithm evaluates the filtered distance.
5. The system determines the current collision state.
6. The brake controller activates the servo motor when critical conditions occur.
7. LEDs and the buzzer provide visual and audio alerts.
8. The OLED displays distance, collision state, and system mode.
9. UART transmits telemetry information.
10. CAN generates automotive status and diagnostic messages.
11. FreeRTOS manages concurrent tasks.
12. The health monitoring system detects unresponsive tasks.
13. The system monitor tracks CPU, memory, and stack utilization.

---

## 🚨 7. Collision Detection System

The collision detection algorithm uses five states.

| State | Distance Condition | System Response |
|---|---|---|
| SAFE | Above 100 cm | Green LED |
| WARNING | Above 50 cm and up to 100 cm | Green LED + Buzzer |
| DANGER | Above 20 cm and up to 50 cm | Red LED + Buzzer |
| CRITICAL | 20 cm or below | Automatic braking + Red LED + Buzzer |
| SENSOR_FAULT | Invalid sensor reading | Fail-safe braking + Alert |

The collision detector implements hysteresis to prevent unnecessary state switching when the measured distance fluctuates near threshold values.

An additional emergency override checks raw sensor readings. A valid raw measurement of 20 cm or less immediately triggers the CRITICAL state.

### Automatic Brake Control

The servo motor is controlled according to the collision state.

| Condition | Servo Position |
|---|---|
| Normal operation | 0° |
| Critical collision | 90° |
| Sensor fault | 90° |

---

## 🔄 8. FreeRTOS Task Architecture

The application uses seven FreeRTOS tasks to implement concurrent system operations.

| Task | Priority | Responsibility |
|---|---:|---|
| Sensor Task | 2 | Sensor acquisition and filtering |
| Control Task | 3 | Collision detection and brake control |
| Display Task | 1 | OLED dashboard updates |
| Health Monitor Task | 1 | Task heartbeat monitoring |
| System Monitor Task | 1 | CPU, heap, and stack monitoring |
| UART Task | 1 | UART telemetry and command processing |
| CAN Task | 2 | CAN communication and diagnostics |

### Task Scheduling

| Task | Execution Interval |
|---|---|
| Sensor Task | 100 ms |
| Control Task | Queue-driven |
| Display Task | Queue-driven, 250 ms receive timeout |
| Health Monitor | 500 ms monitoring interval after startup delay |
| System Monitor | 1000 ms |
| UART Task | 20 ms |
| CAN Task | 10 ms |

### Inter-Task Communication

FreeRTOS queues are used for communication between tasks.

**Sensor Queue**
- Transfers sensor readings from Sensor Task to Control Task.
- Uses `xQueueOverwrite()` to maintain the latest sensor measurement.

**Display Queue**
- Transfers display information from Control Task to Display Task.
- Uses `xQueueOverwrite()` for updating the dashboard.

**Mutex**
- Protects shared serial logging operations.

---

## 🚘 9. CAN Communication (TWAI)

The project implements CAN communication using the ESP32 TWAI interface.

### CAN Configuration

| Parameter | Configuration |
|---|---|
| Interface | ESP32 TWAI |
| CAN TX | GPIO 27 |
| CAN RX | GPIO 14 |
| Frame Length | 8 bytes |
| CAN Mode | Virtual CAN bus in Wokwi |

### CAN Message Identifiers

| CAN ID | Message | Description |
|---|---|---|
| 0x100 | Collision Frame | Distance, collision state, and system mode |
| 0x101 | Fault Frame | Active faults, stored faults, and severity |
| 0x102 | Health Frame | CPU and memory information |
| 0x7DF | Diagnostic Request | Functional diagnostic request |
| 0x7E8 | Diagnostic Response | Diagnostic response |

### CAN Transmission Period

| Message | Interval |
|---|---|
| Collision Frame | 100 ms |
| Fault Frame | 500 ms |
| Health Frame | 500 ms |
| CAN Status Check | 1000 ms |

### CAN Frame Protection

The cyclic CAN frames use an XOR checksum.

- Bytes 0–6 contain message data.
- Byte 7 contains the XOR checksum of bytes 0–6.

### Automotive Diagnostics

The project implements OBD-II-style diagnostic services.

Supported functions include:

- Reading current system parameters.
- Reading stored diagnostic trouble codes.
- Clearing stored diagnostic trouble codes.
- Returning diagnostic responses.
- Handling unsupported diagnostic requests.

**Important:** The current Wokwi configuration uses `CAN_USE_HARDWARE = 0`. Therefore, CAN messages are handled through a virtual CAN logging implementation. Physical CAN communication requires enabling the TWAI driver and connecting an external CAN transceiver.

---

## 📡 10. UART Communication

UART2 is implemented for telemetry transmission and command reception.

### UART Configuration

| Parameter | Value |
|---|---|
| Interface | UART2 |
| Baud Rate | 115200 |
| Data Bits | 8 |
| Parity | None |
| Stop Bits | 1 |
| TX Pin | GPIO 17 |
| RX Pin | GPIO 16 |

### UART Telemetry Frame

The system transmits telemetry frames periodically.

Example format:

```text
$ADAS,SEQ,RAW,FILTERED,STATE,MODE,FAULTMASK,CPU,HEAP,UPTIME*CS
```

### Field Description

| Field | Description |
|---|---|
| ADAS | Frame identifier |
| SEQ | Sequence number |
| RAW | Raw sensor distance |
| FILTERED | Filtered distance |
| STATE | Collision state |
| MODE | System operating mode |
| FAULTMASK | Active fault bitmask |
| CPU | CPU utilization |
| HEAP | Available heap in KB |
| UPTIME | System uptime |
| CS | XOR checksum |

### UART Features

- Periodic telemetry transmission.
- UART command reception.
- Line-based message parsing.
- XOR checksum validation.
- Invalid frame detection.
- Receive overflow detection.
- Communication fault reporting.

Telemetry transmission interval: 200 ms.

---

## 🛡️ 11. Fault Management

The project implements a centralized fault management system.

### Fault Detection

The system monitors:

- Ultrasonic sensor failure.
- Sensor timeout.
- Sensor task failure.
- Control task failure.
- Display task failure.
- Low heap memory.
- High CPU utilization.
- Low task stack space.
- UART communication failure.
- CAN communication failure.
- Communication task failure.

### System Operating Modes

| Mode | Description |
|---|---|
| NORMAL | No active faults |
| DEGRADED | Warning-level fault detected |
| SAFE_STATE | Critical fault detected |

The fault manager maintains active faults, stored fault history, fault occurrence counters, and severity information.

---

## 📊 12. System Health Monitoring

The System Monitor Task periodically monitors:

- CPU utilization.
- Application task execution time.
- Free heap memory.
- Minimum free heap.
- Largest free memory block.
- Heap fragmentation.
- Task stack high-water marks.
- System uptime.

The Health Monitor Task tracks task heartbeats and detects unresponsive tasks.

### Watchdog Monitoring

The project uses the ESP32 Task Watchdog Timer.

| Parameter | Configuration |
|---|---|
| Watchdog Timeout | 5000 ms |
| Task Monitoring | Enabled |
| Heartbeat Monitoring | Enabled |
| Task Failure Detection | Enabled |

---

## 📁 13. Project Structure

```text
ADAS-CAN-UART-ESP32/
│
├── README.md
│
├── sketch.ino
│
├── config.h
│
├── modules.h
│
├── comms.h
│
├── diagram.json
│
├── libraries.txt
│
├── wokwi-project.txt
│
├── adas-circuit.png
│
└── ADAS_System_Architecture.png
```

### File Description

| File | Description |
|---|---|
| sketch.ino | Main application and FreeRTOS tasks |
| config.h | Pin configuration, data structures, and shared definitions |
| modules.h | Sensor, collision detector, brake controller, alerts, dashboard, and fault management |
| comms.h | CAN communication, diagnostics, UART telemetry, and commands |
| diagram.json | Wokwi circuit configuration |
| libraries.txt | Required Arduino libraries |
| wokwi-project.txt | Wokwi project reference |
| README.md | Project documentation |

---

## ▶️ 14. Running the Project

### Online Simulation

The project can be opened using Wokwi.

[Open ADAS Project in Wokwi](https://wokwi.com/projects/484760754252565505)

### Steps

1. Open the Wokwi project.
2. Start the ESP32 simulation.
3. Observe ultrasonic sensor distance measurements.
4. Change the obstacle distance.
5. Observe collision state transitions.
6. Verify servo motor braking response.
7. Observe LED and buzzer alerts.
8. Monitor OLED dashboard updates.
9. Open the Serial Monitor.
10. Observe UART telemetry and CAN virtual bus messages.

### Required Libraries

- Adafruit GFX Library
- Adafruit SSD1306
- ESP32Servo

---

## 🧪 15. Testing and Verification

The following functionalities can be evaluated in simulation:

- Ultrasonic distance measurement.
- Five-sample moving average filtering.
- Collision state transitions.
- Hysteresis operation.
- Emergency obstacle detection.
- Automatic braking response.
- LED and buzzer alerts.
- OLED dashboard updates.
- FreeRTOS task execution.
- Queue-based communication.
- UART telemetry transmission.
- UART checksum validation.
- CAN frame generation.
- Diagnostic request processing.
- Fault detection and recovery.
- Watchdog and system monitoring.

---

## 🚀 16. Future Enhancements

- Integration with a physical CAN transceiver.
- Communication with an external automotive ECU.
- Vehicle speed monitoring.
- Additional automotive sensors.
- Advanced obstacle detection.
- Hardware-in-the-loop testing.
- Integration with STM32-based automotive controllers.
- Enhanced diagnostic services.
- Real vehicle testing with appropriate safety validation.

---

## 👨‍💻 17. Author

**Swaroop K**

Electronics and Communication Engineering

Interested in:
- Embedded Systems
- Firmware Development
- Automotive Embedded Systems
- RTOS
- CAN and UART Protocols
- Microcontroller Programming

GitHub: [Swaroop0801](https://github.com/Swaroop0801)

---

## ⭐ Acknowledgements

Developed and simulated using the Wokwi ESP32 simulation platform.

**Project Domain:** Embedded Systems | Automotive Electronics | Real-Time Systems
