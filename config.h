// ============================================================================
//  config.h - includes, build options, pins, types, shared data
// ============================================================================
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>

#include <esp_task_wdt.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <esp_freertos_hooks.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// =================================
// BUILD OPTIONS
// =================================

// 0 = virtual CAN bus (use this in Wokwi - it has no TWAI/CAN transceiver)
// 1 = real TWAI driver (needs a CAN transceiver, e.g. SN65HVD230, on the pins below)
#define CAN_USE_HARDWARE 0

// 1 = TWAI_MODE_NO_ACK (single-node bench test, no other node needed)
// 0 = TWAI_MODE_NORMAL (real bus, needs at least one other node to ACK)
#define CAN_BENCH_NO_ACK 1

#if CAN_USE_HARDWARE
#include "driver/twai.h"
#endif

// =================================
// PIN CONFIGURATION
// =================================

#define TRIG_PIN 5
#define ECHO_PIN 18

#define SERVO_PIN 19
#define BUZZER_PIN 23

#define RED_LED 25
#define GREEN_LED 26

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// UART2 (telemetry link)
#define UART2_RX_PIN 16
#define UART2_TX_PIN 17
#define UART2_BAUD 115200

// CAN (TWAI) pins
#define CAN_TX_PIN 27
#define CAN_RX_PIN 14

// =================================
// THRESHOLDS
// =================================

static const uint32_t LOW_HEAP_SET_BYTES = 50 * 1024;
static const uint32_t LOW_HEAP_CLEAR_BYTES = 60 * 1024;
static const uint8_t HIGH_CPU_SET_PCT = 90;
static const uint8_t HIGH_CPU_CLEAR_PCT = 80;
static const uint16_t LOW_STACK_SET_BYTES = 512;
static const uint16_t LOW_STACK_CLEAR_BYTES = 640;

static const int NUM_CORES = portNUM_PROCESSORS;

// =================================
// OLED / SERVO
// =================================

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

Servo brakeServo;

// =================================
// COLLISION STATES
// =================================

enum class CollisionState {
    SAFE,
    WARNING,
    DANGER,
    CRITICAL,
    SENSOR_FAULT
};

// =================================
// TYPE DEFINITIONS
// =================================

enum class FaultCode {
    FAULT_NONE,            // 0
    FAULT_SENSOR,          // 1
    FAULT_SENSOR_TIMEOUT,  // 2
    FAULT_SENSOR_TASK,     // 3
    FAULT_CONTROL_TASK,    // 4
    FAULT_DISPLAY_TASK,    // 5
    FAULT_LOW_MEMORY,      // 6
    FAULT_HIGH_CPU,        // 7
    FAULT_LOW_STACK,       // 8
    FAULT_UART,            // 9
    FAULT_CAN,             // 10
    FAULT_COMM_TASK,       // 11  (system monitor / UART / CAN task not responding)
    FAULT_COUNT            // sentinel (must stay <= 16 so the fault mask fits uint16_t)
};

enum class FaultSeverity {
    INFO,
    WARNING,
    CRITICAL
};

enum class SystemMode {
    NORMAL,      // no active faults
    DEGRADED,    // at least one WARNING fault, system still fully functional
    SAFE_STATE   // at least one CRITICAL fault, fail-safe behaviour (brake / alarm)
};

enum TaskId {
    TASK_SENSOR,
    TASK_CONTROL,
    TASK_DISPLAY,
    TASK_HEALTH,
    TASK_MONITOR,
    TASK_UART,
    TASK_CAN,
    TASK_COUNT
};

struct Telemetry {
    float rawDistance;
    float distance;
    CollisionState state;
};

struct SystemStats {
    uint8_t cpuLoad[2];       // per core, 255 = not available
    uint8_t cpuMax;
    bool cpuValid;
    uint8_t appLoad;          // sum of task execution time, % of one core
    uint32_t freeHeap;
    uint32_t minFreeHeap;
    uint32_t largestBlock;
    uint8_t fragmentation;    // %
    uint16_t stackFree[TASK_COUNT];  // bytes
    uint32_t uptimeS;
};

struct CanFrame {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

struct LineReader {
    char buf[96];
    uint8_t len;
    bool overflow;
};

const char* stateName(CollisionState s)
{
    switch (s) {
        case CollisionState::SAFE:         return "SAFE";
        case CollisionState::WARNING:      return "WARNING";
        case CollisionState::DANGER:       return "DANGER";
        case CollisionState::CRITICAL:     return "CRITICAL";
        case CollisionState::SENSOR_FAULT: return "SENSOR_FAULT";
    }
    return "?";
}

// =================================
// FAULT MANAGEMENT DEFINITIONS (Stage 10)
// =================================

// NOTE: original codes keep their numeric values, new codes are appended.

FaultSeverity getFaultSeverity(FaultCode code)
{
    switch (code)
    {
        case FaultCode::FAULT_NONE:
            return FaultSeverity::INFO;

        case FaultCode::FAULT_DISPLAY_TASK:
        case FaultCode::FAULT_LOW_MEMORY:
        case FaultCode::FAULT_HIGH_CPU:
        case FaultCode::FAULT_LOW_STACK:
        case FaultCode::FAULT_UART:
        case FaultCode::FAULT_CAN:
        case FaultCode::FAULT_COMM_TASK:
            return FaultSeverity::WARNING;

        case FaultCode::FAULT_SENSOR:
        case FaultCode::FAULT_SENSOR_TIMEOUT:
        case FaultCode::FAULT_SENSOR_TASK:
        case FaultCode::FAULT_CONTROL_TASK:
            return FaultSeverity::CRITICAL;

        default:
            return FaultSeverity::INFO;
    }
}

const char* getSeverityName(FaultSeverity severity)
{
    switch (severity)
    {
        case FaultSeverity::INFO:     return "INFO";
        case FaultSeverity::WARNING:  return "WARNING";
        case FaultSeverity::CRITICAL: return "CRITICAL";
        default:                      return "UNKNOWN";
    }
}

const char* getFaultName(FaultCode code)
{
    switch (code)
    {
        case FaultCode::FAULT_NONE:           return "NONE";
        case FaultCode::FAULT_SENSOR:         return "SENSOR";
        case FaultCode::FAULT_SENSOR_TIMEOUT: return "SENSOR_TIMEOUT";
        case FaultCode::FAULT_SENSOR_TASK:    return "SENSOR_TASK";
        case FaultCode::FAULT_CONTROL_TASK:   return "CONTROL_TASK";
        case FaultCode::FAULT_DISPLAY_TASK:   return "DISPLAY_TASK";
        case FaultCode::FAULT_LOW_MEMORY:     return "LOW_MEMORY";
        case FaultCode::FAULT_HIGH_CPU:       return "HIGH_CPU";
        case FaultCode::FAULT_LOW_STACK:      return "LOW_STACK";
        case FaultCode::FAULT_UART:           return "UART";
        case FaultCode::FAULT_CAN:            return "CAN";
        case FaultCode::FAULT_COMM_TASK:      return "COMM_TASK";
        default:                              return "UNKNOWN";
    }
}

const char* getModeName(SystemMode mode)
{
    switch (mode)
    {
        case SystemMode::NORMAL:     return "NORMAL";
        case SystemMode::DEGRADED:   return "DEGRADED";
        case SystemMode::SAFE_STATE: return "SAFE_STATE";
    }
    return "?";
}

// =================================
// QUEUE DATA STRUCTURES
// =================================

// Sensor Task -> Control Task
struct SensorData {
    float rawDistance;
    float filteredDistance;
    TickType_t timestamp;
};

// Control Task -> Display Task
struct DisplayData {
    float distance;
    CollisionState state;
    SystemMode mode;
    uint8_t cpu;          // 255 = not available
    uint16_t heapKB;
    uint8_t faultCount;
    uint16_t faultMask;
};

// =================================
// FREERTOS OBJECTS
// =================================

QueueHandle_t sensorQueue;
QueueHandle_t displayQueue;
SemaphoreHandle_t serialMutex;

// =================================
// TASK TABLE (handles are used for stack monitoring)
// =================================

static const char* taskNames[TASK_COUNT] = {
    "SensorTask", "ControlTask", "DisplayTask", "HealthMonitor",
    "SystemMonitor", "UartTask", "CanTask"
};

TaskHandle_t taskHandles[TASK_COUNT] = {};

// =================================
// TASK HEALTH MONITORING
// =================================

volatile TickType_t sensorHeartbeat = 0;
volatile TickType_t controlHeartbeat = 0;
volatile TickType_t displayHeartbeat = 0;
volatile TickType_t monitorHeartbeat = 0;
volatile TickType_t uartHeartbeat = 0;
volatile TickType_t canHeartbeat = 0;

// =================================
// REAL-TIME PERFORMANCE MONITORING
// =================================

struct TaskPerformance {
    uint32_t maxExecutionTime;
    uint64_t totalExecutionTime;
    uint32_t executionCount;
};

TaskPerformance sensorPerformance = {};
TaskPerformance controlPerformance = {};
TaskPerformance displayPerformance = {};

uint32_t maxSensorControlLatency = 0;

portMUX_TYPE performanceMux = portMUX_INITIALIZER_UNLOCKED;

// =================================
// SHARED SYSTEM DATA
// =================================

// Latest measurement (written by Control Task, read by UART / CAN tasks)
Telemetry telemetry = { -1.0f, -1.0f, CollisionState::SENSOR_FAULT };
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

// CPU / memory statistics (written by System Monitor Task)
SystemStats systemStats = {};
portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;

void updateTelemetry(float raw, float filtered, CollisionState st)
{
    portENTER_CRITICAL(&telemetryMux);
    telemetry.rawDistance = raw;
    telemetry.distance = filtered;
    telemetry.state = st;
    portEXIT_CRITICAL(&telemetryMux);
}

Telemetry getTelemetry()
{
    Telemetry t;
    portENTER_CRITICAL(&telemetryMux);
    t = telemetry;
    portEXIT_CRITICAL(&telemetryMux);
    return t;
}

SystemStats getStats()
{
    SystemStats s;
    portENTER_CRITICAL(&statsMux);
    s = systemStats;
    portEXIT_CRITICAL(&statsMux);
    return s;
}

// =================================
// RUNTIME FLAGS / COMMUNICATION COUNTERS
// =================================

volatile bool verboseLogging = true;   // VERBOSE / QUIET commands
volatile bool canLogEnabled = false;   // CANLOG ON/OFF

volatile uint32_t uartTxFrames = 0;
volatile uint32_t uartRxFrames = 0;
volatile uint32_t uartRxChecksumErrors = 0;
volatile uint32_t uartRxOverflows = 0;
volatile uint32_t uartRxCommands = 0;

volatile uint32_t canTxOk = 0;
volatile uint32_t canTxFail = 0;
volatile uint32_t canRxCount = 0;
volatile uint32_t canBusOffCount = 0;
volatile uint32_t canDiagRequests = 0;
volatile int canConsecutiveTxFail = 0;
volatile bool canHwReady = false;

// =================================
// FAULT DIAGNOSTIC VARIABLES (sensor task)
// =================================

int consecutiveSensorErrors = 0;
int totalSensorErrors = 0;
bool sensorFaultActive = false;