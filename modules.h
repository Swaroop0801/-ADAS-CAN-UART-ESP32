// ============================================================================
//  modules.h - logging, sensor/actuator classes, fault manager, reports
// ============================================================================
#pragma once

#include "config.h"

// =================================
// THREAD-SAFE LOGGING
// =================================

void logMsg(const char* fmt, ...)
{
    char buf[256];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (serialMutex != NULL) {
        xSemaphoreTake(serialMutex, portMAX_DELAY);
    }

    Serial.print(buf);

    if (serialMutex != NULL) {
        xSemaphoreGive(serialMutex);
    }
}

// Reply to the stream a command came from (USB serial is mutex protected)
void replyTo(Stream& out, const char* fmt, ...)
{
    char buf[256];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (&out == static_cast<Stream*>(&Serial)) {
        logMsg("%s", buf);
    } else {
        out.print(buf);
    }
}

// =================================
// 1. ULTRASONIC SENSOR CLASS
// =================================

class UltrasonicSensor {

private:
    int trigPin;
    int echoPin;

public:
    UltrasonicSensor(int trig, int echo) : trigPin(trig), echoPin(echo) {}

    void begin() {
        pinMode(trigPin, OUTPUT);
        pinMode(echoPin, INPUT);
    }

    float readDistance() {

        digitalWrite(trigPin, LOW);
        delayMicroseconds(2);

        digitalWrite(trigPin, HIGH);
        delayMicroseconds(10);

        digitalWrite(trigPin, LOW);

        unsigned long duration = pulseIn(echoPin, HIGH, 30000);

        if (duration == 0) {
            return -1;
        }

        float distance = duration * 0.0343 / 2.0;

        if (distance < 2 || distance > 400) {
            return -1;
        }

        return distance;
    }
};

// =================================
// MOVING AVERAGE FILTER CLASS
// =================================

class MovingAverageFilter {

private:
    static const int WINDOW_SIZE = 5;

    float readings[WINDOW_SIZE] = {};
    int index = 0;
    int count = 0;

public:
    float update(float newReading) {

        readings[index] = newReading;
        index = (index + 1) % WINDOW_SIZE;

        if (count < WINDOW_SIZE) {
            count++;
        }

        float sum = 0;

        for (int i = 0; i < count; i++) {
            sum += readings[i];
        }

        return sum / count;
    }

    void reset() {

        index = 0;
        count = 0;

        for (int i = 0; i < WINDOW_SIZE; i++) {
            readings[i] = 0;
        }
    }
};

// =================================
// 2. COLLISION DETECTOR CLASS (with hysteresis)
// =================================

class CollisionDetector {

private:
    CollisionState currentState = CollisionState::SAFE;

    CollisionState classify(float distance) {

        if (distance > 100) return CollisionState::SAFE;
        if (distance > 50)  return CollisionState::WARNING;
        if (distance > 20)  return CollisionState::DANGER;

        return CollisionState::CRITICAL;
    }

public:
    CollisionState detect(float distance) {

        // Sensor fault
        if (distance < 0) {
            currentState = CollisionState::SENSOR_FAULT;
            return currentState;
        }

        // Recover from sensor fault
        if (currentState == CollisionState::SENSOR_FAULT) {
            currentState = classify(distance);
            return currentState;
        }

        switch (currentState) {

            case CollisionState::SAFE:

                if (distance <= 20)       currentState = CollisionState::CRITICAL;
                else if (distance <= 50)  currentState = CollisionState::DANGER;
                else if (distance <= 100) currentState = CollisionState::WARNING;
                break;

            case CollisionState::WARNING:

                if (distance <= 20)       currentState = CollisionState::CRITICAL;
                else if (distance <= 50)  currentState = CollisionState::DANGER;
                else if (distance > 105)  currentState = CollisionState::SAFE;
                break;

            case CollisionState::DANGER:

                if (distance <= 20)       currentState = CollisionState::CRITICAL;
                else if (distance > 55)   currentState = CollisionState::WARNING;
                break;

            case CollisionState::CRITICAL:

                if (distance > 25)        currentState = CollisionState::DANGER;
                break;

            default:
                break;
        }

        return currentState;
    }
};

// =================================
// 3. BRAKE CONTROLLER CLASS
// =================================

class BrakeController {

public:
    void begin() {
        brakeServo.attach(SERVO_PIN);
        brakeServo.write(0);
    }

    void update(CollisionState state) {

        if (state == CollisionState::CRITICAL ||
            state == CollisionState::SENSOR_FAULT) {
            brakeServo.write(90);
        }
        else {
            brakeServo.write(0);
        }
    }
};

// =================================
// 4. ALERT SYSTEM CLASS
// =================================

class AlertSystem {

public:
    void begin() {
        pinMode(RED_LED, OUTPUT);
        pinMode(GREEN_LED, OUTPUT);
        pinMode(BUZZER_PIN, OUTPUT);
    }

    void update(CollisionState state) {

        digitalWrite(RED_LED, LOW);
        digitalWrite(GREEN_LED, LOW);

        noTone(BUZZER_PIN);

        switch (state) {

            case CollisionState::SAFE:
                digitalWrite(GREEN_LED, HIGH);
                break;

            case CollisionState::WARNING:
                digitalWrite(GREEN_LED, HIGH);
                tone(BUZZER_PIN, 1000, 100);
                break;

            case CollisionState::DANGER:
                digitalWrite(RED_LED, HIGH);
                tone(BUZZER_PIN, 1500, 300);
                break;

            case CollisionState::CRITICAL:
                digitalWrite(RED_LED, HIGH);
                tone(BUZZER_PIN, 2500);
                break;

            case CollisionState::SENSOR_FAULT:
                digitalWrite(RED_LED, HIGH);
                tone(BUZZER_PIN, 500, 500);
                break;
        }
    }
};

// =================================
// 5. DASHBOARD CLASS
// =================================

class Dashboard {

private:
    bool ready = false;

public:
    void begin() {

        if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
            Serial.println("OLED failed");
            ready = false;
            return;
        }

        ready = true;
    }

    void update(const DisplayData& d) {

        if (!ready) {
            return;
        }

        display.clearDisplay();

        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.setCursor(0, 0);

        display.println("ADAS SYSTEM");
        display.println("----------------");

        display.print("Dist: ");

        if (d.distance < 0) {
            display.println("INVALID");
        }
        else {
            display.print(d.distance, 1);
            display.println(" cm");
        }

        display.print("State: ");

        switch (d.state) {
            case CollisionState::SAFE:         display.println("SAFE");         break;
            case CollisionState::WARNING:      display.println("WARNING");      break;
            case CollisionState::DANGER:       display.println("DANGER");       break;
            case CollisionState::CRITICAL:     display.println("BRAKING");      break;
            case CollisionState::SENSOR_FAULT: display.println("SENSOR FAULT"); break;
        }

        display.print("Mode: ");
        display.println(getModeName(d.mode));

        display.print("CPU:");
        if (d.cpu == 255) display.print("--");
        else              display.print(d.cpu);
        display.print("% Heap:");
        display.print(d.heapKB);
        display.println("K");

        display.print("Faults:");
        display.print(d.faultCount);
        display.print(" 0x");
        display.println(d.faultMask, HEX);

        display.display();
    }
};

// =================================
// 6. FAULT MANAGER CLASS (Stage 10)
//    - one table entry per fault code
//    - active flag + stored (history / DTC) flag
//    - occurrence counter and timestamps
//    - system mode derived from the highest active severity
// =================================

struct FaultEntry {
    bool active;
    bool stored;            // stays set after the fault clears until CLEARFAULTS / diag service 0x04
    uint16_t occurrences;
    uint32_t firstSeenMs;
    uint32_t lastSeenMs;
    uint32_t lastClearedMs;
};

static const size_t FAULT_TABLE_SIZE = static_cast<size_t>(FaultCode::FAULT_COUNT);

class FaultManager {

private:
    FaultEntry table[FAULT_TABLE_SIZE] = {};

    portMUX_TYPE faultMux = portMUX_INITIALIZER_UNLOCKED;

    static size_t idx(FaultCode c) { return static_cast<size_t>(c); }

    static bool valid(FaultCode c) {
        return c != FaultCode::FAULT_NONE && idx(c) < FAULT_TABLE_SIZE;
    }

public:

    // Activate a fault. Returns true only when the fault was newly activated.
    bool setFault(FaultCode code) {

        if (!valid(code)) return false;

        bool isNew = false;
        uint32_t now = millis();

        portENTER_CRITICAL(&faultMux);

        FaultEntry& e = table[idx(code)];
        e.lastSeenMs = now;

        if (!e.active) {
            e.active = true;
            if (e.occurrences < 65535) e.occurrences++;
            if (!e.stored) e.firstSeenMs = now;
            e.stored = true;
            isNew = true;
        }

        portEXIT_CRITICAL(&faultMux);

        return isNew;
    }

    // Clear a fault. Returns true only when it was active.
    bool clearFault(FaultCode code) {

        if (!valid(code)) return false;

        bool wasActive = false;
        uint32_t now = millis();

        portENTER_CRITICAL(&faultMux);

        FaultEntry& e = table[idx(code)];

        if (e.active) {
            e.active = false;
            e.lastClearedMs = now;
            wasActive = true;
        }

        portEXIT_CRITICAL(&faultMux);

        return wasActive;
    }

    // Erase stored history of faults that are no longer active.
    // Returns how many were erased.
    uint8_t clearStored() {

        uint8_t n = 0;

        portENTER_CRITICAL(&faultMux);

        for (size_t i = 1; i < FAULT_TABLE_SIZE; i++) {
            if (!table[i].active && table[i].stored) {
                table[i].stored = false;
                table[i].occurrences = 0;
                n++;
            }
        }

        portEXIT_CRITICAL(&faultMux);

        return n;
    }

    bool isActive(FaultCode code) {

        if (!valid(code)) return false;

        bool r;
        portENTER_CRITICAL(&faultMux);
        r = table[idx(code)].active;
        portEXIT_CRITICAL(&faultMux);
        return r;
    }

    bool getEntry(FaultCode code, FaultEntry& out) {

        if (!valid(code)) return false;

        portENTER_CRITICAL(&faultMux);
        out = table[idx(code)];
        portEXIT_CRITICAL(&faultMux);
        return true;
    }

    uint16_t getActiveMask() {

        uint16_t m = 0;

        portENTER_CRITICAL(&faultMux);
        for (size_t i = 1; i < FAULT_TABLE_SIZE; i++) {
            if (table[i].active) m |= (1u << i);
        }
        portEXIT_CRITICAL(&faultMux);

        return m;
    }

    uint16_t getStoredMask() {

        uint16_t m = 0;

        portENTER_CRITICAL(&faultMux);
        for (size_t i = 1; i < FAULT_TABLE_SIZE; i++) {
            if (table[i].stored) m |= (1u << i);
        }
        portEXIT_CRITICAL(&faultMux);

        return m;
    }

    uint8_t getActiveCount() {
        return (uint8_t)__builtin_popcount(getActiveMask());
    }

    FaultSeverity getHighestSeverity() {

        FaultSeverity highest = FaultSeverity::INFO;

        portENTER_CRITICAL(&faultMux);
        for (size_t i = 1; i < FAULT_TABLE_SIZE; i++) {
            if (table[i].active) {
                FaultSeverity s = getFaultSeverity(static_cast<FaultCode>(i));
                if (static_cast<int>(s) > static_cast<int>(highest)) highest = s;
            }
        }
        portEXIT_CRITICAL(&faultMux);

        return highest;
    }

    SystemMode getMode() {

        switch (getHighestSeverity()) {
            case FaultSeverity::CRITICAL: return SystemMode::SAFE_STATE;
            case FaultSeverity::WARNING:  return SystemMode::DEGRADED;
            default:                      return SystemMode::NORMAL;
        }
    }
};

// =================================
// CREATE OBJECTS
// =================================

UltrasonicSensor sensor(TRIG_PIN, ECHO_PIN);
MovingAverageFilter filter;
CollisionDetector detector;
BrakeController brake;
AlertSystem alerts;
Dashboard dashboard;
FaultManager faultManager;

// =================================
// FAULT HELPERS (log only on state transitions)
// =================================

void raiseFault(FaultCode code)
{
    if (faultManager.setFault(code)) {
        logMsg("\n========== FAULT DETECTED ==========\n"
               "Fault: %s (code %d)\nSeverity: %s\nSystem mode: %s\n"
               "====================================\n\n",
               getFaultName(code), (int)code,
               getSeverityName(getFaultSeverity(code)),
               getModeName(faultManager.getMode()));
    }
}

void resolveFault(FaultCode code)
{
    if (faultManager.clearFault(code)) {
        logMsg("FAULT CLEARED: %s | system mode: %s\n",
               getFaultName(code), getModeName(faultManager.getMode()));
    }
}

void printFaultTable(Stream& out)
{
    replyTo(out, "--- FAULT TABLE --- mode=%s active=%u\n",
            getModeName(faultManager.getMode()),
            (unsigned)faultManager.getActiveCount());

    bool any = false;

    for (size_t i = 1; i < FAULT_TABLE_SIZE; i++) {

        FaultEntry e;
        FaultCode code = static_cast<FaultCode>(i);
        faultManager.getEntry(code, e);

        if (!e.stored) continue;

        any = true;

        replyTo(out, "[%c] #%u %-15s %-8s count=%u first=%lus last=%lus\n",
                e.active ? 'A' : 'H', (unsigned)i, getFaultName(code),
                getSeverityName(getFaultSeverity(code)),
                (unsigned)e.occurrences,
                (unsigned long)(e.firstSeenMs / 1000),
                (unsigned long)(e.lastSeenMs / 1000));
    }

    if (!any) {
        replyTo(out, "No stored faults\n");
    }
    else {
        replyTo(out, "(A = active, H = history)\n");
    }
}

// =================================
// PERFORMANCE RECORDING
// =================================

void recordExecutionTime(
    uint32_t &maxExecutionTime,
    uint64_t &totalExecutionTime,
    uint32_t &executionCount,
    uint32_t executionTime
) {
    portENTER_CRITICAL(&performanceMux);

    if (executionTime > maxExecutionTime) {
        maxExecutionTime = executionTime;
    }

    totalExecutionTime += executionTime;
    executionCount++;

    portEXIT_CRITICAL(&performanceMux);
}

void recordSensorLatency(uint32_t latency) {

    portENTER_CRITICAL(&performanceMux);

    if (latency > maxSensorControlLatency) {
        maxSensorControlLatency = latency;
    }

    portEXIT_CRITICAL(&performanceMux);
}

void printPerformanceReport(Stream& out) {

    TaskPerformance stats[3];
    uint32_t latency;

    portENTER_CRITICAL(&performanceMux);

    stats[0] = sensorPerformance;
    stats[1] = controlPerformance;
    stats[2] = displayPerformance;
    latency = maxSensorControlLatency;

    portEXIT_CRITICAL(&performanceMux);

    const char* names[3] = { "SENSOR ", "CONTROL", "DISPLAY" };

    replyTo(out, "\n================================\n"
                 " REAL-TIME PERFORMANCE REPORT\n"
                 "================================\n");

    for (int i = 0; i < 3; i++) {

        unsigned long avg = 0;

        if (stats[i].executionCount > 0) {
            avg = (unsigned long)(stats[i].totalExecutionTime / stats[i].executionCount);
        }

        replyTo(out, "%s task: max=%lu us  avg=%lu us  runs=%lu\n",
                names[i], (unsigned long)stats[i].maxExecutionTime,
                avg, (unsigned long)stats[i].executionCount);
    }

    replyTo(out, "Max Sensor-Control Latency: %lu ms\n"
                 "================================\n", (unsigned long)latency);
}

// =================================
// CPU MONITORING (Stage 11)
// An idle hook counts how often each core's idle task runs. The rate is
// calibrated once at boot (system idle) -> CPU load = 100 - idle%.
// =================================

typedef bool (*IdleHookFn)(void);

static volatile uint32_t idleCounter[2] = { 0, 0 };
static float idleBaseline[2] = { 0, 0 };     // idle hook calls per second when idle
static bool idleBaselineValid[2] = { false, false };

static bool idleHookCore0(void) { idleCounter[0]++; return true; }
static bool idleHookCore1(void) { idleCounter[1]++; return true; }

void calibrateCpuMonitor()
{
    IdleHookFn hooks[2] = { idleHookCore0, idleHookCore1 };

    for (int c = 0; c < NUM_CORES && c < 2; c++) {
        if (esp_register_freertos_idle_hook_for_cpu(hooks[c], c) != ESP_OK) {
            logMsg("CPU monitor: idle hook registration failed on core %d\n", c);
        }
    }

    uint32_t startCount[2] = { idleCounter[0], idleCounter[1] };
    uint32_t t0 = millis();

    delay(500);   // system is idle here: tasks are not started yet

    uint32_t dt = millis() - t0;
    if (dt == 0) dt = 1;

    for (int c = 0; c < NUM_CORES && c < 2; c++) {

        uint32_t diff = idleCounter[c] - startCount[c];
        idleBaseline[c] = diff * 1000.0f / dt;
        idleBaselineValid[c] = (idleBaseline[c] >= 10.0f);

        logMsg("CPU monitor core %d baseline: %.0f idle/s (%s)\n",
               c, idleBaseline[c], idleBaselineValid[c] ? "OK" : "UNAVAILABLE");
    }
}

void printSystemReport(Stream& out)
{
    SystemStats s = getStats();

    replyTo(out, "--- SYSTEM --- uptime=%lus\n", (unsigned long)s.uptimeS);

    char line[160];
    int n = 0;

    if (s.cpuValid) {
        n += snprintf(line + n, sizeof(line) - n, "CPU load:");
        for (int c = 0; c < NUM_CORES && c < 2; c++) {
            if (s.cpuLoad[c] == 255) n += snprintf(line + n, sizeof(line) - n, " core%d=n/a", c);
            else                     n += snprintf(line + n, sizeof(line) - n, " core%d=%u%%", c, (unsigned)s.cpuLoad[c]);
        }
        snprintf(line + n, sizeof(line) - n, " | app tasks=%u%%\n", (unsigned)s.appLoad);
    }
    else {
        snprintf(line, sizeof(line), "CPU load: idle hook unavailable | app tasks=%u%%\n", (unsigned)s.appLoad);
    }

    replyTo(out, "%s", line);

    replyTo(out, "Heap: free=%lu B  min=%lu B  largest block=%lu B  fragmentation=%u%%\n",
            (unsigned long)s.freeHeap, (unsigned long)s.minFreeHeap,
            (unsigned long)s.largestBlock, (unsigned)s.fragmentation);

    n = 0;
    n += snprintf(line + n, sizeof(line) - n, "Stack free(B):");

    for (int t = 0; t < TASK_COUNT && n < (int)sizeof(line) - 24; t++) {
        n += snprintf(line + n, sizeof(line) - n, " %s=%u", taskNames[t], (unsigned)s.stackFree[t]);
    }

    replyTo(out, "%s\n", line);
}