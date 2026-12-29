// ============================================================================
//  ADAS FREERTOS SYSTEM  -  ESP32  (Arduino-ESP32 core 3.x / ESP-IDF 5.x)
//
//  Stage 1-9  : existing features (OOP, tasks, queues, filter, watchdog,
//               emergency detection, timeout, health monitor, performance)
//  Stage 10   : Advanced fault management
//  Stage 11   : CPU and memory monitoring
//  Stage 12   : UART communication
//  Stage 13   : CAN bus (TWAI) + OBD-II style diagnostics
//  Stage 14   : Final integration
//
//  Files: config.h, modules.h, comms.h, sketch.ino
// ============================================================================

#include "config.h"
#include "modules.h"
#include "comms.h"

// =================================
// TASK 1: SENSOR TASK
// =================================

void sensorTask(void *parameter) {

    TickType_t lastWakeTime = xTaskGetTickCount();

    SensorData sensorData;

    esp_task_wdt_add(NULL);

    while (true) {

        int64_t sensorStartTime = esp_timer_get_time();

        // Read raw distance
        float rawDistance = sensor.readDistance();

        sensorData.rawDistance = rawDistance;
        sensorData.timestamp = xTaskGetTickCount();

        if (rawDistance < 0) {

            consecutiveSensorErrors++;
            totalSensorErrors++;

            filter.reset();

            sensorData.filteredDistance = -1;

            // Detect repeated sensor failures
            if (consecutiveSensorErrors >= 3 && !sensorFaultActive) {

                sensorFaultActive = true;

                raiseFault(FaultCode::FAULT_SENSOR);

                logMsg("Total Errors: %d\n", totalSensorErrors);
            }
        }
        else {

            consecutiveSensorErrors = 0;

            // Sensor recovery
            if (sensorFaultActive) {

                sensorFaultActive = false;

                resolveFault(FaultCode::FAULT_SENSOR);

                logMsg("SENSOR RECOVERED\n");
            }

            sensorData.filteredDistance = filter.update(rawDistance);
        }

        // Send data to Control Task
        xQueueOverwrite(sensorQueue, &sensorData);

        if (verboseLogging) {
            logMsg("Raw Distance: %.1f cm | Filtered Distance: %.1f cm\n",
                   sensorData.rawDistance, sensorData.filteredDistance);
        }

        // Performance measurement
        uint32_t sensorExecutionTime =
            (uint32_t)(esp_timer_get_time() - sensorStartTime);

        recordExecutionTime(
            sensorPerformance.maxExecutionTime,
            sensorPerformance.totalExecutionTime,
            sensorPerformance.executionCount,
            sensorExecutionTime
        );

        sensorHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();

        // 100 ms period
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(100));
    }
}

// =================================
// TASK 2: CONTROL TASK
// =================================

void controlTask(void *parameter) {

    SensorData receivedData = {};
    DisplayData displayData = {};

    bool hasSensorData = false;
    bool timeoutActive = false;
    bool emergencyActive = false;

    TickType_t lastSensorTimestamp = 0;

    esp_task_wdt_add(NULL);

    while (true) {

        // Receive sensor data
        if (xQueueReceive(sensorQueue, &receivedData, pdMS_TO_TICKS(100)) == pdTRUE) {

            hasSensorData = true;
            lastSensorTimestamp = receivedData.timestamp;

            uint32_t sensorLatency =
                (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount() - receivedData.timestamp);

            recordSensorLatency(sensorLatency);
        }

        int64_t controlStartTime = esp_timer_get_time();

        CollisionState state;

        if (!hasSensorData) {

            state = CollisionState::SENSOR_FAULT;

            raiseFault(FaultCode::FAULT_SENSOR_TIMEOUT);
        }
        else {

            TickType_t dataAge = xTaskGetTickCount() - lastSensorTimestamp;

            // Sensor timeout detection
            if (dataAge > pdMS_TO_TICKS(300)) {

                state = CollisionState::SENSOR_FAULT;

                if (!timeoutActive) {
                    timeoutActive = true;
                    raiseFault(FaultCode::FAULT_SENSOR_TIMEOUT);
                }
            }
            else {

                timeoutActive = false;

                resolveFault(FaultCode::FAULT_SENSOR_TIMEOUT);

                // Collision detection
                state = detector.detect(receivedData.filteredDistance);

                // Emergency raw distance override
                if (receivedData.rawDistance >= 0 && receivedData.rawDistance <= 20) {

                    state = CollisionState::CRITICAL;

                    if (!emergencyActive) {
                        emergencyActive = true;
                        logMsg("!!! EMERGENCY OBSTACLE DETECTED !!!\n");
                    }
                }
                else {
                    emergencyActive = false;
                }
            }
        }

        // Actuators
        brake.update(state);
        alerts.update(state);

        // Shared telemetry for UART / CAN
        float raw = hasSensorData ? receivedData.rawDistance : -1.0f;
        float filt = (state == CollisionState::SENSOR_FAULT) ? -1.0f : receivedData.filteredDistance;

        updateTelemetry(raw, filt, state);

        // Display data
        SystemStats st = getStats();

        displayData.distance = filt;
        displayData.state = state;
        displayData.mode = faultManager.getMode();
        displayData.cpu = st.cpuValid ? st.cpuMax : 255;
        displayData.heapKB = (uint16_t)(st.freeHeap / 1024);
        displayData.faultCount = faultManager.getActiveCount();
        displayData.faultMask = faultManager.getActiveMask();

        xQueueOverwrite(displayQueue, &displayData);

        if (verboseLogging) {
            logMsg("Control Task: %d\n", static_cast<int>(state));
        }

        uint32_t controlExecutionTime =
            (uint32_t)(esp_timer_get_time() - controlStartTime);

        recordExecutionTime(
            controlPerformance.maxExecutionTime,
            controlPerformance.totalExecutionTime,
            controlPerformance.executionCount,
            controlExecutionTime
        );

        controlHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();
    }
}

// =================================
// TASK 3: DISPLAY TASK
// =================================

void displayTask(void *parameter) {

    DisplayData received = {};

    received.distance = -1;
    received.state = CollisionState::SENSOR_FAULT;
    received.mode = SystemMode::SAFE_STATE;
    received.cpu = 255;

    esp_task_wdt_add(NULL);

    while (true) {

        xQueueReceive(displayQueue, &received, pdMS_TO_TICKS(250));

        int64_t displayStartTime = esp_timer_get_time();

        dashboard.update(received);

        uint32_t displayExecutionTime =
            (uint32_t)(esp_timer_get_time() - displayStartTime);

        recordExecutionTime(
            displayPerformance.maxExecutionTime,
            displayPerformance.totalExecutionTime,
            displayPerformance.executionCount,
            displayExecutionTime
        );

        displayHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();
    }
}

// =================================
// TASK 4: HEALTH MONITOR TASK
// Watches the heartbeat of every task and maps failures to fault codes.
// =================================

void healthMonitorTask(void *parameter)
{
    esp_task_wdt_add(NULL);

    struct Watched {
        const char* name;
        volatile TickType_t* heartbeat;
        FaultCode code;
        bool failed;
    };

    Watched watched[] = {
        { "SENSOR",  &sensorHeartbeat,  FaultCode::FAULT_SENSOR_TASK,  false },
        { "CONTROL", &controlHeartbeat, FaultCode::FAULT_CONTROL_TASK, false },
        { "DISPLAY", &displayHeartbeat, FaultCode::FAULT_DISPLAY_TASK, false },
        { "MONITOR", &monitorHeartbeat, FaultCode::FAULT_COMM_TASK,    false },
        { "UART",    &uartHeartbeat,    FaultCode::FAULT_COMM_TASK,    false },
        { "CAN",     &canHeartbeat,     FaultCode::FAULT_COMM_TASK,    false },
    };

    const int watchedCount = sizeof(watched) / sizeof(watched[0]);

    const FaultCode uniqueCodes[] = {
        FaultCode::FAULT_SENSOR_TASK, FaultCode::FAULT_CONTROL_TASK,
        FaultCode::FAULT_DISPLAY_TASK, FaultCode::FAULT_COMM_TASK
    };

    TickType_t lastPerformanceReport = xTaskGetTickCount();

    // Allow tasks to start before monitoring
    vTaskDelay(pdMS_TO_TICKS(2000));

    while (true)
    {
        TickType_t now = xTaskGetTickCount();

        for (int i = 0; i < watchedCount; i++)
        {
            bool stale = (now - *watched[i].heartbeat) > pdMS_TO_TICKS(1500);

            if (stale && !watched[i].failed) {
                logMsg("ERROR: %s TASK NOT RESPONDING\n", watched[i].name);
                watched[i].failed = true;
            }
            else if (!stale && watched[i].failed) {
                logMsg("%s TASK RECOVERED\n", watched[i].name);
                watched[i].failed = false;
            }
        }

        // Map task failures to fault codes (several tasks can share one code)
        for (size_t k = 0; k < sizeof(uniqueCodes) / sizeof(uniqueCodes[0]); k++)
        {
            bool any = false;

            for (int i = 0; i < watchedCount; i++) {
                if (watched[i].code == uniqueCodes[k] && watched[i].failed) any = true;
            }

            if (any) raiseFault(uniqueCodes[k]);
            else     resolveFault(uniqueCodes[k]);
        }

        // Performance report every 2 seconds (verbose mode)
        if (verboseLogging && (now - lastPerformanceReport) >= pdMS_TO_TICKS(2000))
        {
            printPerformanceReport(Serial);
            lastPerformanceReport = now;
        }

        esp_task_wdt_reset();

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// =================================
// TASK 5: SYSTEM MONITOR TASK (Stage 11)  - CPU, heap and stack monitoring
// =================================

void systemMonitorTask(void *parameter)
{
    esp_task_wdt_add(NULL);

    uint32_t lastIdle[2] = { idleCounter[0], idleCounter[1] };
    uint64_t lastAppTime = 0;
    uint32_t lastMs = millis();
    uint32_t cycle = 0;
    int highCpuSeconds = 0;

    TickType_t lastWake = xTaskGetTickCount();

    while (true)
    {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000));

        uint32_t nowMs = millis();
        uint32_t dtMs = nowMs - lastMs;
        if (dtMs == 0) dtMs = 1;
        lastMs = nowMs;

        SystemStats s = {};
        s.uptimeS = nowMs / 1000;

        // ---------- CPU load from idle hooks ----------
        uint8_t cpuMax = 0;

        for (int c = 0; c < 2; c++)
        {
            s.cpuLoad[c] = 255;

            if (c >= NUM_CORES) continue;

            uint32_t cnt = idleCounter[c];
            uint32_t diff = cnt - lastIdle[c];
            lastIdle[c] = cnt;

            if (!idleBaselineValid[c]) continue;

            float idlePct = 100.0f * (diff * 1000.0f / dtMs) / idleBaseline[c];

            if (idlePct > 100.0f) idlePct = 100.0f;
            if (idlePct < 0.0f)   idlePct = 0.0f;

            uint8_t load = (uint8_t)(100.0f - idlePct + 0.5f);

            s.cpuLoad[c] = load;
            s.cpuValid = true;

            if (load > cpuMax) cpuMax = load;
        }

        s.cpuMax = cpuMax;

        // ---------- Application load from measured execution times ----------
        uint64_t appTime;

        portENTER_CRITICAL(&performanceMux);
        appTime = sensorPerformance.totalExecutionTime +
                  controlPerformance.totalExecutionTime +
                  displayPerformance.totalExecutionTime;
        portEXIT_CRITICAL(&performanceMux);

        uint64_t appDelta = appTime - lastAppTime;
        lastAppTime = appTime;

        uint64_t appPct = appDelta * 100ULL / ((uint64_t)dtMs * 1000ULL);
        s.appLoad = (appPct > 100) ? 100 : (uint8_t)appPct;

        // ---------- Heap ----------
        s.freeHeap = ESP.getFreeHeap();
        s.minFreeHeap = ESP.getMinFreeHeap();
        s.largestBlock = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);

        if (s.freeHeap > 0 && s.largestBlock <= s.freeHeap) {
            s.fragmentation = (uint8_t)(100 - (uint64_t)s.largestBlock * 100 / s.freeHeap);
        }

        // ---------- Stack high-water marks (bytes) ----------
        uint16_t minStack = 0xFFFF;
        int minStackTask = -1;

        for (int t = 0; t < TASK_COUNT; t++)
        {
            s.stackFree[t] = 0xFFFF;

            if (taskHandles[t] == NULL) continue;

            uint32_t hwm = uxTaskGetStackHighWaterMark(taskHandles[t]);

            if (hwm > 0xFFFF) hwm = 0xFFFF;

            s.stackFree[t] = (uint16_t)hwm;

            if (hwm < minStack) {
                minStack = (uint16_t)hwm;
                minStackTask = t;
            }
        }

        // ---------- Publish ----------
        portENTER_CRITICAL(&statsMux);
        systemStats = s;
        portEXIT_CRITICAL(&statsMux);

        // ---------- Fault evaluation (with hysteresis) ----------
        if (s.freeHeap < LOW_HEAP_SET_BYTES) {
            raiseFault(FaultCode::FAULT_LOW_MEMORY);
        }
        else if (s.freeHeap > LOW_HEAP_CLEAR_BYTES) {
            resolveFault(FaultCode::FAULT_LOW_MEMORY);
        }

        if (s.cpuValid) {

            if (cpuMax >= HIGH_CPU_SET_PCT) {
                if (++highCpuSeconds >= 3) raiseFault(FaultCode::FAULT_HIGH_CPU);
            }
            else if (cpuMax < HIGH_CPU_CLEAR_PCT) {
                highCpuSeconds = 0;
                resolveFault(FaultCode::FAULT_HIGH_CPU);
            }
        }

        if (minStackTask >= 0)
        {
            if (minStack < LOW_STACK_SET_BYTES) {

                if (!faultManager.isActive(FaultCode::FAULT_LOW_STACK)) {
                    logMsg("WARNING: low stack in %s (%u bytes free)\n",
                           taskNames[minStackTask], (unsigned)minStack);
                }

                raiseFault(FaultCode::FAULT_LOW_STACK);
            }
            else if (minStack >= LOW_STACK_CLEAR_BYTES) {
                resolveFault(FaultCode::FAULT_LOW_STACK);
            }
        }

        // ---------- Periodic report ----------
        if (verboseLogging && (++cycle % 5 == 0)) {
            printSystemReport(Serial);
        }

        monitorHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();
    }
}

// =================================
// TASK 6: UART TASK (Stage 12)
// =================================

void uartTask(void *parameter)
{
    esp_task_wdt_add(NULL);

    LineReader usbLine = {};
    LineReader uartLine = {};

    uint32_t cycle = 0;
    int consecutiveBad = 0;

    TickType_t lastWake = xTaskGetTickCount();

    while (true)
    {
        // ---- USB serial: commands ----
        while (Serial.available() > 0) {

            char c = (char)Serial.read();

            if (lineFeed(usbLine, c)) {
                processCommand(usbLine.buf, Serial);
            }
        }

        // ---- UART2: telemetry frames (loopback / peer) and commands ----
        while (Serial2.available() > 0) {

            char c = (char)Serial2.read();

            if (!lineFeed(uartLine, c)) continue;

            if (uartLine.buf[0] == '$') {

                if (validateTelemetryFrame(uartLine.buf)) {

                    uartRxFrames++;
                    consecutiveBad = 0;

                    resolveFault(FaultCode::FAULT_UART);
                }
                else {

                    uartRxChecksumErrors++;

                    logMsg("UART: checksum error in received frame\n");

                    if (++consecutiveBad >= 3) {
                        raiseFault(FaultCode::FAULT_UART);
                    }
                }
            }
            else {
                processCommand(uartLine.buf, Serial2);
            }
        }

        // ---- Telemetry every 200 ms ----
        if (++cycle % 10 == 0) {
            sendTelemetryFrame();
        }

        uartHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(20));
    }
}

// =================================
// TASK 7: CAN TASK (Stage 13)
// 10 ms loop: poll RX (diagnostics); 100 ms: collision frame;
// 500 ms: fault + health frames; 1 s: bus status check.
// =================================

void canTask(void *parameter)
{
    esp_task_wdt_add(NULL);

    uint32_t cycle = 0;
    uint8_t counter = 0;

    TickType_t lastWake = xTaskGetTickCount();

    while (true)
    {
        cycle++;

        canPollRx();

        if (cycle % 10 == 0) {
            canSend(buildCollisionFrame(counter));
        }

        if (cycle % 50 == 0) {
            canSend(buildFaultFrame(counter));
            canSend(buildHealthFrame(counter));
            counter++;
        }

        if (cycle % 100 == 0) {
            canCheckStatus();
        }

        canHeartbeat = xTaskGetTickCount();

        esp_task_wdt_reset();

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
    }
}

// =================================
// WATCHDOG INITIALIZATION
// =================================

void initializeWatchdog() {

    esp_task_wdt_config_t watchdogConfig = {};

    watchdogConfig.timeout_ms = 5000;
    watchdogConfig.idle_core_mask = (1 << portNUM_PROCESSORS) - 1;
    watchdogConfig.trigger_panic = true;

    esp_err_t result = esp_task_wdt_init(&watchdogConfig);

    // Handle watchdog already initialized
    if (result == ESP_ERR_INVALID_STATE) {
        result = esp_task_wdt_reconfigure(&watchdogConfig);
    }

    if (result != ESP_OK) {

        Serial.println("Watchdog initialization failed");

        while (true) {
            delay(1000);
        }
    }

    Serial.println("Watchdog initialized successfully");
}

// =================================
// SETUP
// =================================

BaseType_t createTask(TaskFunction_t fn, TaskId id, UBaseType_t priority)
{
    return xTaskCreate(fn, taskNames[id], 4096, NULL, priority, &taskHandles[id]);
}

void setup() {

    Serial.begin(115200);

    // RTOS resources first (logging needs the mutex)
    sensorQueue = xQueueCreate(1, sizeof(SensorData));
    displayQueue = xQueueCreate(1, sizeof(DisplayData));
    serialMutex = xSemaphoreCreateMutex();

    if (sensorQueue == NULL || displayQueue == NULL || serialMutex == NULL) {

        Serial.println("RTOS resource creation failed");

        while (true) {
            delay(1000);
        }
    }

    // Hardware
    sensor.begin();
    brake.begin();
    alerts.begin();
    dashboard.begin();

    Serial2.begin(UART2_BAUD, SERIAL_8N1, UART2_RX_PIN, UART2_TX_PIN);

    canInit();

    // Watchdog
    initializeWatchdog();

    // CPU monitor calibration (system is idle, tasks not started yet)
    calibrateCpuMonitor();

    // Tasks
    BaseType_t ok = pdPASS;

    ok &= createTask(sensorTask,        TASK_SENSOR,  2);
    ok &= createTask(controlTask,       TASK_CONTROL, 3);
    ok &= createTask(displayTask,       TASK_DISPLAY, 1);
    ok &= createTask(healthMonitorTask, TASK_HEALTH,  1);
    ok &= createTask(systemMonitorTask, TASK_MONITOR, 1);
    ok &= createTask(uartTask,          TASK_UART,    1);
    ok &= createTask(canTask,           TASK_CAN,     2);

    if (ok != pdPASS) {

        Serial.println("Task creation failed");

        while (true) {
            delay(1000);
        }
    }

    logMsg("ADAS FreeRTOS System Started (type HELP for commands)\n");
}

// =================================
// LOOP
// =================================

void loop() {

    vTaskDelay(portMAX_DELAY);
}