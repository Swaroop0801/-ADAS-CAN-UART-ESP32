// ============================================================================
//  comms.h - CAN bus + diagnostics (Stage 13), UART + console (Stage 12)
// ============================================================================
#pragma once

#include "config.h"
#include "modules.h"

// =================================
// CAN BUS (Stage 13)
// =================================

#define CAN_ID_COLLISION 0x100   // distance / state / mode
#define CAN_ID_FAULTS    0x101   // fault masks / counts
#define CAN_ID_HEALTH    0x102   // CPU / heap
#define CAN_ID_DIAG_REQ  0x7DF   // diagnostic request  (functional)
#define CAN_ID_DIAG_RESP 0x7E8   // diagnostic response

static void putU16(uint8_t* d, int i, uint16_t v)
{
    d[i] = (uint8_t)(v >> 8);
    d[i + 1] = (uint8_t)(v & 0xFF);
}

// byte 7 = XOR of bytes 0..6 (simple end-to-end protection for cyclic frames)
static void sealFrame(CanFrame& f)
{
    uint8_t x = 0;
    for (int i = 0; i < 7; i++) x ^= f.data[i];
    f.data[7] = x;
}

static uint16_t distToU16(float cm)
{
    if (cm < 0) return 0xFFFF;
    float v = cm * 10.0f;               // 0.1 cm resolution
    if (v > 6000.0f) v = 6000.0f;
    return (uint16_t)v;
}

void formatFrame(char* out, size_t size, const char* dir, const CanFrame& f)
{
    int n = snprintf(out, size, "can0 %s %03lX [%u]", dir, (unsigned long)f.id, (unsigned)f.dlc);

    for (int i = 0; i < f.dlc && n < (int)size - 4; i++) {
        n += snprintf(out + n, size - n, " %02X", f.data[i]);
    }
}

void canLogFrame(const char* dir, const CanFrame& f)
{
    char line[96];
    formatFrame(line, sizeof(line), dir, f);
    logMsg("%s\n", line);
}

bool canSend(const CanFrame& f)
{
#if CAN_USE_HARDWARE
    if (canHwReady) {

        twai_message_t m = {};
        m.identifier = f.id;
        m.data_length_code = f.dlc;
        memcpy(m.data, f.data, f.dlc);

        if (twai_transmit(&m, pdMS_TO_TICKS(10)) == ESP_OK) {
            canTxOk++;
            canConsecutiveTxFail = 0;
            if (canLogEnabled) canLogFrame("TX", f);
            return true;
        }

        canTxFail++;

        if (++canConsecutiveTxFail >= 10) {
            raiseFault(FaultCode::FAULT_CAN);
        }

        return false;
    }

    canTxFail++;
    return false;
#else
    // Virtual bus: frames are only logged (candump style)
    canTxOk++;
    if (canLogEnabled) canLogFrame("TX", f);
    return true;
#endif
}

CanFrame buildCollisionFrame(uint8_t counter)
{
    Telemetry t = getTelemetry();

    CanFrame f = {};
    f.id = CAN_ID_COLLISION;
    f.dlc = 8;

    putU16(f.data, 0, distToU16(t.distance));
    f.data[2] = (uint8_t)t.state;
    f.data[3] = (uint8_t)faultManager.getMode();
    putU16(f.data, 4, distToU16(t.rawDistance));
    f.data[6] = counter;
    sealFrame(f);

    return f;
}

CanFrame buildFaultFrame(uint8_t counter)
{
    CanFrame f = {};
    f.id = CAN_ID_FAULTS;
    f.dlc = 8;

    putU16(f.data, 0, faultManager.getActiveMask());
    putU16(f.data, 2, faultManager.getStoredMask());
    f.data[4] = faultManager.getActiveCount();
    f.data[5] = (uint8_t)faultManager.getHighestSeverity();
    f.data[6] = counter;
    sealFrame(f);

    return f;
}

CanFrame buildHealthFrame(uint8_t counter)
{
    SystemStats s = getStats();

    CanFrame f = {};
    f.id = CAN_ID_HEALTH;
    f.dlc = 8;

    f.data[0] = s.cpuValid ? s.cpuMax : 255;
    f.data[1] = s.appLoad;
    putU16(f.data, 2, (uint16_t)(s.freeHeap / 1024));
    putU16(f.data, 4, (uint16_t)(s.minFreeHeap / 1024));
    f.data[6] = counter;
    sealFrame(f);

    return f;
}

// ---- Diagnostics (OBD-II style) ----
// Request  (0x7DF): [len, service, pid]
// Response (0x7E8): [len, service+0x40, ...]   or  [3, 0x7F, service, NRC]
//   0x01 PID: 01 distance(0.1cm,u16) 02 state 03 mode 04 cpu% 05 heap(KB,u16) 06 active faults
//   0x03    : read stored DTCs  -> [len, 0x43, total, dtc1.. up to 5]   (DTC = fault code number)
//   0x04    : clear stored DTCs -> [2, 0x44, cleared]

void handleDiagRequest(const CanFrame& req)
{
    if (req.id != CAN_ID_DIAG_REQ || req.dlc < 2) return;

    canDiagRequests++;

    uint8_t svc = req.data[1];
    uint8_t pid = (req.dlc > 2) ? req.data[2] : 0;

    CanFrame r = {};
    r.id = CAN_ID_DIAG_RESP;

    uint8_t n = 0;           // bytes used in response (including length byte)
    uint8_t nrc = 0;         // negative response code (0 = positive)

    switch (svc) {

        case 0x01: {

            Telemetry t = getTelemetry();
            SystemStats s = getStats();

            r.data[1] = 0x41;
            r.data[2] = pid;
            n = 3;

            switch (pid) {
                case 0x01: putU16(r.data, 3, distToU16(t.distance)); n = 5; break;
                case 0x02: r.data[3] = (uint8_t)t.state; n = 4; break;
                case 0x03: r.data[3] = (uint8_t)faultManager.getMode(); n = 4; break;
                case 0x04: r.data[3] = s.cpuValid ? s.cpuMax : 255; n = 4; break;
                case 0x05: putU16(r.data, 3, (uint16_t)(s.freeHeap / 1024)); n = 5; break;
                case 0x06: r.data[3] = faultManager.getActiveCount(); n = 4; break;
                default:   nrc = 0x12; break;   // sub-function not supported
            }
            break;
        }

        case 0x03: {

            uint16_t stored = faultManager.getStoredMask();

            r.data[1] = 0x43;
            r.data[2] = (uint8_t)__builtin_popcount(stored);
            n = 3;

            for (size_t i = 1; i < FAULT_TABLE_SIZE && n < 8; i++) {
                if (stored & (1u << i)) r.data[n++] = (uint8_t)i;
            }
            break;
        }

        case 0x04:

            r.data[1] = 0x44;
            r.data[2] = faultManager.clearStored();
            n = 3;
            break;

        default:
            nrc = 0x11;   // service not supported
            break;
    }

    if (nrc != 0) {
        r.data[1] = 0x7F;
        r.data[2] = svc;
        r.data[3] = nrc;
        n = 4;
    }

    r.dlc = n;
    r.data[0] = n - 1;

    canSend(r);

    char line[96];
    formatFrame(line, sizeof(line), "TX", r);
    logMsg("CAN DIAG request svc=%02X pid=%02X -> %s\n", svc, pid, line);
}

void canInit()
{
#if CAN_USE_HARDWARE
    twai_mode_t mode = CAN_BENCH_NO_ACK ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL;

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, mode);
    g.tx_queue_len = 10;
    g.rx_queue_len = 10;

    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g, &t, &f) == ESP_OK) {

        if (twai_start() == ESP_OK) {
            canHwReady = true;
            logMsg("CAN: TWAI started (500 kbit/s, %s)\n",
                   CAN_BENCH_NO_ACK ? "no-ack bench mode" : "normal mode");
            return;
        }

        twai_driver_uninstall();
    }

    canHwReady = false;
    raiseFault(FaultCode::FAULT_CAN);
    logMsg("CAN: TWAI initialisation FAILED\n");
#else
    canHwReady = false;
    logMsg("CAN: virtual bus (CAN_USE_HARDWARE = 0). Use CANLOG ON and DIAG commands.\n");
#endif
}

void canPollRx()
{
#if CAN_USE_HARDWARE
    if (!canHwReady) return;

    twai_message_t m;

    while (twai_receive(&m, 0) == ESP_OK) {

        canRxCount++;

        if (m.rtr || m.extd) continue;

        CanFrame f = {};
        f.id = m.identifier;
        f.dlc = (m.data_length_code > 8) ? 8 : m.data_length_code;
        memcpy(f.data, m.data, f.dlc);

        if (canLogEnabled) canLogFrame("RX", f);

        handleDiagRequest(f);
    }
#endif
}

void canCheckStatus()
{
#if CAN_USE_HARDWARE
    if (!canHwReady) return;

    twai_status_info_t s;

    if (twai_get_status_info(&s) != ESP_OK) return;

    if (s.state == TWAI_STATE_BUS_OFF) {

        canBusOffCount++;
        raiseFault(FaultCode::FAULT_CAN);
        twai_initiate_recovery();
    }
    else if (s.state == TWAI_STATE_STOPPED) {

        twai_start();
    }
    else if (s.state == TWAI_STATE_RUNNING && canConsecutiveTxFail == 0) {

        resolveFault(FaultCode::FAULT_CAN);
    }
#endif
}

void printCanReport(Stream& out)
{
    replyTo(out, "--- CAN --- %s, logging %s\n",
            CAN_USE_HARDWARE ? (canHwReady ? "hardware OK" : "hardware FAILED") : "virtual bus",
            canLogEnabled ? "ON" : "OFF");

    replyTo(out, "TX ok=%lu fail=%lu | RX=%lu | diag requests=%lu | bus-off=%lu\n",
            (unsigned long)canTxOk, (unsigned long)canTxFail, (unsigned long)canRxCount,
            (unsigned long)canDiagRequests, (unsigned long)canBusOffCount);
}

// =================================
// UART PROTOCOL (Stage 12)
//
// Telemetry (Serial2, every 200 ms), NMEA-style checksum (XOR of the text
// between '$' and '*'):
//   $ADAS,seq,raw_cm,filtered_cm,state,mode,faultmask_hex,cpu%,heapKB,uptime_s*HH
//   state: 0 SAFE 1 WARNING 2 DANGER 3 CRITICAL 4 SENSOR_FAULT
//   mode : 0 NORMAL 1 DEGRADED 2 SAFE_STATE        cpu 255 = n/a
//
// Commands (text lines, USB serial or Serial2): see HELP
// =================================

// Returns true when a complete line is available in lr.buf
bool lineFeed(LineReader& lr, char c)
{
    if (c == '\r' || c == '\n') {

        if (lr.len == 0 && !lr.overflow) return false;

        bool ok = !lr.overflow;

        lr.buf[lr.len] = 0;
        lr.len = 0;
        lr.overflow = false;

        if (!ok) {
            uartRxOverflows++;
            return false;
        }

        return true;
    }

    if (lr.len < sizeof(lr.buf) - 1) {
        lr.buf[lr.len++] = c;
    }
    else {
        lr.overflow = true;
    }

    return false;
}

bool validateTelemetryFrame(const char* line)
{
    const char* star = strchr(line, '*');

    if (line[0] != '$' || star == NULL) return false;

    uint8_t cs = 0;

    for (const char* p = line + 1; p < star; ++p) {
        cs ^= (uint8_t)*p;
    }

    char* endp = NULL;
    unsigned long rx = strtoul(star + 1, &endp, 16);

    return (endp != star + 1) && (rx == cs);
}

void sendTelemetryFrame()
{
    static uint32_t seq = 0;

    Telemetry t = getTelemetry();
    SystemStats s = getStats();

    char body[128];

    int n = snprintf(body, sizeof(body), "ADAS,%lu,%.1f,%.1f,%d,%d,%04X,%u,%lu,%lu",
                     (unsigned long)seq++, t.rawDistance, t.distance,
                     (int)t.state, (int)faultManager.getMode(),
                     (unsigned)faultManager.getActiveMask(),
                     (unsigned)(s.cpuValid ? s.cpuMax : 255),
                     (unsigned long)(s.freeHeap / 1024),
                     (unsigned long)s.uptimeS);

    uint8_t cs = 0;
    for (int i = 0; i < n; i++) cs ^= (uint8_t)body[i];

    char frame[160];
    snprintf(frame, sizeof(frame), "$%s*%02X\r\n", body, cs);

    Serial2.print(frame);
    uartTxFrames++;
}

void printStatus(Stream& out)
{
    Telemetry t = getTelemetry();

    replyTo(out, "--- STATUS ---\n");
    replyTo(out, "Distance raw=%.1f filtered=%.1f cm | State=%s | Mode=%s\n",
            t.rawDistance, t.distance, stateName(t.state), getModeName(faultManager.getMode()));
    replyTo(out, "Active faults=%u mask=0x%04X | sensor errors=%d\n",
            (unsigned)faultManager.getActiveCount(), (unsigned)faultManager.getActiveMask(),
            totalSensorErrors);
    replyTo(out, "UART tx=%lu rx_ok=%lu rx_bad=%lu overflow=%lu cmds=%lu\n",
            (unsigned long)uartTxFrames, (unsigned long)uartRxFrames,
            (unsigned long)uartRxChecksumErrors, (unsigned long)uartRxOverflows,
            (unsigned long)uartRxCommands);
}

void processCommand(char* line, Stream& out)
{
    while (*line == ' ') line++;

    if (*line == 0) return;

    uartRxCommands++;

    for (char* p = line; *p; ++p) {
        *p = (char)toupper((unsigned char)*p);
    }

    char* save = NULL;
    char* cmd = strtok_r(line, " ", &save);
    char* a1 = strtok_r(NULL, " ", &save);
    char* a2 = strtok_r(NULL, " ", &save);

    if (cmd == NULL) return;

    if (!strcmp(cmd, "HELP")) {

        replyTo(out, "Commands: HELP STATUS FAULTS CLEARFAULTS PERF SYS CAN\n"
                     "          CANLOG ON|OFF  DIAG <svc hex> [pid hex]\n"
                     "          INJECT <fault#>  RELEASE <fault#>  VERBOSE  QUIET\n");
    }
    else if (!strcmp(cmd, "STATUS")) {
        printStatus(out);
    }
    else if (!strcmp(cmd, "FAULTS")) {
        printFaultTable(out);
    }
    else if (!strcmp(cmd, "CLEARFAULTS")) {
        replyTo(out, "Cleared %u stored fault(s) (active faults remain)\n",
                (unsigned)faultManager.clearStored());
    }
    else if (!strcmp(cmd, "PERF")) {
        printPerformanceReport(out);
    }
    else if (!strcmp(cmd, "SYS")) {
        printSystemReport(out);
    }
    else if (!strcmp(cmd, "CAN")) {
        printCanReport(out);
    }
    else if (!strcmp(cmd, "CANLOG")) {

        if (a1 && !strcmp(a1, "ON"))       canLogEnabled = true;
        else if (a1 && !strcmp(a1, "OFF")) canLogEnabled = false;

        replyTo(out, "CAN logging %s\n", canLogEnabled ? "ON" : "OFF");
    }
    else if (!strcmp(cmd, "DIAG")) {

        if (!a1) {
            replyTo(out, "Usage: DIAG <service hex> [pid hex]   e.g. DIAG 01 01 | DIAG 03 | DIAG 04\n");
            return;
        }

        CanFrame req = {};
        req.id = CAN_ID_DIAG_REQ;
        req.dlc = a2 ? 3 : 2;
        req.data[0] = req.dlc - 1;
        req.data[1] = (uint8_t)strtoul(a1, NULL, 16);
        req.data[2] = a2 ? (uint8_t)strtoul(a2, NULL, 16) : 0;

        handleDiagRequest(req);   // response is printed on the USB serial log
    }
    else if (!strcmp(cmd, "INJECT") || !strcmp(cmd, "RELEASE")) {

        unsigned long n = a1 ? strtoul(a1, NULL, 10) : 0;

        if (n == 0 || n >= FAULT_TABLE_SIZE) {
            replyTo(out, "Usage: %s <1..%u>\n", cmd, (unsigned)(FAULT_TABLE_SIZE - 1));
            return;
        }

        if (!strcmp(cmd, "INJECT")) raiseFault(static_cast<FaultCode>(n));
        else                        resolveFault(static_cast<FaultCode>(n));
    }
    else if (!strcmp(cmd, "VERBOSE")) {
        verboseLogging = true;
        replyTo(out, "Verbose logging ON\n");
    }
    else if (!strcmp(cmd, "QUIET")) {
        verboseLogging = false;
        replyTo(out, "Verbose logging OFF\n");
    }
    else {
        replyTo(out, "Unknown command '%s' (type HELP)\n", cmd);
    }
}