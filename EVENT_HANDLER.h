#pragma once
#include <ArduinoJson.h>   // StaticJsonDocument used in handleMqttMessage
#include <time.h>          // time_t, time(), localtime_r(), struct tm

// =============================================================================
// EVENT_HANDLER.h
//
// Demand-response event lifecycle management.
//
// This file owns:
//   • Learn-mode state (_learnMode / _learnModeStart)
//   • ESP internal RTC status helper (_rtc_print_status)
//   • Incoming MQTT message handler (handleMqttMessage)
//   • Event status publish helper (_publishStatusEvent)
//   • Core event evaluation + IR TX engine (_evaluateAndExecuteEvent)
//
// NOTE: CurrentEvent struct + static CurrentEvent currentEvent are defined in
// MQTT.h (before _appendEventStatus) so they are already in scope when this
// file is #include'd at the bottom of MQTT.h.
//
// Included at the BOTTOM of MQTT.h — after mqtt, TOPIC_*, MQTT_BUFFER_SIZE,
// FW_VERSION, and all publish-helper functions are already defined, so this
// file can call mqtt.publish(), _getNTPTime(), _parseIso8601(), etc. freely.
//
// External symbols used here (defined before this file is reached):
//   mqtt, TOPIC_STATUS, MQTT_BUFFER_SIZE, FW_VERSION — MQTT.h
//   NTP_GMT_OFFSET_SEC, _getNTPTime(), _parseIso8601() — NTP_HANDLER.h
//   nvs_uid, nvs_wake_sec, nvs_resync_every,
//     nvs_save_admin, nvs_save_last_uid,
//     nvs_save_resync_every, WIFI_RESYNC_MAX   — NVS_CONFIG.h
//   Ac_Remote, Smart_Ac_Remote, lastProcessedCmdUID — extern (MQTT.h)
//   acMode, acPower, Handle_AC() — IR_TRANSMITTER.h / .ino
//   timerStop(), timeout_timer, IR_RECV_PIN — IR_RECEIVER.h
//   resume_capture(), gpio_edge_isr — IR_RECEIVER.h
//   _otaTriggered — static bool (MQTT.h)
// =============================================================================

// =============================================================================
// Learn-mode state
// =============================================================================
#define LEARN_TIMEOUT_MS (5UL * 60UL * 1000UL)   // 5 minutes

static bool          _learnMode      = false;
static unsigned long _learnModeStart = 0;

// NOTE: CurrentEvent struct + static CurrentEvent currentEvent are defined in
// MQTT.h (before _appendEventStatus), so they are already in scope here.
// Do NOT redefine them in this file.

// =============================================================================
// Smart event decision engine
//
// Only active when gEventMode == EVENT_SMART.
// Evaluates two evidence streams — last IR command and ambient temperature
// trend — and decides whether transmitting the event setpoint would reduce
// AC load (allow) or risk increasing it (reject).
//
// Layered architecture:
//   Layer 0  Prerequisites    (RTC validity, guard flags)
//   Layer 1  Hard blocks      (bypass scorer — score = -100, hardBlocked)
//   Layer 2  Fast accepts     (bypass scorer — score = +100/90)
//   Layer 3  Weighted score   (IR + ambient, tier-weighted)
//   Layer 4  Default policy   (no data at all → reject)
// =============================================================================

// ── Tunable config constants ──────────────────────────────────────────────────
static constexpr uint32_t IR_FRESH_SEC             = 300;   // 0–5 min  → fresh tier
static constexpr uint32_t IR_RECENT_SEC            = 1800;  // 5–30 min → recent tier
static constexpr float    AMBIENT_TREND_DEADBAND_C = 0.5f;  // min total °C change across window to classify trend
static constexpr float    AMBIENT_MARGIN_C         = 1.0f;  // dead-band around event setpoint
static constexpr int      FRESH_IR_WEIGHT          = 70;    // IR weight when fresh
static constexpr int      RECENT_IR_WEIGHT         = 50;    // IR weight when recent
static constexpr int      STALE_IR_WEIGHT          = 30;    // IR weight when stale
static constexpr int      DECISION_ACCEPT_THRESHOLD = 20;   // combined score to accept

// ── AmbientSignal — trend derived from trendBuf[] via linear regression ───────
struct AmbientSignal {
    enum Trend : uint8_t { TREND_RISING, TREND_FALLING, TREND_STABLE, TREND_INVALID };
    Trend trend       = TREND_INVALID;
    float rate        = 0.0f;    // °C/min derived from regression slope; negative = cooling
    float currentTemp = 0.0f;    // most recent valid sample in trendBuf
    bool  valid       = false;
};

// _classifyAmbient — compute ambient temperature trend using linear regression
// over the dedicated trendBuf[] circular buffer (TREND_BUF_SIZE = 10 samples).
//
// Why regression instead of first-vs-last:
//   All N samples contribute to the slope — a single noisy reading at either
//   endpoint cannot corrupt the result. The slope is the best-fit line across
//   the entire available window, smoothing out sensor noise naturally.
//
// Deadband applied to trendChange (total predicted °C across window), not to
// the raw slope. This makes the threshold independent of buffer size and wake
// interval, and directly comparable to sensor accuracy (SHT20 ±0.3°C).
// AMBIENT_TREND_DEADBAND_C = 0.5°C gives 0.2°C margin above the noise floor.
//
// Returns TREND_INVALID (valid=false) when fewer than 3 samples exist — the
// decision gate treats this as "no ambient data" and falls back to IR evidence.
static AmbientSignal _classifyAmbient() {
    AmbientSignal out;

    // Need at least 3 samples for regression to be meaningful
    int available = (trendCount < TREND_BUF_SIZE) ? trendCount : TREND_BUF_SIZE;
    if (available < 3) {
        DBG_printf("[GATE][AMB] trendCount=%d — need >=3 samples for regression → ambient INVALID\n",
                   trendCount);
        return out;
    }

    // Oldest sample index in the ring
    int startIdx = (trendCount >= TREND_BUF_SIZE)
                   ? (trendCount % TREND_BUF_SIZE)  // ring is full — oldest at wrap point
                   : 0;                              // ring not yet full — oldest at 0

    // Linear regression accumulators
    // x = sample index (0 = oldest, available-1 = newest)
    // y = temperature value at that chronological position
    float sumX = 0.0f, sumY = 0.0f, sumXX = 0.0f, sumXY = 0.0f;

    for (int i = 0; i < available; i++) {
        int   bufIdx = (startIdx + i) % TREND_BUF_SIZE;
        float x      = (float)i;
        float y      = trendBuf[bufIdx];
        sumX  += x;
        sumY  += y;
        sumXX += x * x;
        sumXY += x * y;
    }

    // Denominator is zero only when all x are identical — impossible with
    // available >= 3 and x = 0,1,2,... but guard kept for safety.
    float denom = ((float)available * sumXX) - (sumX * sumX);
    if (denom == 0.0f) return out;

    // Slope in °C per sample (one sample = nvs_wake_sec seconds apart)
    float slope = (((float)available * sumXY) - (sumX * sumY)) / denom;

    // Total predicted temperature change across the full available window
    float trendChange = slope * (float)(available - 1);

    // Rate in °C/min — used by the ambient scoring logic in _evaluateEventDecision()
    float sampleIntervalMin = (float)nvs_wake_sec / 60.0f;
    out.rate        = (sampleIntervalMin > 0.0f) ? (slope / sampleIntervalMin) : 0.0f;

    // Most recent sample is current temperature
    out.currentTemp = trendBuf[(startIdx + available - 1) % TREND_BUF_SIZE];

    // Classify using deadband on total change — not raw slope
    if      (trendChange >  AMBIENT_TREND_DEADBAND_C) out.trend = AmbientSignal::TREND_RISING;
    else if (trendChange < -AMBIENT_TREND_DEADBAND_C) out.trend = AmbientSignal::TREND_FALLING;
    else                                               out.trend = AmbientSignal::TREND_STABLE;

    {
        const char* _tl = (out.trend == AmbientSignal::TREND_RISING)  ? "RISING"
                        : (out.trend == AmbientSignal::TREND_FALLING) ? "FALLING"
                        :                                               "STABLE";
        DBG_printf("[GATE][AMB] Regression: samples=%d  slope=%.4f°C/sample"
                   "  trendChange=%.3f°C (deadband ±%.1f°C)"
                   "  rate=%.3f°C/min  currentTemp=%.1f°C → trend=%s\n",
                   available, slope, trendChange, AMBIENT_TREND_DEADBAND_C,
                   out.rate, out.currentTemp, _tl);
    }
    out.valid = true;
    return out;
}

// ── EventDecision — return type of _evaluateEventDecision() ──────────────────
struct EventDecision {
    bool        allow;
    int         score;
    const char* reason;
    int         irW;    // IR weight used (for diagnostics)
    int         ambW;   // ambient weight used (for diagnostics)
};

static EventDecision _evaluateEventDecision(time_t nowEpoch) {
    const uint8_t esp = currentEvent.setPoint;   // event setpoint (°C)

    // Reset diagnostic struct — prevents stale values from a previous evaluation
    // leaking into the JSON when an early-exit path does not touch every field.
    _lastDecDiag = { "none", "NONE", -1, 0, 0, false, 0.0f, "N/A", 0.0f, "N/A" };

    // ── IR freshness tier ─────────────────────────────────────────────────────
    bool rtcValid = (nowEpoch > 1000000000L);
    bool irValid  = Ac_Remote.valid;
    bool irFresh  = false, irRecent = false;
    if (irValid && rtcValid && Ac_Remote.epochTime > 0) {
        time_t age = nowEpoch - Ac_Remote.epochTime;
        irFresh  = (age < (time_t)IR_FRESH_SEC);
        irRecent = (!irFresh && age < (time_t)IR_RECENT_SEC);
    }
    // If RTC is not synced, all IR is treated as stale — conservative default
    {
        long _age = (irValid && rtcValid && Ac_Remote.epochTime > 0)
                    ? (long)(nowEpoch - Ac_Remote.epochTime) : -1L;
        const char* _tier = irFresh ? "FRESH(<300s)"
                          : irRecent ? "RECENT(300-1800s)"
                          : irValid  ? "STALE(>1800s)"
                          :            "NONE(no IR)";
        int _irW = irFresh ? FRESH_IR_WEIGHT : irRecent ? RECENT_IR_WEIGHT
                 : irValid ? STALE_IR_WEIGHT : 0;
        DBG_printf("[GATE][IR] valid=%d  power=%s  temp=%d  age=%lds"
                   " → tier=%s  irW=%d  ambW=%d\n",
                   irValid,
                   irValid ? Ac_Remote.power.c_str() : "N/A",
                   irValid ? (int)Ac_Remote.temp : 0,
                   _age, _tier, _irW, 100 - _irW);
        _lastDecDiag.irTier   = _tier;
        _lastDecDiag.irAgeSec = _age;
    }

    // ── Layer 1: Hard blocks (score -100, hardBlocked flag set, no retry) ─────
    // HB1: User recently turned AC OFF — do not turn it back on
    if (irFresh && Ac_Remote.power == "OFF") {
        DBG_printf("[GATE] HB1 BLOCK → reject_recent_off\n"
                   "         reason : fresh IR (age<300s) shows power=OFF\n"
                   "         action : sending event would turn AC back ON — increases load\n");
        _lastDecDiag.layer = "HB1";
        return { false, -100, "reject_recent_off", 0, 0 };
    }

    // HB2: Fresh IR says AC is already AT or ABOVE event setpoint.
    // Sending event setpoint would lower the setpoint and increase compressor load.
    if (irFresh && Ac_Remote.power == "ON" && Ac_Remote.temp >= esp) {
        DBG_printf("[GATE] HB2 BLOCK → reject_fresh_ir_above_event_setpoint\n"
                   "         reason : fresh IR (age<300s) power=ON  AC_temp=%d >= event_sp=%d\n"
                   "         action : sending event_sp would LOWER setpoint, forcing more compressor work\n",
                   Ac_Remote.temp, esp);
        _lastDecDiag.layer = "HB2";
        return { false, -100, "reject_fresh_ir_above_event_setpoint", 0, 0 };
    }

    // HB3: Heating mode — load direction is inverted; block until explicitly supported
    if (irValid && Ac_Remote.mode == "heat") {
        DBG_printf("[GATE] HB3 BLOCK → reject_heating_mode_unsupported\n"
                   "         reason : AC mode=%s — in heating mode raising setpoint increases load\n"
                   "         action : cooling-only scoring logic does not apply here\n",
                   Ac_Remote.mode.c_str());
        _lastDecDiag.layer = "HB3";
        return { false, -100, "reject_heating_mode_unsupported", 0, 0 };
    }

    // ── Layer 2: Fast accepts (bypass scorer — result is unambiguous) ──────────
    // FA1: Fresh IR + AC ON + user setpoint already below event setpoint.
    // Sending event setpoint RAISES the AC setpoint → compressor runs less → load drops.
    if (irFresh && Ac_Remote.power == "ON" && Ac_Remote.temp < esp) {
        DBG_printf("[GATE] FA1 ACCEPT → accept_fresh_ir_load_reduction_confirmed\n"
                   "         reason : fresh IR (age<300s) power=ON  AC_temp=%d < event_sp=%d\n"
                   "         action : raising setpoint %d→%d reduces compressor load (confirmed)\n",
                   Ac_Remote.temp, esp, Ac_Remote.temp, esp);
        _lastDecDiag.layer   = "FA1";
        _lastDecDiag.irScore = 100;
        return { true, 100, "accept_fresh_ir_load_reduction_confirmed", 100, 0 };
    }

    // ── Classify ambient ──────────────────────────────────────────────────────
    AmbientSignal amb = _classifyAmbient();

    // Populate ambient diagnostic fields — available to all paths from here on.
    _lastDecDiag.ambValid = amb.valid;
    if (amb.valid) {
        _lastDecDiag.ambTemp  = amb.currentTemp;
        _lastDecDiag.ambRate  = amb.rate;
        _lastDecDiag.ambTrend = (amb.trend == AmbientSignal::TREND_RISING)  ? "RISING"
                              : (amb.trend == AmbientSignal::TREND_FALLING) ? "FALLING"
                              :                                               "STABLE";
    }

    // FA2: Room already below event setpoint — ADR target is naturally achieved.
    // No IR transmission needed; mark as allowed so onSent=true is set (no restore needed).
    if (amb.valid && amb.currentTemp < (esp - AMBIENT_MARGIN_C)) {
        DBG_printf("[GATE] FA2 ACCEPT → accept_ambient_target_already_met\n"
                   "         reason : currentTemp=%.1f°C < (event_sp=%d - margin=%.1f) = %.1f°C\n"
                   "         action : ADR target already met — room is cool enough without IR\n",
                   amb.currentTemp, esp, AMBIENT_MARGIN_C, (float)esp - AMBIENT_MARGIN_C);
        _lastDecDiag.layer    = "FA2";
        _lastDecDiag.ambScore = 90;
        _lastDecDiag.ambZone  = "BELOW_SP";
        return { true, 90, "accept_ambient_target_already_met", 0, 100 };
    }

    // ── Layer 3: Weighted scored decision ─────────────────────────────────────
    int irW  = irFresh  ? FRESH_IR_WEIGHT
             : irRecent ? RECENT_IR_WEIGHT
             : irValid  ? STALE_IR_WEIGHT : 0;
    int ambW = 100 - irW;

    // IR evidence: -80 (bad) / 0 (unknown) / +80 (good)
    int irScore = 0;
    if (irValid) {
        if      (Ac_Remote.power == "OFF")                             irScore = -80;
        else if (Ac_Remote.power == "ON" && Ac_Remote.temp >= esp)    irScore = -80;
        else if (Ac_Remote.power == "ON" && Ac_Remote.temp <  esp)    irScore = +80;
        // power == "" → irScore stays 0 (unknown power state)
    }
    {
        const char* _irR = !irValid                                              ? "no IR data"
                         : (Ac_Remote.power == "OFF")                           ? "AC OFF → would turn on"
                         : (Ac_Remote.power == "ON" && Ac_Remote.temp >= esp)   ? "AC ON but temp>=event_sp → would increase load"
                         : (Ac_Remote.power == "ON" && Ac_Remote.temp <  esp)   ? "AC ON, temp<event_sp → load reduction confirmed"
                         :                                                         "power unknown";
        DBG_printf("[GATE][SCORE] IR:   irW=%3d  irScore=%4d  (%s)\n",
                   irW, irScore, _irR);
        _lastDecDiag.irScore = irScore;
    }

    // Ambient evidence: graduated by direction and rate
    int ambScore = 0;
    if (amb.valid) {
        bool above = (amb.currentTemp > esp + AMBIENT_MARGIN_C);
        bool below = (amb.currentTemp < esp - AMBIENT_MARGIN_C);
        if (above) {
            // Room above event setpoint — direction tells us if AC is likely ON
            if      (amb.trend == AmbientSignal::TREND_FALLING && amb.rate < -0.5f) ambScore = +80;
            else if (amb.trend == AmbientSignal::TREND_FALLING)                     ambScore = +40;
            else if (amb.trend == AmbientSignal::TREND_STABLE)                      ambScore = -20;
            else  /* TREND_RISING */  ambScore = (amb.rate > 0.5f) ? -80 : -50;
        } else if (below) {
            // Room already below event setpoint — mild positive (handled as fast-path above
            // when margin is met, otherwise small nudge here)
            ambScore = +30;
        } else {
            // AT event setpoint — small signals
            if      (amb.trend == AmbientSignal::TREND_FALLING) ambScore = +30;
            else if (amb.trend == AmbientSignal::TREND_RISING)  ambScore = -20;
            else                                                ambScore = +10;
        }
        const char* _zone  = above ? "ABOVE_SP" : below ? "BELOW_SP" : "AT_SP";
        const char* _trend = (amb.trend == AmbientSignal::TREND_FALLING) ? "FALLING"
                           : (amb.trend == AmbientSignal::TREND_RISING)  ? "RISING"
                           :                                               "STABLE";
        DBG_printf("[GATE][SCORE] AMB: ambW=%3d  ambScore=%4d"
                   "  temp=%.1f°C  zone=%s  trend=%s  rate=%.3f°C/min\n",
                   ambW, ambScore, amb.currentTemp, _zone, _trend, amb.rate);
        _lastDecDiag.ambScore = ambScore;
        _lastDecDiag.ambZone  = _zone;
    } else {
        DBG_printf("[GATE][SCORE] AMB: ambW=%3d  ambScore=   0  (ambient INVALID — no contribution)\n",
                   ambW);
    }
    _lastDecDiag.layer = "L3";

    // ── Layer 4: No data at all → conservative reject ─────────────────────────
    if (!irValid && !amb.valid) {
        DBG_printf("[GATE] Layer4 BLOCK → reject_no_data_default_policy\n"
                   "         reason : irValid=false  amb.valid=false\n"
                   "         action : no evidence available — conservative reject\n");
        _lastDecDiag.layer = "L4";
        return { false, 0, "reject_no_data_default_policy", irW, ambW };
    }

    // Weighted combined score (integer arithmetic, avoids float)
    int score  = (irScore * irW + ambScore * ambW) / 100;
    bool allow = (score >= DECISION_ACCEPT_THRESHOLD);
    const char* reason = allow
        ? ((irW >= ambW) ? "accept_ir_weighted"      : "accept_ambient_weighted")
        : ((irW >= ambW) ? "reject_ir_weighted_risk" : "reject_ambient_weighted_risk");
    DBG_printf("[GATE] FINAL: (%d×%d + %d×%d)/100 = %d  threshold=%d → %s  reason=%s\n",
               irScore, irW, ambScore, ambW, score,
               DECISION_ACCEPT_THRESHOLD,
               allow ? "ALLOW" : "REJECT",
               reason);
    return { allow, score, reason, irW, ambW };
}

// _lastDecInfo is defined in MQTT.h (before _publishEventStatus) so both
// _publishEventStatus() and the gate below can read/write the same instance.

// =============================================================================
// ESP internal RTC status helper
//
// Prints the current RTC time (or a NOT-SYNCED warning) to the debug port.
// Called at the start of every timer wake in battery_mode_report_cycle() so
// the serial log always shows the RTC state before any event evaluation.
// Uses time(nullptr) — reads the ESP software RTC, set by _ntpSync() and
// preserved across light-sleep wakes automatically by the IDF.
// =============================================================================
static void _rtc_print_status() {
    time_t rtcNow = time(nullptr);
    if (rtcNow > 1000000000L) {
        struct tm ti;
        localtime_r(&rtcNow, &ti);
        char buf[24];
        strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &ti);
        DBG_printf("[RTC] epoch=%ld  local=%s IST\n", (long)rtcNow, buf);
    } else {
        DBG_printf("[RTC] epoch=%ld  NOT SYNCED — event timing unreliable!\n",
                   (long)rtcNow);
    }
}

// =============================================================================
// _getNextEventBoundarySec — seconds until next event boundary (start or end).
//
// Returns the gap in seconds to the next relevant boundary so enter_light_sleep()
// can shorten the timer. Returns 0 when no adjustment is needed (no event, event
// fully handled, or RTC not synced).
// =============================================================================
static uint32_t _getNextEventBoundarySec() {
    if (!currentEvent.valid) return 0;
    if (currentEvent.endActed && currentEvent.eventId == lastProcessedCmdUID) return 0;

    time_t now = time(nullptr);
    if (now < 1000000000L) return 0;   // RTC not synced

    time_t boundary = 0;

    if (!currentEvent.onSent) {
        if (currentEvent.startEpoch > now)
            boundary = currentEvent.startEpoch;
        else if (currentEvent.endEpoch > now)
            boundary = currentEvent.endEpoch;
    } else if (!currentEvent.endActed) {
        if (currentEvent.endEpoch > now)
            boundary = currentEvent.endEpoch;
    }

    if (boundary == 0) return 0;
    time_t gap = boundary - now;
    return (gap < 1) ? 1 : (uint32_t)gap;
}

// =============================================================================
// handleMqttMessage — entry point for all incoming MQTT messages.
//
// Message types handled:
//   Type A  JSON ≤ 400 B  /event demand-response command
//   Type B  Plain text    update1 / update2 / learn=0 / learn=1
//   Type C  Plain text    SID=<nnn>  (device UID change)
//   Type D  JSON > 400 B  raw IR replay (not yet implemented)
//
// This function ONLY stores data into currentEvent and sets flag variables.
// No IR transmission happens here — the MQTT stack is not re-entrant and
// IR TX would block the callback for hundreds of milliseconds.
// _evaluateAndExecuteEvent() performs the actual IR TX on every timer wake.
// =============================================================================
void handleMqttMessage(byte* payload, unsigned int length) {

    // ── Learn mode auto-timeout ───────────────────────────────────────────────
    if (_learnMode && (millis() - _learnModeStart > LEARN_TIMEOUT_MS)) {
        _learnMode = false;
        _publishAck("learn_mode", "timeout");
        DBG_println("[MQTT] Learn mode auto-timeout");
    }

    // Safe copy + null-terminate
    char buf[MQTT_BUFFER_SIZE];
    unsigned int len = (length < sizeof(buf) - 1) ? length : sizeof(buf) - 1;
    memcpy(buf, payload, len);
    buf[len] = '\0';
    String msg = String(buf);
    msg.trim();
    DBG_printf("[MQTT] Received (%u bytes): %s\n", length, buf);

    // ── Type B/C — Plain text commands (don't start with '{') ────────────────
    if (!msg.startsWith("{")) {

        if (msg == "update2") {
            DBG_println("[MQTT] update2 — restarting now");
            delay(200);
            ESP.restart();

        } else if (msg == "update1") {
            DBG_println("[MQTT] update1 — OTA check triggered");
            _otaTriggered = true;
            _publishAck("ota_trigger", "accepted");
            // Clear the retained message so future resync wakes don't re-trigger OTA.
            // Publish empty payload with retain=true to remove the retained "update1".
            mqtt.publish(TOPIC_EVENT, "", true);

        } else if (msg.startsWith("SID=")) {
            String raw = msg.substring(4);
            raw.trim();
            long val = raw.toInt();
            if (val < 1)   val = 1;
            if (val > 999) val = 999;
            char padded[4];
            snprintf(padded, sizeof(padded), "%03ld", val);
            String newId = String(padded);
            DBG_printf("[MQTT] SID change: %s → %s — restarting\n",
                        nvs_uid.c_str(), newId.c_str());
            nvs_save_admin(newId, nvs_wake_sec);
            delay(200);
            ESP.restart();

        } else if (msg == "learn=1") {
            _learnMode      = true;
            _learnModeStart = millis();
            _publishAck("learn_mode", "on");
            DBG_println("[MQTT] Learn mode ON");

        } else if (msg == "learn=0") {
            _learnMode = false;
            _publishAck("learn_mode", "off");
            DBG_println("[MQTT] Learn mode OFF");

        } else if (msg.startsWith("WAKE=")) {
            // Set wake interval in seconds — clamped to [60..36000] by nvs_save_admin()
            String raw = msg.substring(5);
            raw.trim();
            uint32_t newWake = (uint32_t)raw.toInt();
            nvs_save_admin(nvs_uid, newWake);   // clamps + saves nvs_wake_sec
            _publishAck("WAKE", "accepted");
            DBG_printf("[MQTT] WAKE updated: %us\n", nvs_wake_sec);

        } else if (msg.startsWith("RESYNC=")) {
            // Set WiFi resync interval in wakes — clamped to [1..WIFI_RESYNC_MAX]
            // by nvs_save_resync_every(). Takes effect immediately on next wake.
            String raw = msg.substring(7);
            raw.trim();
            uint32_t newResync = (uint32_t)raw.toInt();
            nvs_save_resync_every(newResync);   // clamps + saves nvs_resync_every
            _publishAck("RESYNC", "accepted");
            DBG_printf("[MQTT] RESYNC updated: %u wakes\n", nvs_resync_every);

        } else if (msg.startsWith("EVT_MODE=")) {
            // Set event execution mode: SIMPLE (legacy) or SMART (decision gate).
            // Accepts "SIMPLE", "SMART", "0", or "1". Saved to NVS key "ev_mode".
            // Takes effect immediately — no reboot needed.
            String raw = msg.substring(9);
            raw.trim();
            raw.toUpperCase();
            uint8_t newMode = (raw == "SMART" || raw == "1")
                              ? (uint8_t)EVENT_SMART : (uint8_t)EVENT_SIMPLE;
            if (saveEventModeConfig(newMode)) {
                gEventMode = (EventMode)newMode;
                _publishAck("EVT_MODE", "accepted");
                DBG_printf("[MQTT] EVT_MODE updated: %s\n",
                           gEventMode == EVENT_SMART ? "SMART" : "SIMPLE");
            } else {
                _publishAck("EVT_MODE", "rejected", "nvm_write_failed");
                DBG_printf("[MQTT] EVT_MODE NVS save failed\n");
            }

        } else {
            DBG_printf("[MQTT] Unknown command: %s\n", msg.c_str());
        }
        return;
    }

    // ── Type D — Raw IR replay (JSON > 400 chars) ─────────────────────────────
    if (length > 400) {
        DBG_println("[MQTT] Raw IR replay — not yet implemented");
        return;
    }

    // ── Type A — /event JSON (≤ 400 chars) ───────────────────────────────────
    StaticJsonDocument<400> doc;
    if (deserializeJson(doc, buf)) {
        DBG_println("[MQTT] JSON parse error");
        return;
    }

    // eventId deduplication — skip if this retained event was already fully executed.
    // Dedup commit (lastProcessedCmdUID + NVS) happens only after the decisive OFF/restore
    // action, so the device keeps re-evaluating on each wake until the window closes.
    const char* eventId = doc["eventId"] | "";

    // Reject events without an eventId — required for dedup, reboot-safe NVS
    // commit, and retained-message replay protection. Without it, the device
    // cannot distinguish a new event from a re-delivery of a completed one.
    if (strlen(eventId) == 0) {
        _publishAck("", "rejected", "missing_eventId");
        DBG_println("[EVENT] Missing eventId — rejected (eventId is mandatory)");
        return;
    }

    if (String(eventId) == lastProcessedCmdUID) {
        _publishAck(String(eventId), "already_processed");
        DBG_printf("[EVENT] Dup eventId='%s' — ACK sent, skipping\n", eventId);
        return;
    }

    // ── Active-event guard — skip retained re-deliveries for in-progress events ──
    // On every resync wake the broker re-delivers the retained /event message.
    // Without this guard, re-delivery hits EC-2 after end_time passes and sends a
    // false "rejected: event_expired" ACK — even though the evaluator is about to
    // complete the event on this same wake.  Also prevents duplicate "accepted" ACKs
    // during the active window.
    // Safe: only matches when the event is already loaded in RAM. After reboot
    // currentEvent.valid=false so a genuinely new arrival still gets processed.
    if (strlen(eventId) > 0 && currentEvent.valid &&
        currentEvent.eventId == String(eventId)) {
        DBG_printf("[EVENT] eventId='%s' already loaded — skipping retained re-delivery\n",
                   eventId);
        return;
    }

    DBG_printf("[EVENT] New eventId='%s' (last was '%s') — evaluating\n",
               eventId, lastProcessedCmdUID.c_str());

    // Parse time window
    const char* startStr = doc["start_time"] | "";
    const char* endStr   = doc["end_time"]   | "";
    time_t startEpoch = _parseIso8601(startStr);
    time_t endEpoch   = _parseIso8601(endStr);

    if (startEpoch == 0 || endEpoch == 0) {
        _publishAck(String(eventId), "rejected", "bad_time_format");
        DBG_printf("[EVENT] Invalid times start='%s' end='%s' — ACK sent\n",
                   startStr, endStr);
        return;
    }

    // ── EC-1: logical window check — end must be strictly after start ─────────
    // If end ≤ start the window is inverted or zero-duration. The evaluator would
    // silently do nothing and then commit the eventId to NVS as "processed",
    // permanently blocking any retry. Reject here with a clear reason.
    if (endEpoch <= startEpoch) {
        _publishAck(String(eventId), "rejected", "end_before_start");
        DBG_printf("[EVENT] end_before_start: start=%ld end=%ld — ACK sent\n",
                   (long)startEpoch, (long)endEpoch);
        return;
    }

    // ── EC-2 / EC-3: RTC-dependent time checks ────────────────────────────────
    // Only performed when the ESP internal RTC is synced (epoch > year 2001).
    // If RTC is not yet synced (epoch ≈ 0) we cannot meaningfully compare times,
    // so we store the event and let the evaluator act once NTP is available.
    time_t now = time(nullptr);
    if (now > 1000000000L) {

        // EC-2: entire event window already in the past at reception time.
        // Both start and end have already passed — there is nothing left to do.
        // Storing it would cause the evaluator to fire a pointless restore (with
        // no pre-event state captured) and then mark the eventId as processed.
        if (endEpoch < now) {
            _publishAck(String(eventId), "rejected", "event_expired");
            DBG_printf("[EVENT] event_expired: endEpoch=%ld  now=%ld — ACK sent\n",
                       (long)endEpoch, (long)now);
            return;
        }

        // EC-3: start already past but end is still in the future.
        // The device received the event late (e.g. was asleep, or broker queued it).
        // The evaluator fires ON immediately via Condition 1 on the next wake —
        // this is correct behaviour. Log a warning so the serial trace shows lateness.
        if (startEpoch < now) {
            DBG_printf("[EVENT] WARN: late reception — start passed %lds ago, "
                       "will fire ON immediately on next wake\n",
                       (long)(now - startEpoch));
        }
    }

    // Parse set_point temperature, clamp to valid AC range
    const char* setPointStr = doc["set_point"] | "24";
    int t = String(setPointStr).toInt();
    if (t < 16 || t > 31) t = 24;

    // New eventId → reset all phase flags so the evaluator starts clean.
    // skipped and hardBlocked are also cleared here — a new event must never
    // inherit smart-gate rejection state from a previously processed event.
    if (currentEvent.eventId != String(eventId)) {
        currentEvent.onSent        = false;
        currentEvent.endActed      = false;
        currentEvent.overwritten   = false;
        currentEvent.preEventPower = "";   // "" = no prior state known
        currentEvent.skipped       = false;
        currentEvent.hardBlocked   = false;
    }

    // Store in persistent currentEvent — survives across light-sleep wakes.
    // IR TX must not run inside the MQTT callback (timing conflicts with MQTT stack);
    // _evaluateAndExecuteEvent() reads this struct on every timer wake.
    currentEvent.valid      = true;
    currentEvent.eventId    = String(eventId);
    currentEvent.startEpoch = startEpoch;
    currentEvent.endEpoch   = endEpoch;
    currentEvent.setPoint   = (uint8_t)t;

    DBG_printf("[EVENT] Stored → setPoint=%d  start=%ld  end=%ld  eventId=%s\n",
               t, (long)startEpoch, (long)endEpoch, eventId);

    // Persist to NVS immediately — device may reboot before event fires
    nvs_save_event_state(true, currentEvent.eventId,
                         currentEvent.startEpoch, currentEvent.endEpoch, currentEvent.setPoint,
                         currentEvent.onSent, currentEvent.endActed, currentEvent.overwritten,
                         currentEvent.preEventTemp, currentEvent.preEventPower, currentEvent.preEventIrCount);

    // ACK — backend confirmation that the event was received and time fields are valid
    _publishAck(String(eventId), "accepted");
    DBG_printf("[EVENT] ACK sent: accepted\n");
}

// =============================================================================
// _waitMs — non-blocking millis() wait, pets WDT on every iteration.
// Used instead of delay() so the task watchdog never fires during waits.
// =============================================================================
static inline void _waitMs(uint32_t ms) {
    unsigned long until = millis() + ms;
    while (millis() < until) esp_task_wdt_reset();
}

// =============================================================================
// _sendLearnedRawRmt — runtime raw IR replay from gLearnReplayBuf.
//
// Used by _evaluateAndExecuteEvent() when gCtrlMode == CTRL_LEARNED.
// Differs from the BLE_CONFIG.h version: no ble_irrecv calls here —
// the BLE config receiver is never active during normal runtime.
// The IR RX ISR is detached by the caller before this is invoked.
//
// Odd-length buffer (last entry is a mark with no trailing space) needs a
// forced 36001 µs space so the RMT hardware flushes correctly.  Even-length
// ends on a space, so flushTx() is sufficient.
// =============================================================================
static void _sendLearnedRawRmt() {
    irsend.suppressAutoFlush(true);
    irsend.sendRaw(gLearnReplayBuf, gLearnReplayLen, gLearnReplayCarrier);
    irsend.suppressAutoFlush(false);
    if (gLearnReplayLen & 1U) { irsend.space(36001); } else { irsend.flushTx(); }
    led_ir_burst();
}

// =============================================================================
// _evaluateAndExecuteEvent — core event evaluation and IR TX engine.
//
// Called on EVERY timer wake (both WiFi and non-WiFi wakes in BATTERY_MODE).
// IR TX requires no WiFi — the AC fires at the scheduled time regardless of
// MQTT connectivity.
//
// 2-condition timing algorithm (applied for start and end):
//   Cond 1: boundary has passed (epoch <= now) → act immediately
//   Cond 2: boundary in future                 → wait (sleep timer adjusted)
//
// Sleep timer adjustment is handled by _getNextEventBoundarySec() called after
// this function. enter_light_sleep() uses min(nvs_wake_sec, gap) so the device
// wakes at the exact event boundary time.
//
// Returns true if IR TX was performed.
// =============================================================================
static bool _evaluateAndExecuteEvent() {
    if (!currentEvent.valid) return false;

    // Guard: event fully committed to NVS on previous wake — clear and exit
    if (currentEvent.endActed && currentEvent.eventId == lastProcessedCmdUID) {
        currentEvent.valid = false;
        return false;
    }

    // Guard: power-loss recovery — dedup UID was committed to NVS by
    // nvs_save_last_uid() but power died before nvs_save_event_state(false,...)
    // could clear ev_valid. Without this guard the event would re-enter the
    // evaluator on every reboot until ev_valid is explicitly cleared.
    // Condition: endActed=false rules out the normal completion path above;
    // eventId==lastProcessedCmdUID means the rejection was already finalised.
    if (!currentEvent.endActed && currentEvent.eventId == lastProcessedCmdUID) {
        nvs_save_event_state(false, currentEvent.eventId,
                             currentEvent.startEpoch, currentEvent.endEpoch,
                             currentEvent.setPoint, currentEvent.onSent,
                             currentEvent.endActed, currentEvent.overwritten,
                             currentEvent.preEventTemp, currentEvent.preEventPower,
                             currentEvent.preEventIrCount, false, false);
        currentEvent.valid = false;
        DBG_printf("[EVENT] Power-loss recovery: eventId='%s' already committed — NVS cleared\n",
                   currentEvent.eventId.c_str());
        return false;
    }

    time_t now = time(nullptr);

    // ── Overwrite detection — check on every wake while event is active ───────
    // If the user pressed their physical remote after we sent IR ON, Ac_Remote.irCount
    // will differ from the snapshot captured at ON time → mark overwritten.
    if (currentEvent.onSent && !currentEvent.endActed &&
        Ac_Remote.valid && currentEvent.preEventPower != "" &&
        Ac_Remote.irCount != currentEvent.preEventIrCount) {
        currentEvent.overwritten = true;
        DBG_printf("[EVENT] Overwrite detected (irCount %lu vs captured %lu)\n",
                   (unsigned long)Ac_Remote.irCount, (unsigned long)currentEvent.preEventIrCount);
        // Persist overwritten flag — end-phase restore logic depends on it surviving reboot
        nvs_save_event_state(true, currentEvent.eventId,
                             currentEvent.startEpoch, currentEvent.endEpoch, currentEvent.setPoint,
                             currentEvent.onSent, currentEvent.endActed, currentEvent.overwritten,
                             currentEvent.preEventTemp, currentEvent.preEventPower, currentEvent.preEventIrCount);
    }

    // ── Determine whether AC ON should fire ───────────────────────────────────
    bool shouldTurnOn = false;

    if (currentEvent.startEpoch <= now) {
        if (now <= currentEvent.endEpoch) {
            shouldTurnOn = true;
        }
        // else: past end_time → handled in OFF/restore section below
    } else {
        // start_time in future — sleep timer will be adjusted to wake at boundary
        DBG_printf("[EVENT] Start in %lds — waiting (adjusted sleep)\n",
                   (long)(currentEvent.startEpoch - now));
        return false;
    }

    // ── ON phase ──────────────────────────────────────────────────────────────
    // Only fire ON if not already sent. When onSent=true, fall through to
    // the end-time check below.
    if (shouldTurnOn && !currentEvent.onSent) {

        // ── Smart decision gate ───────────────────────────────────────────────
        // Only active in EVENT_SMART mode. Evaluates IR freshness and ambient
        // trend to decide whether transmitting event setpoint reduces AC load.
        // EVENT_SIMPLE bypasses this block entirely (legacy behaviour).
        if (gEventMode == EVENT_SMART) {
            // Hard-blocked events never retry — block was set on a previous wake
            if (currentEvent.hardBlocked) {
                DBG_printf("[EVENT] Hard-blocked (reason in NVS) — no retry\n");
                return false;
            }
            EventDecision dec = _evaluateEventDecision(now);
            _lastDecInfo = { dec.score, dec.reason, dec.irW, dec.ambW };
            DBG_printf("[EVENT] Decision: allow=%d  score=%d  reason=%s  irW=%d  ambW=%d\n",
                       dec.allow, dec.score, dec.reason, dec.irW, dec.ambW);

            if (!dec.allow) {
                // Single-evaluation policy — any rejection is immediately final.
                // Publish blocked status, commit dedup UID, invalidate NVS, clear RAM.
                // No retry, no end-time processing, no double publish.
                currentEvent.hardBlocked = true;   // set before publish — captured in decision JSON
                _publishEventStatus("blocked");
                lastProcessedCmdUID = currentEvent.eventId;
                nvs_save_last_uid(lastProcessedCmdUID);
                nvs_save_event_state(false, currentEvent.eventId,
                                     currentEvent.startEpoch, currentEvent.endEpoch,
                                     currentEvent.setPoint,
                                     currentEvent.onSent, currentEvent.endActed,
                                     currentEvent.overwritten,
                                     currentEvent.preEventTemp, currentEvent.preEventPower,
                                     currentEvent.preEventIrCount,
                                     false, false);
                currentEvent.valid = false;
                return false;
            }

            // ── No-IR guard ───────────────────────────────────────────────────
            // Gate returned allow, but Ac_Remote.valid is false — no IR frame
            // has ever been received on this device (fresh install, or NVS had
            // no prior IR snapshot). Without IR evidence we cannot confirm the
            // AC is currently ON. Firing TX risks turning on a switched-off AC,
            // which increases load — the opposite of demand response.
            //
            // This closes the FA2 gap: FA2 returns allow=true using ambient
            // evidence only (room already cool). With no IR history the ambient
            // signal alone is insufficient to confirm AC state.
            //
            // Treatment: identical to the reject path — immediate finalisation,
            // one "blocked" publish, dedup UID committed, NVS cleared.
            // _lastDecInfo reason is overwritten to "block_no_ir_history" so the
            // published decision JSON reflects the actual reason, not the gate's
            // intermediate allow reason.
            //
            // Scope: SMART mode only (this block is inside the EVENT_SMART gate).
            // SIMPLE mode: entire gate block is skipped — unaffected.
            // Ac_Remote.valid = true paths: condition is false — fall through unchanged.
            if (!Ac_Remote.valid) {
                _lastDecInfo = { dec.score, "block_no_ir_history", dec.irW, dec.ambW };
                _lastDecDiag.layer = "NO_IR";
                DBG_printf("[EVENT] SMART: gate allowed (%s) but Ac_Remote.valid=false"
                           " — no IR history, TX skipped, finalising as blocked\n",
                           dec.reason);
                currentEvent.hardBlocked = true;
                _publishEventStatus("blocked");
                lastProcessedCmdUID = currentEvent.eventId;
                nvs_save_last_uid(lastProcessedCmdUID);
                nvs_save_event_state(false, currentEvent.eventId,
                                     currentEvent.startEpoch, currentEvent.endEpoch,
                                     currentEvent.setPoint,
                                     currentEvent.onSent, currentEvent.endActed,
                                     currentEvent.overwritten,
                                     currentEvent.preEventTemp, currentEvent.preEventPower,
                                     currentEvent.preEventIrCount,
                                     false, false);
                currentEvent.valid = false;
                return false;
            }
            // Decision: allow + Ac_Remote.valid=true — fall through to IR TX logic below
        }

        // Capture pre-event AC state from user's physical remote (once, before first TX).
        // preEventPower == "" means the user never used their remote since boot — skip capture.
        if (Ac_Remote.valid && currentEvent.preEventPower == "") {
            currentEvent.preEventTemp    = Ac_Remote.temp;
            currentEvent.preEventMode    = Ac_Remote.mode;
            currentEvent.preEventPower   = Ac_Remote.power;
            currentEvent.preEventIrTime  = Ac_Remote.timestamp;   // (legacy) kept for debug logs
            currentEvent.preEventIrCount = Ac_Remote.irCount;      // overwrite fingerprint
            DBG_printf("[EVENT] Pre-event captured: temp=%d power=%s mode=%s\n",
                       currentEvent.preEventTemp, currentEvent.preEventPower.c_str(),
                       currentEvent.preEventMode.c_str());
        }

        // Detach IR RX ISR before transmitting — TSOP38238 RX shares the PCB with the
        // TX LED; without detach, gpio_edge_isr would capture our own transmitted frame
        // and overwrite Ac_Remote, making the backend think the user pressed their remote.
        // ISR stays detached for the entire TX sequence and re-attached after the last TX.
        timerStop(timeout_timer);
        detachInterrupt(digitalPinToInterrupt(IR_RECV_PIN));

        // 2s settle after wake — AC unit needs a moment to be ready to receive
        _waitMs(2000);

        // 3 transmissions with 1s gap between each — improves reliability.
        // Dispatch depends on gCtrlMode: protocol (Handle_AC) or learned raw replay.
        if (gCtrlMode == CTRL_LEARNED) {
            if (!acPower) {
                // Q1: AC was OFF before the event — do not turn it on.
                // The COOL learned slots always turn the AC on; sending one when
                // the AC is already off defeats demand-response power-reduction.
                // acPower is left unchanged (false); onSent=true marks this handled.
                DBG_printf("[EVENT] Learned ON: acPower=OFF — skipping TX (preserving OFF state)\n");
            } else {
                const uint8_t slot = learnSlotForJob("", currentEvent.setPoint);
                if (!learnPrepareReplay(slot)) {
                    // Q2 Option A: slot not saved — configuration problem, not transient.
                    // Mark onSent=true to prevent a retry-drain loop every wake interval.
                    DBG_printf("[EVENT] Learned ON: slot %d not saved — skipping TX (onSent=true, no retry)\n", slot);
                } else {
                    for (uint8_t _tx = 0; _tx < 3; _tx++) {
                        DBG_printf("[EVENT] IR ON TX %d/3 LEARNED slot=%d setPoint=%d\n",
                                   _tx + 1, slot, currentEvent.setPoint);
                        _sendLearnedRawRmt();
                        if (_tx < 2) _waitMs(1000);
                    }
                }
            }
        } else {
            for (uint8_t _tx = 0; _tx < 3; _tx++) {
                DBG_printf("[EVENT] IR ON TX %d/3  setPoint=%d\n", _tx + 1, currentEvent.setPoint);
                Handle_AC(currentEvent.setPoint, "");
                if (_tx < 2) _waitMs(1000);
            }
        }

        resume_capture();
        attachInterrupt(digitalPinToInterrupt(IR_RECV_PIN), gpio_edge_isr, CHANGE);

        currentEvent.onSent = true;   // RAM flag — suppresses retransmit on future wakes

        // Persist onSent + preEvent snapshot — survives reboot during active event
        nvs_save_event_state(true, currentEvent.eventId,
                             currentEvent.startEpoch, currentEvent.endEpoch, currentEvent.setPoint,
                             currentEvent.onSent, currentEvent.endActed, currentEvent.overwritten,
                             currentEvent.preEventTemp, currentEvent.preEventPower, currentEvent.preEventIrCount);

        Smart_Ac_Remote.valid     = true;
        Smart_Ac_Remote.power     = acPower ? "ON" : "OFF";
        Smart_Ac_Remote.mode      = acMode;
        Smart_Ac_Remote.temp      = currentEvent.setPoint;
        Smart_Ac_Remote.fan       = "";
        Smart_Ac_Remote.timestamp = _getNTPTime();

        DBG_printf("[EVENT] → IR sent  temp=%d  power=%s  eventId=%s\n",
                   currentEvent.setPoint, acPower ? "ON" : "OFF",
                   currentEvent.eventId.c_str());
        _publishEventStatus("ongoing");
        return true;
    }

    // ── End-time phase — act when end_time has passed ──────────────────────
    // Sleep timer is adjusted to wake at end_time, so no preemptive logic needed.
    if (!currentEvent.endActed) {
        if (currentEvent.endEpoch <= now) {
            DBG_printf("[EVENT] End time passed (end=%ld, now=%ld) — restoring\n",
                       (long)currentEvent.endEpoch, (long)now);
        } else {
            // end_time in future — sleep timer will wake us at the boundary
            DBG_printf("[EVENT] End in %lds — waiting (adjusted sleep)\n",
                       (long)(currentEvent.endEpoch - now));
            return false;
        }

        timerStop(timeout_timer);
        detachInterrupt(digitalPinToInterrupt(IR_RECV_PIN));

        if (currentEvent.overwritten) {
            // User manually changed AC during event — respect their choice, skip restore
            DBG_printf("[EVENT] End: overwritten — skipping IR restore  eventId=%s\n",
                       currentEvent.eventId.c_str());
            // Smart_Ac_Remote unchanged — last user command is already reflected in Ac_Remote
        } else if (currentEvent.preEventPower != "") {
            // Restore the AC temperature the user had before the event started.
            // Same TX pattern as ON phase: 2s settle + 3 transmissions with 1s gap.
            _waitMs(2000);
            if (gCtrlMode == CTRL_LEARNED) {
                // Q3: learnSlotForJob maps preEventPower="OFF"→LEARN_SLOT_OFF,
                // "ON"/"" → COOL slot at preEventTemp — restores exact pre-event state.
                const uint8_t slot = learnSlotForJob(currentEvent.preEventPower,
                                                     currentEvent.preEventTemp);
                if (!learnPrepareReplay(slot)) {
                    DBG_printf("[EVENT] Learned RESTORE: slot %d not saved — skipping restore TX\n", slot);
                } else {
                    for (uint8_t _tx = 0; _tx < 3; _tx++) {
                        DBG_printf("[EVENT] IR RESTORE TX %d/3 LEARNED slot=%d temp=%d\n",
                                   _tx + 1, slot, currentEvent.preEventTemp);
                        _sendLearnedRawRmt();
                        if (_tx < 2) _waitMs(1000);
                    }
                }
            } else {
                for (uint8_t _tx = 0; _tx < 3; _tx++) {
                    DBG_printf("[EVENT] IR RESTORE TX %d/3  temp=%d\n", _tx + 1, currentEvent.preEventTemp);
                    Handle_AC(currentEvent.preEventTemp, "");
                    if (_tx < 2) _waitMs(1000);
                }
            }
            Smart_Ac_Remote.valid     = true;
            Smart_Ac_Remote.power     = acPower ? "ON" : "OFF";
            Smart_Ac_Remote.mode      = currentEvent.preEventMode;
            Smart_Ac_Remote.temp      = currentEvent.preEventTemp;
            Smart_Ac_Remote.fan       = "";
            Smart_Ac_Remote.timestamp = _getNTPTime();
            DBG_printf("[EVENT] End: restored pre-event temp=%d power=%s\n",
                       currentEvent.preEventTemp, currentEvent.preEventPower.c_str());
        } else {
            // No prior user remote state known — leave AC as-is, no IR sent.
            // AC remains at event set_point; user can change it manually.
            DBG_printf("[EVENT] End: no pre-state — leaving AC as-is  eventId=%s\n",
                       currentEvent.eventId.c_str());
        }

        resume_capture();
        attachInterrupt(digitalPinToInterrupt(IR_RECV_PIN), gpio_edge_isr, CHANGE);

        currentEvent.endActed = true;

        // Persist endActed — on next reboot the evaluator guard fires and clears the event cleanly
        nvs_save_event_state(true, currentEvent.eventId,
                             currentEvent.startEpoch, currentEvent.endEpoch, currentEvent.setPoint,
                             currentEvent.onSent, currentEvent.endActed, currentEvent.overwritten,
                             currentEvent.preEventTemp, currentEvent.preEventPower, currentEvent.preEventIrCount);

        // Commit to NVS — prevents repeated restore on future wakes and after power cycle
        lastProcessedCmdUID = currentEvent.eventId;
        nvs_save_last_uid(lastProcessedCmdUID);

        // Publish event_status — depends on what actually happened
        if (currentEvent.overwritten) {
            _publishEventStatus("overwritten");
        } else if (currentEvent.hardBlocked) {
            // Event was hard-blocked by the smart decision gate — no IR ever sent
            _publishEventStatus("blocked");
            DBG_printf("[EVENT] Event ended while hard-blocked — no IR was sent\n");
        } else if (!currentEvent.onSent) {
            // Event was missed entirely — end time passed but ON was never sent
            _publishEventStatus("expired");
            DBG_printf("[EVENT] Event expired — no IR was sent during event window\n");
        } else {
            _publishEventStatus("completed");
        }
        return true;
    }

    return false;
}
