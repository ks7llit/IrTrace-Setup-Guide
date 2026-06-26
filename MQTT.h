#pragma once
#include "NVS_CONFIG.h"
#include <WiFi.h>
#include <time.h>
#include <otadrive_esp.h>
#include <Update.h>          // Update.hasError() / printError() for OTA flash diagnostics
#include <esp_task_wdt.h>    // esp_task_wdt_delete / esp_task_wdt_add for OTA safety
#include "esp_timer.h"       // esp_timer_create/start/stop/delete — OTA guardian timer
#include "NTP_HANDLER.h"


// ── Protocol constants ────────────────────────────────────────────────────────
#define FW_VERSION        "v@3.0.0"
#define OTADRIVE_APIKEY   "bdf1020b-881b-49c5-a422-7c4bfc84446e"   // replace with key from otadrive.com dashboard
#define MQTT_BUFFER_SIZE   1700        // increased for full ISO8601 timestamps across all payloads

// ── MQTT topic strings — built from nvs_uid in mqtt_init_topics() ─────────────
// Pattern: Limelight/adr/<id>/<tag>
static String _topicEventStr, _topicStatusStr, _topicHealthStr,
              _topicLwtStr, _topicRawStr;
static const char* TOPIC_EVENT  = nullptr;
static const char* TOPIC_STATUS = nullptr;
static const char* TOPIC_HEALTH = nullptr;
static const char* TOPIC_LWT    = nullptr;
static const char* TOPIC_RAW    = nullptr;

static void mqtt_init_topics() {
    _topicEventStr  = "Limelight/adr/" + nvs_uid + "/event";
    _topicStatusStr = "Limelight/adr/" + nvs_uid + "/status";
    _topicHealthStr = "Limelight/adr/" + nvs_uid + "/health";
    _topicLwtStr    = "Limelight/adr/" + nvs_uid + "/lwt";
    _topicRawStr    = "Limelight/adr/" + nvs_uid + "/raw";
    TOPIC_EVENT  = _topicEventStr.c_str();
    TOPIC_STATUS = _topicStatusStr.c_str();
    TOPIC_HEALTH = _topicHealthStr.c_str();
    TOPIC_LWT    = _topicLwtStr.c_str();
    TOPIC_RAW    = _topicRawStr.c_str();
}

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

// ── Broker ────────────────────────────────────────────────────────────────────
const char* mqttServer   = "limelight.mvp5464.com";
const int   mqttPort     = 1883;
const char* mqttUser     = "limelightit";
const char* mqttPassword = "4P5t3XmBhQ6C";

#define WIFI_MAX_ATTEMPTS  10
#define MQTT_MAX_ATTEMPTS   3

// ── AC state globals — defined in .ino before all includes ───────────────────
// Ac_Remote      : written by IR_RECEIVER.h on every IR wakeup
// Smart_Ac_Remote: written here after executing a /event command
// lastProcessedCmdUID: dedup — skip retained /event if eventId already executed
extern Ac_Command_Tracker Ac_Remote;
extern Ac_Command_Tracker Smart_Ac_Remote;
extern String             lastProcessedCmdUID;

// ── Persistent event store ────────────────────────────────────────────────────
// Defined here (before _appendEventStatus which reads it) and used by
// EVENT_HANDLER.h functions. Light sleep preserves SRAM — no RTC_DATA_ATTR needed.
// EVENT_HANDLER.h (included at the bottom of this file) owns the logic that
// writes and evaluates this struct.
struct CurrentEvent {
    bool    valid      = false;
    String  eventId;
    time_t  startEpoch = 0;   // UTC epoch — demand-response window start
    time_t  endEpoch   = 0;   // UTC epoch — demand-response window end
    uint8_t setPoint   = 24;  // AC temperature set during event

    // ── Phase flags ───────────────────────────────────────────────────────────
    bool    onSent      = false;   // IR ON was transmitted
    bool    endActed    = false;   // end-time action was executed (event fully handled)
    bool    overwritten = false;   // user sent IR command while event was active

    // ── Smart-mode decision flags ─────────────────────────────────────────────
    bool    skipped     = false;   // tentative skip — retries if new IR arrives
    bool    hardBlocked = false;   // permanent block — no retry (fresh OFF / heating)

    // ── Pre-event AC state (captured at IR ON time, restored at end_time) ─────
    // Sourced from Ac_Remote at the moment IR ON fires.
    // preEventPower == "" means no prior state is known; restoration is skipped.
    uint8_t preEventTemp  = 25;
    String  preEventMode;
    String  preEventPower;
    String   preEventIrTime;     // (legacy) Ac_Remote.timestamp fingerprint
    uint32_t preEventIrCount = 0; // Ac_Remote.irCount snapshot — detects user IR overwrite
};
static CurrentEvent currentEvent;

// Pending event_status JSON that could not be published because MQTT was disconnected
// (event fired on a non-WiFi wake). Published on the next resync wake, then cleared.
// Stores the full pre-built JSON so it doesn't depend on currentEvent still being valid.
// Empty string = nothing pending.
static String _pendingEventStatusJson = "";

// ── Forward declarations for EVENT_HANDLER.h functions ───────────────────────
// EVENT_HANDLER.h is included at the bottom of this file (after all symbols it
// needs are defined). These forward declarations let mqttCallback() and
// battery_mode_report_cycle() call them without seeing the definitions yet.
void        handleMqttMessage(byte* payload, unsigned int length);
static void _rtc_print_status();
static bool _evaluateAndExecuteEvent();
static uint32_t _getNextEventBoundarySec();

// ── Last smart-gate decision info ────────────────────────────────────────────
// Populated by _evaluateEventDecision() in EVENT_HANDLER.h; read by
// _publishEventStatus() below. Defined here so both MQTT.h and EVENT_HANDLER.h
// share the same instance (single translation unit in Arduino build).
static struct {
    int         score  = 0;
    const char* reason = "none";
    int         irW    = 0;
    int         ambW   = 100;
} _lastDecInfo;

// ── Extended decision diagnostics ─────────────────────────────────────────────
// Populated inside _evaluateEventDecision() at every exit point.
// Holds the parameter values that drove the decision — layer that fired,
// IR evidence details, and ambient regression details.
// Reset at the start of each evaluation so stale values never leak through.
// Read by _publishEventStatus() to build the extended decision JSON block.
static struct {
    const char* layer    = "none";  // HB1/HB2/HB3/FA1/FA2/L3/L4/NO_IR
    const char* irTier   = "NONE";  // FRESH/RECENT/STALE/NONE
    long        irAgeSec = -1;      // IR frame age in seconds; -1=unknown/RTC unsynced
    int         irScore  = 0;       // raw IR score before weighting (-80/0/+80)
    int         ambScore = 0;       // raw ambient score before weighting
    bool        ambValid = false;   // true when regression had >=3 samples
    float       ambTemp  = 0.0f;    // most recent room temp from trendBuf (°C)
    const char* ambTrend = "N/A";   // RISING/FALLING/STABLE/N/A
    float       ambRate  = 0.0f;    // °C/min; negative = cooling
    const char* ambZone  = "N/A";   // ABOVE_SP/BELOW_SP/AT_SP/N/A
} _lastDecDiag;

// ── WiFi resync schedule ──────────────────────────────────────────────────────
// Sensor is read on EVERY timer wake; WiFi/MQTT only fires every nvs_resync_every
// wakes (runtime-configurable via MQTT RESYNC= command, saved to NVS).
// WIFI_RESYNC_MAX (defined in NVS_CONFIG.h) sizes envBuffer[]; nvs_resync_every
// is clamped to [1, WIFI_RESYNC_MAX] on write.
// Example: wake_interval=15 min, resync_every=4 → WiFi resync every 60 min.

// Accumulated sensor samples — one per timer wake, published in bulk on resync.
// Light sleep preserves SRAM so these survive across wakes without RTC_DATA_ATTR.
struct EnvSample {
    float  temp = 0.0f;
    float  hum  = 0.0f;
    String time;          // internal RTC timestamp captured right after sht20_read()
};
static EnvSample envBuffer[WIFI_RESYNC_MAX];    // sized to hard limit; runtime slots = nvs_resync_every
static int       wakeCount = 0;   // total timer wakes since boot; never reset

// ── Ambient temperature trend buffer ─────────────────────────────────────────
// Dedicated circular buffer for regression-based trend detection.
// Completely independent of envBuffer and nvs_resync_every — written on every
// wake whenever the SHT20 read is valid. Not persisted to NVS; rebuilds
// naturally over the first TREND_BUF_SIZE wakes after reboot.
// Read exclusively by _classifyAmbient() in EVENT_HANDLER.h.
static constexpr int TREND_BUF_SIZE = 10;
static float         trendBuf[TREND_BUF_SIZE];   // ring buffer — temperature samples only
static int           trendCount = 0;             // total valid writes ever; never reset

// =============================================================================
// Boot / wake reason helper
// Returns a short string describing why the device is running:
//   "timer_wake" — woke from light sleep by periodic timer
//   "gpio_wake"  — woke from light sleep by IR GPIO (user remote press)
//   "power_on"   — fresh power-on (cold boot)
//   "software_reset" — ESP.restart() or config portal save
//   "watchdog"   — task watchdog fired
//   "panic"      — assertion / unhandled exception
//   "unknown"    — any other reason
// =============================================================================
static String _getBootReason() {
    esp_sleep_wakeup_cause_t wake = esp_sleep_get_wakeup_cause();
    if (wake == ESP_SLEEP_WAKEUP_TIMER) return "timer_wake";
    if (wake == ESP_SLEEP_WAKEUP_GPIO)  return "gpio_wake";
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:   return "power_on";
        case ESP_RST_SW:        return "software_reset";
        case ESP_RST_WDT:       return "watchdog";
        case ESP_RST_PANIC:     return "panic";
        case ESP_RST_DEEPSLEEP: return "deep_sleep_wake";
        default:                return "unknown";
    }
}

// =============================================================================
// JSON publish helpers
// =============================================================================

// Append a compact AC state object (no outer braces wrapper — caller provides)
static void _appendState(String& json, const String& power, const String& mode,
                          uint8_t temp, const String& fan, const String& t,
                          const String& protocol = "") {
    json += "{\"power\":\"" + power + "\","
             "\"mode\":\""  + mode  + "\","
             "\"temp\":"    + String(temp) + ","
             "\"fan\":\""   + fan   + "\","
             "\"time\":\""  + t     + "\"";
    if (protocol.length())
        json += ",\"protocol\":\"" + protocol + "\"";
    json += "}";
}

// Append "event":{...} section to a heartbeat JSON string.
// No-op when no event is loaded (currentEvent.valid == false).
static void _appendEventStatus(String& json) {
    if (!currentEvent.valid) return;

    const char* status;
    if      (currentEvent.endActed)                           status = "completed";
    else if (currentEvent.onSent && currentEvent.overwritten) status = "overwritten";
    else if (currentEvent.onSent)                             status = "ongoing";
    else if (currentEvent.hardBlocked)                        status = "blocked";
    else                                                      status = "not_started";

    // Convert UTC epoch back to local ISO string for human readability
    auto epochToLocal = [](time_t e) -> String {
        if (e == 0) return "";
        time_t local = e + NTP_GMT_OFFSET_SEC;
        struct tm t;
        gmtime_r(&local, &t);
        char buf[20];
        snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d",
                 t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
                 t.tm_hour, t.tm_min, t.tm_sec);
        return String(buf);
    };

    json += ",\"event\":{"
            "\"status\":\""    + String(status)                        + "\","
            "\"eventId\":\""   + currentEvent.eventId                  + "\","
            "\"starttime\":\"" + epochToLocal(currentEvent.startEpoch) + "\","
            "\"endtime\":\""   + epochToLocal(currentEvent.endEpoch)   + "\","
            "\"setpoint\":"    + String(currentEvent.setPoint)         + ","
            "\"overwritten\":" + (currentEvent.overwritten ? "true" : "false") +
            "}";
}

// POST periodic heartbeat to /status — called on timer wake
// envTime  = timestamp captured right after sht20_read(), may differ from publish time
// sht20Err = true when all 3 SHT20 read attempts failed (temp/hum values are 0.0)
static void _publishHeartbeatStatus(float roomTemp, float roomHum,
                                     const String& envTime, bool sht20Err = false) {
    String t = _getNTPTime();
    String json;
    json.reserve(600);
    json  = "{\"did\":\""  + nvs_uid + "\","
             "\"type\":\"heartbeat\","
             "\"time\":\""        + t      + "\"";

    json += ",\"env\":{\"temp\":"    + String(roomTemp, 1) +
                      ",\"hum\":"    + String(roomHum,  1) +
                      ",\"time\":\"" + envTime + "\"}";

    if (Ac_Remote.valid) {
        json += ",\"ir_recv\":";
        _appendState(json, Ac_Remote.power, Ac_Remote.mode,
                     Ac_Remote.temp, Ac_Remote.fan, Ac_Remote.timestamp,
                     Ac_Remote.protocol);
    }

    _appendEventStatus(json);

    if (sht20Err) {
        json += ",\"errors\":[{\"src\":\"sht20\",\"msg\":\"read_failed\"}]";
    }

    json += "}";
    mqtt.publish(TOPIC_STATUS, json.c_str());
    DBG_printf("[MQTT] /status heartbeat: %s\n", json.c_str());
}

// POST to /status with nvs_resync_every accumulated sensor samples (battery resync)
// env field is a JSON array: [{"temp":..,"hum":..,"time":".."}, ...]
// sht20Err = true when the most recent SHT20 read in this resync cycle failed
static void _publishHeartbeatStatusMulti(bool sht20Err = false) {
    String t = _getNTPTime();
    String json;
    json.reserve(850);
    json  = "{\"did\":\""  + nvs_uid + "\","
             "\"type\":\"heartbeat\","
             "\"time\":\""        + t      + "\"";

    json += ",\"env\":[";
    for (int i = 0; i < (int)nvs_resync_every; i++) {
        if (i) json += ",";
        json += "{\"temp\":" + String(envBuffer[i].temp, 1) +
                ",\"hum\":"  + String(envBuffer[i].hum, 1)  +
                ",\"time\":\"" + envBuffer[i].time + "\"}";
    }
    json += "]";

    if (Ac_Remote.valid) {
        json += ",\"ir_recv\":";
        _appendState(json, Ac_Remote.power, Ac_Remote.mode,
                     Ac_Remote.temp, Ac_Remote.fan, Ac_Remote.timestamp,
                     Ac_Remote.protocol);
    }

    _appendEventStatus(json);

    if (sht20Err) {
        json += ",\"errors\":[{\"src\":\"sht20\",\"msg\":\"read_failed\"}]";
    }

    json += "}";
    mqtt.publish(TOPIC_STATUS, json.c_str());
    DBG_printf("[MQTT] /status heartbeat (multi): %s\n", json.c_str());
}

// =============================================================================
// _publishAck — unified ACK publisher for all /status acknowledgements
//
// ref    = what is being acknowledged: eventId, "ota_trigger", "learn_mode"
// result = outcome string: "accepted" | "rejected" | "already_processed" |
//          "on" | "off" | "timeout" | "checking"
// reason = filled only on "rejected" — e.g. "end_before_start", "event_expired",
//          "bad_time_format". Pass "" (default) for all other results → JSON null.
// =============================================================================
static void _publishAck(const String& ref, const String& result,
                        const String& reason = "") {
    String t = _getNTPTime();
    String json;
    json.reserve(180);
    json  = "{\"did\":\""    + nvs_uid + "\","
             "\"type\":\"ack\","
             "\"time\":\""   + t + "\","
             "\"ack\":{"
             "\"ref\":\""    + ref    + "\","
             "\"result\":\"" + result + "\","
             "\"reason\":"   + (reason.length() ? "\"" + reason + "\"" : "null") +
             "}}";
    mqtt.publish(TOPIC_STATUS, json.c_str());
    DBG_printf("[MQTT] /status ack: ref=%s result=%s reason=%s\n",
               ref.c_str(), result.c_str(),
               reason.length() ? reason.c_str() : "null");
}

// =============================================================================
// _publishEventStatus — publishes event lifecycle transitions to /status
//
// status values:
//   "ongoing"     — IR ON was just transmitted (event window now active)
//   "completed"   — event window closed, pre-state restored (or left as-is)
//   "overwritten" — event window closed, user had manually changed AC mid-event
//
// Reads currentEvent for id, start/end epochs, lateness, pre-state.
// Must be called while currentEvent is still populated (before valid is cleared).
// =============================================================================
static void _publishEventStatus(const String& status) {
    String t = _getNTPTime();

    // Convert UTC epoch → local ISO-8601 string for human readability
    auto epochToIso = [](time_t e) -> String {
        if (e == 0) return "";
        time_t local = e + NTP_GMT_OFFSET_SEC;
        struct tm tm;
        gmtime_r(&local, &tm);
        char buf[20];
        snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d",
                 tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                 tm.tm_hour, tm.tm_min, tm.tm_sec);
        return String(buf);
    };

    // lateness_sec — how many seconds after scheduled start the ON actually fired
    long latenessSec = 0;
    if (status == "ongoing") {
        time_t now = time(nullptr);
        if (now > currentEvent.startEpoch)
            latenessSec = (long)(now - currentEvent.startEpoch);
    }

    String json;
    json.reserve(560);
    json  = "{\"did\":\""     + nvs_uid + "\","
             "\"type\":\"event_status\","
             "\"time\":\""    + t + "\","
             "\"event\":{"
             "\"id\":\""      + currentEvent.eventId                  + "\","
             "\"status\":\""  + status                                + "\","
             "\"start\":\""   + epochToIso(currentEvent.startEpoch)   + "\","
             "\"end\":\""     + epochToIso(currentEvent.endEpoch)     + "\","
             "\"lateness_sec\":" + String(latenessSec)                + ",";

    // restore_path — null while event is ongoing, populated on end
    if (status == "ongoing") {
        json += "\"restore_path\":null,";
    } else if (status == "overwritten") {
        json += "\"restore_path\":\"overwritten\",";
    } else {
        // completed — normal restore or no pre-state
        String rp = (currentEvent.preEventPower.length() > 0) ? "normal" : "none";
        json += "\"restore_path\":\"" + rp + "\",";
    }

    // pre_state — the AC state captured before event ON fired
    bool hasPreState = (currentEvent.preEventPower.length() > 0);
    if (hasPreState && status != "overwritten") {
        json += "\"pre_state\":{"
                "\"power\":\"" + currentEvent.preEventPower + "\","
                "\"mode\":\""  + currentEvent.preEventMode  + "\","
                "\"temp\":"    + String(currentEvent.preEventTemp) +
                "}";
    } else {
        json += "\"pre_state\":null";
    }

    // overwrite_state — the temp/power the user manually set during the event.
    // Only present when status == "overwritten". Sourced from Ac_Remote which
    // holds the last IR frame received from the user's physical AC remote.
    // This tells the backend: "event ended, AC is currently at THIS state."
    if (status == "overwritten" && Ac_Remote.valid) {
        json += ",\"overwrite_state\":{"
                "\"power\":\"" + Ac_Remote.power        + "\","
                "\"mode\":\""  + Ac_Remote.mode         + "\","
                "\"temp\":"    + String(Ac_Remote.temp)  + ","
                "\"time\":\""  + Ac_Remote.timestamp    + "\"}";
    }

    // decision — smart gate diagnostics, included only in EVENT_SMART mode and only for
    // statuses that the gate directly produced. In EVENT_SIMPLE mode the gate never runs
    // so _lastDecInfo/_lastDecDiag hold stale/default values — omitting the block keeps
    // telemetry clean.
    if (gEventMode == EVENT_SMART &&
        (status == "ongoing" || status == "blocked")) {
        json += ",\"decision\":{"
                "\"score\":"      + String(_lastDecInfo.score)           + ","
                "\"reason\":\""   + String(_lastDecInfo.reason)          + "\","
                "\"layer\":\""    + String(_lastDecDiag.layer)           + "\","
                "\"ir_wt\":"      + String(_lastDecInfo.irW)             + ","
                "\"amb_wt\":"     + String(_lastDecInfo.ambW)            + ","
                "\"ir_tier\":\""  + String(_lastDecDiag.irTier)          + "\","
                "\"ir_age\":"     + String(_lastDecDiag.irAgeSec)        + ","
                "\"ir_score\":"   + String(_lastDecDiag.irScore)         + ","
                "\"amb_score\":"  + String(_lastDecDiag.ambScore)        + ","
                "\"amb_valid\":"  + (_lastDecDiag.ambValid ? "true" : "false") + ","
                "\"amb_temp\":"   + String(_lastDecDiag.ambTemp,  1)     + ","
                "\"amb_trend\":\"" + String(_lastDecDiag.ambTrend)       + "\","
                "\"amb_rate\":"   + String(_lastDecDiag.ambRate,  3)     + ","
                "\"amb_zone\":\"" + String(_lastDecDiag.ambZone)         + "\""
                "}";
    }

    json += "}}";

    if (mqtt.connected()) {
        mqtt.publish(TOPIC_STATUS, json.c_str());
        _pendingEventStatusJson = "";   // published — clear any pending
        DBG_printf("[MQTT] /status event_status: id=%s status=%s lateness=%lds\n",
                   currentEvent.eventId.c_str(), status.c_str(), latenessSec);
    } else {
        // MQTT offline (non-WiFi wake) — store full JSON for next resync wake.
        // Overwrites any previous pending status (latest status wins).
        _pendingEventStatusJson = json;
        DBG_printf("[EVENT] Status '%s' queued (MQTT offline) — will publish on next resync\n",
                   status.c_str());
    }
}

// Flag set by "update1" MQTT command — processed in main loop / resync wake,
// not inside the MQTT callback, to avoid blocking the MQTT stack during flash.
static bool _otaTriggered = false;

// Last OTA result code — set by _runOTA() on failure, consumed by _publishHealth().
// -1  = no error to report (not run, or ended in Success/AlreadyUpToDate/NoFirmwareExists)
//  0  = ConnectError (server unreachable)
// 401 = DeviceUnauthorized (wrong API key)
// any other int = unexpected library result code
static int _lastOtaCode = -1;

// ── Battery snapshot — sampled AFTER wifiDisconnect() so the WiFi radio load
// does not pull the battery voltage down during the read.
// _readAndStoreBattery() is called:
//   • In setup()  : once after battery_setup() (pre-WiFi, for the initial health publish)
//                   and once after wifiDisconnect() (post-WiFi, for the next cycle)
//   • In battery_mode_report_cycle() : after wifiDisconnect() at end of every resync wake
// _publishHealth() consumes these stored values — it never reads the ADC directly.
static float   _lastBatV   = 0.0f;
static uint8_t _lastBatPct = 0;

static void _readAndStoreBattery() {
    _lastBatV   = battery_read_voltage();
    _lastBatPct = battery_get_percentage(_lastBatV);
    DBG_printf("[BAT] %.3f V  %d%%\n", _lastBatV, _lastBatPct);
}

// POST /health — diagnostics + both state snapshots + room conditions + error flags
// envTime   = timestamp captured right after sht20_read()
// sht20Err  = true when all 3 SHT20 read attempts failed (temp/hum values are 0.0)
// OTA errors are picked up automatically from _lastOtaCode (set by _runOTA()).
// "errors" array is omitted entirely when there is nothing to report.
static void _publishHealth(float roomTemp, float roomHum, const String& envTime,
                            bool sht20Err = false) {
    String t = _getNTPTime();
    String json;
    json.reserve(720);
    json  = "{\"time\":\""  + t                   + "\","
             "\"RSSI\":"    + String(WiFi.RSSI()) + ","
             "\"VER\":\""   + FW_VERSION          + "\","
             "\"DID\":\""   + nvs_uid             + "\"";

    if (Smart_Ac_Remote.valid) {
        json += ",\"mqtt_cmd\":";
        _appendState(json, Smart_Ac_Remote.power, Smart_Ac_Remote.mode,
                     Smart_Ac_Remote.temp, Smart_Ac_Remote.fan, Smart_Ac_Remote.timestamp);
    }
    if (Ac_Remote.valid) {
        json += ",\"ir_recv\":";
        _appendState(json, Ac_Remote.power, Ac_Remote.mode,
                     Ac_Remote.temp, Ac_Remote.fan, Ac_Remote.timestamp,
                     Ac_Remote.protocol);
    }
    json += ",\"env\":{\"temp\":"   + String(roomTemp, 1) +
                     ",\"hum\":"    + String(roomHum,  1) +
                     ",\"time\":\"" + envTime + "\"}";

    json += ",\"config\":{"
             "\"wake_sec\":"     + String(nvs_wake_sec)     + ","
             "\"resync_every\":" + String(nvs_resync_every) + ","
             "\"evt_mode\":\""   + String(gEventMode == EVENT_SMART ? "SMART" : "SIMPLE") + "\"}";

    // configured AC protocol details
    const VariantRxParams& vp_h = variantRxParams();
    json += ",\"protocol\":{"
            "\"index\":"  + String(acVariant)                              + ","
            "\"name\":\"" + typeToString(vp_h.protocol)                    + "\","
            "\"bits\":"   + String(vp_h.totalBits)                         + "}";

    // battery — uses value stored after last wifiDisconnect(), never read live
    json += ",\"battery\":{"
            "\"voltage\":"  + String(_lastBatV, 3) +
            ",\"pct\":"     + String(_lastBatPct)  +
            "}";

    // wake, boot counters and boot reason
    json += ",\"wake_count\":"    + String(wakeCount);
    json += ",\"boot_count\":"    + String(nvs_boot_count);
    json += ",\"boot_reason\":\"" + _getBootReason() + "\"";

    // ── errors[] — only present when at least one subsystem reported a fault ──
    bool hasOtaErr = (_lastOtaCode != -1);
    if (sht20Err || hasOtaErr) {
        json += ",\"errors\":[";
        bool first = true;
        if (sht20Err) {
            json += "{\"src\":\"sht20\",\"msg\":\"read_failed\"}";
            first = false;
        }
        if (hasOtaErr) {
            if (!first) json += ",";
            json += "{\"src\":\"ota\",\"code\":" + String(_lastOtaCode) + "}";
            _lastOtaCode = -1;   // consumed — clear so it does not repeat next cycle
        }
        json += "]";
    }

    json += "}";
    mqtt.publish(TOPIC_HEALTH, json.c_str(), /*retain=*/true);
    DBG_printf("[MQTT] /health: %s\n", json.c_str());
}

// Thin PubSubClient callback — routes every incoming message to handleMqttMessage()
// which is defined in EVENT_HANDLER.h (included above).
void mqttCallback(char* topic, byte* payload, unsigned int length) {
    handleMqttMessage(payload, length);
}

// =============================================================================
// OTA update via OTADrive
// Requires WiFi connected. Publishes ota_check status to /status before starting.
// updateFirmware() returns updateInfo — check .code (update_result enum):
//   update_result::Success          (200) → firmware flashed, library auto-restarts
//   update_result::AlreadyUpToDate  (304) → no newer firmware on server
//   update_result::NoFirmwareExists (404) → no firmware uploaded for this product key
//   update_result::DeviceUnauthorized(401)→ wrong API key
//   update_result::ConnectError      (0)  → server unreachable
// =============================================================================
static void _runOTA() {
    if (WiFi.status() != WL_CONNECTED) {
        DBG_println("[OTA] Skipped — WiFi not connected");
        _otaTriggered = false;
        return;
    }

    DBG_printf("[OTA] Checking for update — current FW=%s\n", FW_VERSION);

    if (mqtt.connected()) {
        _publishAck("ota_trigger", "checking");
    }

    // Mount SPIFFS — required by OTADrive before setInfo(). true = format on fail.
    if (!SPIFFS.begin(true)) {
        DBG_println("[OTA] SPIFFS mount failed — aborting OTA");
        _otaTriggered = false;
        return;
    }

    OTADRIVE.setInfo(OTADRIVE_APIKEY, FW_VERSION);

    // ── OTA guardian timer ────────────────────────────────────────────────────
    // updateFirmware() is fully blocking with no internal download timeout.
    // If the server stalls mid-stream (network partition, server dies mid-download),
    // the HTTP client waits forever — and because wdt_stop() is called below,
    // there is no WDT to recover the device.
    // The guardian arms a one-shot hardware timer (5 min) that fires from the
    // esp_timer task, completely independent of the blocked HTTP thread.
    // On fire → esp_restart() with reason ESP_RST_SW → normal boot, no re-entry
    // into OTA.  If updateFirmware() returns within 5 min (normal path), the
    // timer is cancelled and deleted before any other work proceeds.
    // If esp_timer_create/start fail (extremely unlikely — low heap), we fall
    // through with ota_guardian == nullptr and proceed as before: no worse than
    // the pre-fix state.
    esp_timer_handle_t ota_guardian = nullptr;
    {
        const esp_timer_create_args_t ota_guard_cfg = {
            .callback              = [](void*) { esp_restart(); },
            .arg                   = nullptr,
            .dispatch_method       = ESP_TIMER_TASK,
            .name                  = "ota_guard",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&ota_guard_cfg, &ota_guardian) == ESP_OK) {
            // 5 min (300 s) in µs — intentionally generous.
            // Current binary ~1.8 MB; 5 min covers up to ~4 MB @ 60 kbps with
            // TCP overhead headroom.  No need to revisit this value unless the
            // binary grows well beyond 4 MB.
            esp_timer_start_once(ota_guardian, 5ULL * 60ULL * 1000000ULL);
        }
    }

    // updateFirmware() is fully blocking — streams binary (~1.8 MB) + writes flash.
    // Typical time: 7–60 s (good WiFi); guardian above gives 5 min of headroom.
    // Disable TWDT for the duration so it cannot fire mid-flash and corrupt the partition.
    wdt_stop();

    // reboot=false — we handle reboot ourselves. The library has a bug:
    // inf.code is set from the HTTP HEAD check BEFORE the actual download.
    // If the download/flash fails, inf.code still says Success(200).
    updateInfo inf = OTADRIVE.updateFirmware(false);

    // Re-enable TWDT — only reached if updateFirmware() returned (no reboot).
    wdt_start();

    // ── Cancel and free the guardian timer ───────────────────────────────────
    // Must happen before any early-return so the timer never fires on a normal
    // (no-update / error) exit path.
    // esp_timer_stop() returns ESP_ERR_INVALID_STATE if the timer already fired
    // (extremely unlikely — means OTA took ≥ 5 min but still returned).
    // We ignore that return: the callback would have called esp_restart() but
    // hadn't yet when updateFirmware() unblocked — proceed normally.
    if (ota_guardian != nullptr) {
        esp_timer_stop(ota_guardian);    // idempotent — safe even if already fired
        esp_timer_delete(ota_guardian);
        ota_guardian = nullptr;
    }

    _otaTriggered = false;

    // Log the OTA library's internal error for debugging flash failures.
    DBG_printf("[OTA] Result: inf.code=%d  inf.available=%s  inf.version=%s\n",
               (int)inf.code, inf.available ? "true" : "false", inf.version.c_str());
    DBG_printf("[OTA] FreeSketchSpace=%d bytes\n", ESP.getFreeSketchSpace());

    if (Update.hasError()) {
        // Update.printError() writes to a Stream. Cannot use Serial (USB CDC) —
        // debug output goes to MySerial (UART1). Capture into String instead.
        String errStr;
        errStr.reserve(64);
        // getError() returns the numeric error code from ESP-IDF Update class
        uint8_t errCode = Update.getError();
        DBG_printf("[OTA] Update error code=%d\n", errCode);
        // Also try printing to MySerial directly
        DBG_printf("[OTA] Update.printError: ");
        Update.printError(MySerial);
        DBG_println("");
    } else {
        DBG_println("[OTA] Update: no error flagged");
    }

    if (inf.code == update_result::Success) {
        // inf.code=200 means server HAS a newer version. But this does NOT mean
        // the download succeeded — the library sets this before the download starts.
        // Check Update.hasError() to distinguish success from download failure.
        if (!Update.hasError()) {
            DBG_println("[OTA] Flash write OK — rebooting now...");
            DBG_flush();
            delay(200);
            ESP.restart();
            // Never reached
        } else {
            // Download/flash failed even though server had a newer version.
            _lastOtaCode = 900;   // custom code: flash_write_failed
            DBG_println("[OTA] Download/flash FAILED — see error above");
        }
    } else if (inf.code == update_result::AlreadyUpToDate ||
               inf.code == update_result::NoFirmwareExists) {
        DBG_printf("[OTA] No update available — server version=%s  local=%s\n",
                   inf.version.c_str(), FW_VERSION);
    } else {
        // ConnectError(0), DeviceUnauthorized(401), or unexpected code.
        // Store for _publishHealth() — it will include this in the health "errors" array
        // instead of polluting /status with a standalone message.
        _lastOtaCode = (int)inf.code;
        DBG_printf("[OTA] Failed — code=%d  (will appear in next /health errors[])\n",
                   (int)inf.code);
    }

    SPIFFS.end();   // release filesystem — not needed outside OTA
}

// =============================================================================
// WiFi connect + NTP sync
// Returns true  → connected (NTP sync attempted separately via _ntpSync)
//         false → failed within WIFI_MAX_ATTEMPTS
// =============================================================================
bool connectWiFi() {
    DBG_printf("\n[WiFi] Connecting to %s\n", nvs_ssid.c_str());
    WiFi.disconnect(true);    // force clean state — kills any in-progress connection
    delay(200);
    WiFi.mode(WIFI_STA);
    WiFi.begin(nvs_ssid.c_str(), nvs_pass.c_str());

    for (int i = 0; i < WIFI_MAX_ATTEMPTS; i++) {
        if (WiFi.status() == WL_CONNECTED) break;
        esp_task_wdt_reset();   // pet every 500 ms during WiFi connect
        delay(500);
        DBG_print(".");
    }

    if (WiFi.status() != WL_CONNECTED) {
        DBG_printf("\n[WiFi] Failed after %d attempts\n", WIFI_MAX_ATTEMPTS);
        return false;
    }

    DBG_printf("\n[WiFi] Connected  IP=%s  RSSI=%d dBm\n",
               WiFi.localIP().toString().c_str(), WiFi.RSSI());

    // NTP sync — 3 attempts × 5 s each, sets TZ to GMT+5:30
    _ntpSync();

    mqtt.setServer(mqttServer, mqttPort);
    mqtt.setBufferSize(MQTT_BUFFER_SIZE);
    mqtt.setCallback(mqttCallback);
    return true;
}

// =============================================================================
// MQTT connect
// Connects with LWT, publishes online presence, subscribes to /event
// Returns true → connected + subscribed
//         false → failed within MQTT_MAX_ATTEMPTS
// =============================================================================
bool connectMQTT() {
    mqtt_init_topics();
    String clientId  = "LLadr" + nvs_uid;
    String lwtPayload = "{\"did\":\"" + nvs_uid + "\",\"status\":\"offline\"}";

    for (int i = 0; i < MQTT_MAX_ATTEMPTS; i++) {
        DBG_printf("[MQTT] Attempt %d/%d  id=%s  server=%s:%d\n",
                   i + 1, MQTT_MAX_ATTEMPTS, clientId.c_str(),
                   mqttServer, mqttPort);

        if (mqtt.connect(clientId.c_str(), mqttUser, mqttPassword,
                         TOPIC_LWT, /*qos*/1, /*retain*/true,
                         lwtPayload.c_str())) {
            DBG_println("[MQTT] Connected");

            // Publish online presence (retained, QoS 1)
            String online = "{\"did\":\"" + nvs_uid + "\",\"status\":\"online\"}";
            mqtt.publish(TOPIC_LWT, online.c_str(), /*retain*/true);

            mqtt.subscribe(TOPIC_EVENT);
            DBG_printf("[MQTT] Subscribed: %s\n", TOPIC_EVENT);
            DBG_printf("[MQTT] Topics: %s | %s | %s | %s\n",
                       TOPIC_STATUS, TOPIC_HEALTH, TOPIC_LWT, TOPIC_RAW);
            return true;
        }

        DBG_printf("[MQTT] Failed rc=%d\n", mqtt.state());
        if (i < MQTT_MAX_ATTEMPTS - 1){ delay(1000);  esp_task_wdt_reset();   }
    }

    DBG_printf("[MQTT] Failed after %d attempts\n", MQTT_MAX_ATTEMPTS);
    return false;
}

// =============================================================================
// WiFi + MQTT disconnect (BATTERY_MODE — call before sleep)
// =============================================================================
void wifiDisconnect() {
    mqtt.disconnect();
    delay(300);              // allow MQTT DISCONNECT packet to reach broker before radio off
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(100);
    DBG_println("[WiFi] Disconnected, radio off");
}

// =============================================================================
// Battery mode report cycle  (called on every periodic timer wake)
//
// Every wake:              read SHT20 → store sample[wakeCount % nvs_resync_every]
// Every nvs_resync_every wakes: WiFi on → NTP sync → MQTT → check /event →
//                               publish accumulated samples → WiFi off
//
// Both intervals are runtime-configurable via MQTT and persisted to NVS:
//   WAKE=<seconds>   → nvs_wake_sec      (clamped 60..36000)
//   RESYNC=<n>       → nvs_resync_every  (clamped 1..WIFI_RESYNC_MAX)
// Defaults: wake=60s, resync_every=4 → WiFi resync every ~4 min at default rate.
// =============================================================================
void battery_mode_report_cycle() {

    led_on();   // LED on immediately at wake — off again in enter_light_sleep()

    // ── 0. Print internal RTC time on every wake ──────────────────────────────
    _rtc_print_status();   // defined in EVENT_HANDLER.h

    // ── 1. Read sensor (every wake) ───────────────────────────────────────────
    float sTemp = 0.0f, sHum = 0.0f;
    for (int i = 0; i < 3; i++) {
        sht20_read(&sTemp, &sHum);
        if (sTemp < 998.0f && sTemp > -40.0f) break;
        DBG_printf("[SHT20] Read attempt %d failed (%.1f) — retrying\n", i + 1, sTemp);
        sTemp = 0.0f; sHum = 0.0f;
        delay(200);
    }

    int slot = wakeCount % (int)nvs_resync_every;
    envBuffer[slot].temp = sTemp;
    envBuffer[slot].hum  = sHum;
    envBuffer[slot].time = _getNTPTime();   // internal RTC — valid from last NTP sync
    wakeCount++;

    // Write valid temperature to dedicated trend buffer.
    // 0.0f means all 3 SHT20 read attempts failed — skip so regression
    // is never contaminated by sensor failure values.
    if (sTemp != 0.0f) {
        trendBuf[trendCount % TREND_BUF_SIZE] = sTemp;
        trendCount++;
    }

    DBG_printf("[BATTERY] Wake %d — sample[%d]: %.1f°C  %.1f%%  %s  trend[%d]\n",
               wakeCount, slot, sTemp, sHum, envBuffer[slot].time.c_str(), trendCount);

    // ── 2. Evaluate event timing on EVERY wake (IR TX needs no WiFi) ──────────
    // On non-WiFi wakes this uses the internal RTC (accurate from last NTP sync).
    // On WiFi resync wakes this is called AFTER NTP sync (see step 5) for maximum
    // accuracy, so we skip it here for the resync path only.
    bool isResyncWake = (wakeCount % (int)nvs_resync_every == 0);

    if (!isResyncWake) {
        _evaluateAndExecuteEvent();
        nextWakeSec = _getNextEventBoundarySec();
        DBG_printf("[BATTERY] Sensor stored (%d/%d) — non-WiFi wake done  nextWake=%us\n",
                   wakeCount % (int)nvs_resync_every, (int)nvs_resync_every, nextWakeSec);
        return;
    }

    // ── 3. Resync wake: WiFi on → NTP sync → MQTT → /event → evaluate → publish
    DBG_printf("[BATTERY] Resync wake %d — starting WiFi+MQTT cycle\n", wakeCount);

    // ── 3a. Battery read — first thing before WiFi radio turns on ────────────
    // Radio is still off here so this captures the true resting voltage.
    // _publishHealth() (step 7) consumes this value — giving it fresh same-wake
    // battery data instead of the previous resync wake's stored reading.
    _readAndStoreBattery();

    // led_update() needs a continuous loop to produce a visible blink — calling
    // it once just toggles the state with no repeat, so it served no purpose here.
    // led_on() (called above) already keeps the LED on while connecting.
    if (!connectWiFi()) {
        DBG_println("[BATTERY] WiFi failed — going back to sleep");
        wifiDisconnect();
        // Still try event evaluation with (possibly drifted) internal RTC — WiFi off so no interference
        _evaluateAndExecuteEvent();
        nextWakeSec = _getNextEventBoundarySec();
        return;
    }
    // NTP sync has now updated the ESP RTC — evaluate with corrected time

    if (!connectMQTT()) {
        DBG_println("[BATTERY] MQTT failed — evaluating event then going back to sleep");
        wifiDisconnect();
        _evaluateAndExecuteEvent();
        nextWakeSec = _getNextEventBoundarySec();
        return;
    }
    led_update(true, true);     // solid ON — WiFi + MQTT connected

    // ── 3b. Flush pending event_status from a previous non-WiFi wake ─────────
    // If the event fired (ON or end) on a non-WiFi wake, the status JSON was queued
    // because MQTT was disconnected. Now that MQTT is connected, publish it.
    if (_pendingEventStatusJson.length() > 0) {
        mqtt.publish(TOPIC_STATUS, _pendingEventStatusJson.c_str());
        DBG_printf("[MQTT] Flushed pending event_status (%u bytes)\n",
                   _pendingEventStatusJson.length());
        _pendingEventStatusJson = "";
    }

    // ── 4. 5-second window for broker to deliver retained /event message ───────
    // Retained messages arrive within ~200ms; 5s gives headroom for slow brokers.
    // Callback updates currentEvent if a new (or same non-deduped) event arrives.
    DBG_println("[MQTT] Waiting 5s for retained /event...");
    unsigned long cmdDeadline = millis() + 5000UL;
    while (millis() < cmdDeadline) {
        mqtt.loop();
        delay(50);
            esp_task_wdt_reset();   // ← add here
    }
    DBG_println("[MQTT] /event window closed");

    // ── 5. Publish accumulated heartbeat ─────────────────────────────────────
    int lastSlot = (wakeCount - 1) % (int)nvs_resync_every;   // = nvs_resync_every - 1
    bool _sht20Err = (envBuffer[lastSlot].temp == 0.0f && envBuffer[lastSlot].hum == 0.0f);
    _publishHeartbeatStatusMulti(_sht20Err);

    // ── 6. OTA — only when backend sent "update1" via MQTT ──────────────────
    // Runs BEFORE health so any error lands in the same health publish.
    if (_otaTriggered) {
        _runOTA();   // stores failure code in _lastOtaCode if it fails
    }

    // ── 7. Publish health — includes sht20 + ota error flags if present ────────
    _publishHealth(envBuffer[lastSlot].temp, envBuffer[lastSlot].hum,
                   envBuffer[lastSlot].time, _sht20Err);

    wifiDisconnect();

    // ── 8. Evaluate event with WiFi off — zero radio interference on IR TX ────
    // _publishEventStatus() queues to _pendingEventStatusJson (MQTT offline now).
    // Flushed at step 3b on the next resync wake.
    _evaluateAndExecuteEvent();
    nextWakeSec = _getNextEventBoundarySec();
}

// =============================================================================
// EVENT_HANDLER.h — included here, at the bottom, so it sees all symbols
// defined above: mqtt, TOPIC_*, MQTT_BUFFER_SIZE, FW_VERSION, _otaTriggered,
// CurrentEvent/currentEvent, _getNTPTime(), _parseIso8601(), nvs_*, etc.
// Provides: _learnMode, _rtc_print_status(), _publishStatusEvent(),
//           handleMqttMessage(), _evaluateAndExecuteEvent()
// =============================================================================
#include "EVENT_HANDLER.h"
