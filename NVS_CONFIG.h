#pragma once
#include <Preferences.h>

// ── NVS namespace ─────────────────────────────────────────────────────────────
#define NVS_NAMESPACE       "irtrace"
#define NVS_DEFAULT_VARIANT  1          // AC_MITSU_112
#define NVS_DEFAULT_UID     "001"
#define NVS_DEFAULT_WAKE    600u       // default 10 min (in seconds)
#define NVS_DEFAULT_RESYNC   6u        // default: WiFi resync every 6 wakes (= 60 min at default wake)
#define WIFI_RESYNC_MAX     20u        // hard upper limit for nvs_resync_every (sizes envBuffer[])
#define NVS_DEFAULT_SSID    "IR_WIFI"
#define NVS_DEFAULT_PASS    "IR_PASSWORD"

// ── NVS globals — populated by nvs_load(), read by all modules ───────────────
String   nvs_ssid     = NVS_DEFAULT_SSID;
String   nvs_pass     = NVS_DEFAULT_PASS;
uint8_t  nvs_variant  = NVS_DEFAULT_VARIANT;
String   nvs_uid      = NVS_DEFAULT_UID;
uint32_t nvs_wake_sec     = NVS_DEFAULT_WAKE;
uint32_t nvs_resync_every = NVS_DEFAULT_RESYNC;
String   nvs_last_uid     = "";         // last /cmd UID executed — persisted for power-cycle dedup
bool     nvs_valid    = false;          // true only after first successful save
uint32_t nvs_boot_count   = 0;         // total full power-on/reset boots — persisted in NVS
bool     nvs_ir_valid     = false;      // true if a valid IR RX state has been saved to NVS

// ── Event NVS globals — populated by nvs_load(), restored to currentEvent in setup() ──
bool     nvs_ev_valid   = false;   // true if a valid event snapshot exists in NVS
String   nvs_ev_id      = "";      // eventId
int64_t  nvs_ev_start   = 0;      // startEpoch (UTC)
int64_t  nvs_ev_end     = 0;      // endEpoch   (UTC)
uint8_t  nvs_ev_sp      = 24;     // setPoint temperature
bool     nvs_ev_onsent  = false;   // IR ON was transmitted
bool     nvs_ev_endact  = false;   // end-time action executed
bool     nvs_ev_owrt    = false;   // user overrode AC during event
uint8_t  nvs_ev_pretemp = 24;     // pre-event AC temperature
uint8_t  nvs_ev_prepwr  = 2;      // pre-event power: 0=OFF 1=ON 2=unknown
uint32_t nvs_ev_preirc  = 0;      // pre-event irCount snapshot
bool     nvs_ev_skip    = false;   // tentative skip — retries on new IR
bool     nvs_ev_hblk    = false;   // hard-blocked — no retry

// ── Internal Preferences instance ────────────────────────────────────────────
#if NVS_ENABLED
static Preferences _nvs_prefs;
#endif

// ── UID helpers ───────────────────────────────────────────────────────────────
// Enforces 3-digit zero-padded numeric format: "5" → "005", "42" → "042"
static String _pad_uid(const String& raw) {
    long val = raw.toInt();
    if (val < 1)   val = 1;
    if (val > 999) val = 999;
    char buf[4];
    snprintf(buf, sizeof(buf), "%03ld", val);
    return String(buf);
}

// ============================================================
// nvs_load() — call once at boot before any module uses creds
// Returns true if a valid config exists, false on first boot.
// ============================================================
bool nvs_load() {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/true);
    nvs_valid    = _nvs_prefs.getBool  ("valid",    false);
    nvs_ssid     = _nvs_prefs.getString("ssid",     NVS_DEFAULT_SSID);
    nvs_pass     = _nvs_prefs.getString("pass",     NVS_DEFAULT_PASS);
    nvs_variant  = _nvs_prefs.getUChar ("variant",  NVS_DEFAULT_VARIANT);
    // Safety clamp — kVariantRx[] is sized for indices 0-84 (85 entries).
    // Any value above 84 is outside all known variant tables.  Without this
    // clamp a corrupt NVS value would cause Handle_AC() to hit its default:
    // case, silently skip IR TX, and still mark the event as "ongoing/completed".
    if (nvs_variant > 84) nvs_variant = NVS_DEFAULT_VARIANT;
    nvs_uid      = _nvs_prefs.getString("uid",      NVS_DEFAULT_UID);
    nvs_wake_sec     = _nvs_prefs.getUInt  ("wake_sec",  NVS_DEFAULT_WAKE);
    // Safety clamp on load — save path enforces [60..36000] but NVS can return 0
    // or garbage on a corrupt partition.  A value of 0 passes
    // esp_sleep_enable_timer_wakeup(0) which DISABLES the timer wakeup source on
    // ESP-IDF v5.x — device then only wakes on IR GPIO, never does WiFi syncs,
    // appears permanently offline.  A huge value creates a 136-year sleep window.
    if (nvs_wake_sec < 60 || nvs_wake_sec > 36000)
        nvs_wake_sec = NVS_DEFAULT_WAKE;
    nvs_resync_every = _nvs_prefs.getUInt  ("resync_ev", NVS_DEFAULT_RESYNC);
    // Safety clamp on load — save path enforces [1..WIFI_RESYNC_MAX] but NVS can
    // return 0 on a corrupt partition or first boot before any save has run.
    // A zero here causes modulo-by-zero crashes in battery_mode_report_cycle()
    // (MQTT.h lines 745/758) and out-of-bounds envBuffer writes if > WIFI_RESYNC_MAX.
    if (nvs_resync_every < 1 || nvs_resync_every > WIFI_RESYNC_MAX)
        nvs_resync_every = NVS_DEFAULT_RESYNC;
    nvs_last_uid     = _nvs_prefs.getString("last_uid",  "");
    nvs_boot_count   = _nvs_prefs.getUInt  ("boot_cnt",  0);

    // ── IR RX state restore ───────────────────────────────────────────────────
    // ir_valid is written last during save — if 0, a previous partial write
    // occurred; skip restore and leave Ac_Remote at defaults.
    nvs_ir_valid = (_nvs_prefs.getUChar("ir_valid", 0) == 1);
    if (nvs_ir_valid) {
        uint8_t pw          = _nvs_prefs.getUChar ("ir_power", 2);
        Ac_Remote.temp      = _nvs_prefs.getUChar ("ir_temp",  24);
        Ac_Remote.power     = (pw == 1) ? "ON" : (pw == 0) ? "OFF" : "";
        Ac_Remote.timestamp = _nvs_prefs.getString("ir_ts",    "");
        Ac_Remote.irCount   = _nvs_prefs.getUInt  ("ir_count", 0);
        Ac_Remote.valid     = (pw != 2);   // valid only if power state is known
    }

    // ── Event state restore ───────────────────────────────────────────────────
    // ev_valid is written last during save — if 0, skip restore.
    // currentEvent is defined in MQTT.h (static) — populated in setup() from
    // these nvs_ev_* globals after all headers are in scope.
    nvs_ev_valid   = (_nvs_prefs.getBool  ("ev_valid",   false));
    nvs_ev_id      =  _nvs_prefs.getString("ev_id",      "");
    nvs_ev_start   =  _nvs_prefs.getLong64("ev_start",   0);
    nvs_ev_end     =  _nvs_prefs.getLong64("ev_end",     0);
    nvs_ev_sp      =  _nvs_prefs.getUChar ("ev_sp",      24);
    nvs_ev_onsent  =  _nvs_prefs.getBool  ("ev_onsent",  false);
    nvs_ev_endact  =  _nvs_prefs.getBool  ("ev_endact",  false);
    nvs_ev_owrt    =  _nvs_prefs.getBool  ("ev_owrt",    false);
    nvs_ev_pretemp =  _nvs_prefs.getUChar ("ev_pretemp", 24);
    nvs_ev_prepwr  =  _nvs_prefs.getUChar ("ev_prepwr",  2);
    nvs_ev_preirc  =  _nvs_prefs.getUInt  ("ev_preirc",  0);
    nvs_ev_skip    =  _nvs_prefs.getBool  ("ev_skip",    false);
    nvs_ev_hblk    =  _nvs_prefs.getBool  ("ev_hblk",    false);

    _nvs_prefs.end();
    return nvs_valid;
#else
    DBG_println("[NVS] Disabled — using hardcoded defaults");
    return false;
#endif
}

// ============================================================
// nvs_save_user() — called by config portal on /save
// Writes WiFi credentials and AC variant, sets valid=true.
// ============================================================
void nvs_save_user(const String& ssid, const String& pass, uint8_t variant) {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putString("ssid",    ssid);
    _nvs_prefs.putString("pass",    pass);
    _nvs_prefs.putUChar ("variant", variant);
    _nvs_prefs.putBool  ("valid",   true);
    _nvs_prefs.end();
#endif
    // Update live globals so the rest of this boot can use them immediately
    nvs_ssid    = ssid;
    nvs_pass    = pass;
    nvs_variant = variant;
    nvs_valid   = true;
    DBG_printf("[NVS] User saved: ssid=%s  variant=%d\n", ssid.c_str(), variant);
}

// ============================================================
// nvs_save_admin() — called by config portal on /admin/save
// Writes admin-only parameters (uid, wake interval).
// Does NOT touch valid flag or user credentials.
// ============================================================
void nvs_save_admin(const String& uid, uint32_t wake_sec) {
    // Clamp wake interval: 1 min (60s) … 600 min (36000s)
    if (wake_sec < 60)    wake_sec = 60;
    if (wake_sec > 36000) wake_sec = 36000;

    String paddedUid = _pad_uid(uid);   // enforce 3-digit numeric

#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putString("uid",      paddedUid);
    _nvs_prefs.putUInt  ("wake_sec", wake_sec);
    _nvs_prefs.end();
#endif
    nvs_uid      = paddedUid;
    nvs_wake_sec = wake_sec;
    DBG_printf("[NVS] Admin saved: uid=%s  wake_sec=%u\n", paddedUid.c_str(), wake_sec);
}

// ============================================================
// nvs_save_last_uid() — persist the last-executed /cmd UID
// Called by MQTT.h each time a new /cmd UID is processed.
// Survives power cycles so a retained broker message is not
// re-executed after an unexpected reboot.
// ============================================================
// ============================================================
// nvs_inc_boot_count() — increment and persist boot counter
// Call once per full reset/power-on boot (not on sleep-wake).
// ============================================================
void nvs_inc_boot_count() {
    nvs_boot_count++;
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putUInt("boot_cnt", nvs_boot_count);
    _nvs_prefs.end();
#endif
    DBG_printf("[NVS] boot_count incremented: %u\n", nvs_boot_count);
}

// ============================================================
// nvs_save_last_uid() — persist the last-executed /cmd UID
// Called by MQTT.h each time a new /cmd UID is processed.
// Survives power cycles so a retained broker message is not
// re-executed after an unexpected reboot.
// ============================================================
void nvs_save_last_uid(const String& uid) {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putString("last_uid", uid);
    _nvs_prefs.end();
#endif
    nvs_last_uid = uid;
    DBG_printf("[NVS] last_uid saved: %s\n", uid.c_str());
}

// ============================================================
// nvs_save_resync_every() — persist the WiFi resync interval
// Called by handleMqttMessage() on RESYNC= command.
// Clamped to [1 … WIFI_RESYNC_MAX] to match envBuffer[] size.
// ============================================================
void nvs_save_resync_every(uint32_t resync) {
    if (resync < 1)               resync = 1;
    if (resync > WIFI_RESYNC_MAX) resync = WIFI_RESYNC_MAX;
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putUInt("resync_ev", resync);
    _nvs_prefs.end();
#endif
    nvs_resync_every = resync;
    DBG_printf("[NVS] resync_every saved: %u wakes\n", resync);
}

// ============================================================
// nvs_save_ir_state() — persist last decoded IR RX state
// Called from IR_RECEIVER.h when the 5-second awake window expires.
// Write order: data keys first, ir_valid last — protects against
// partial-write corruption on power loss mid-save.
// Guard: only call when Ac_Remote.valid == true.
// ============================================================
void nvs_save_ir_state(uint8_t temp, const String& power, const String& ts, uint32_t count) {
    // Encode power String → uint8_t:  1=ON  0=OFF  2=unknown("")
    uint8_t pw = (power == "ON") ? 1 : (power == "OFF") ? 0 : 2;
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putUChar ("ir_temp",  temp);
    _nvs_prefs.putUChar ("ir_power", pw);
    _nvs_prefs.putString("ir_ts",    ts);
    _nvs_prefs.putUInt  ("ir_count", count);
    _nvs_prefs.putUChar ("ir_valid", 1);   // written last — marks save complete
    _nvs_prefs.end();
#endif
    nvs_ir_valid = true;
    DBG_printf("[NVS] IR state saved → temp=%d  power=%s  ts=%s  irCount=%lu\n",
               temp, power.c_str(), ts.c_str(), (unsigned long)count);
}

// ============================================================
// nvs_save_event_state() — persist full currentEvent snapshot
// Called from EVENT_HANDLER.h on every state change:
//   • new event received        (valid=true, flags all false/empty)
//   • IR ON transmitted         (onSent=true, preEvent* populated)
//   • override detected         (overwritten=true)
//   • end-time acted            (endActed=true)
// Always writes all fields; ev_valid written last for safety.
// ============================================================
void nvs_save_event_state(
    bool valid, const String& eventId,
    int64_t startEpoch, int64_t endEpoch, uint8_t setPoint,
    bool onSent, bool endActed, bool overwritten,
    uint8_t preEventTemp, const String& preEventPower, uint32_t preEventIrCount,
    bool skipped = false, bool hardBlocked = false)
{
    // Encode preEventPower String → uint8_t: 1=ON  0=OFF  2=unknown("")
    uint8_t pw = (preEventPower == "ON") ? 1 : (preEventPower == "OFF") ? 0 : 2;
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.putString("ev_id",      eventId);
    _nvs_prefs.putLong64("ev_start",   startEpoch);
    _nvs_prefs.putLong64("ev_end",     endEpoch);
    _nvs_prefs.putUChar ("ev_sp",      setPoint);
    _nvs_prefs.putBool  ("ev_onsent",  onSent);
    _nvs_prefs.putBool  ("ev_endact",  endActed);
    _nvs_prefs.putBool  ("ev_owrt",    overwritten);
    _nvs_prefs.putUChar ("ev_pretemp", preEventTemp);
    _nvs_prefs.putUChar ("ev_prepwr",  pw);
    _nvs_prefs.putUInt  ("ev_preirc",  preEventIrCount);
    _nvs_prefs.putBool  ("ev_skip",    skipped);
    _nvs_prefs.putBool  ("ev_hblk",    hardBlocked);
    _nvs_prefs.putBool  ("ev_valid",   valid);   // written last — marks save complete
    _nvs_prefs.end();
#endif
    // Update globals so they always reflect the latest save
    nvs_ev_valid   = valid;
    nvs_ev_id      = eventId;
    nvs_ev_start   = startEpoch;
    nvs_ev_end     = endEpoch;
    nvs_ev_sp      = setPoint;
    nvs_ev_onsent  = onSent;
    nvs_ev_endact  = endActed;
    nvs_ev_owrt    = overwritten;
    nvs_ev_pretemp = preEventTemp;
    nvs_ev_prepwr  = pw;
    nvs_ev_preirc  = preEventIrCount;
    nvs_ev_skip    = skipped;
    nvs_ev_hblk    = hardBlocked;
    DBG_printf("[NVS] Event saved → id=%s  onSent=%d  endActed=%d  overwritten=%d  skip=%d  hblk=%d\n",
               eventId.c_str(), onSent, endActed, overwritten, skipped, hardBlocked);
}

// ============================================================
// nvs_load_ctrl() — read the BLE-saved "ctrl" key from NVS.
// Called in setup() after nvs_load() to restore gCtrlMode for
// the EVENT_HANDLER.h learned-fallback path (Phase 3).
// Returns the raw uint8_t value (0=PROTOCOL, 1=LEARNED, 0xFF=not set).
// ============================================================
uint8_t nvs_load_ctrl() {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/true);
    uint8_t ctrl = _nvs_prefs.getUChar("ctrl", 0xFF);
    _nvs_prefs.end();
    return ctrl;
#else
    return 0xFF;
#endif
}

// ============================================================
// nvs_clear() — factory reset, clears all stored keys
// ============================================================
void nvs_clear() {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/false);
    _nvs_prefs.clear();
    _nvs_prefs.end();
#endif
    nvs_ssid     = NVS_DEFAULT_SSID;
    nvs_pass     = NVS_DEFAULT_PASS;
    nvs_variant  = NVS_DEFAULT_VARIANT;
    nvs_uid      = NVS_DEFAULT_UID;
    nvs_wake_sec     = NVS_DEFAULT_WAKE;
    nvs_resync_every = NVS_DEFAULT_RESYNC;
    nvs_last_uid     = "";
    nvs_boot_count   = 0;
    nvs_valid        = false;
    nvs_ir_valid     = false;
    nvs_ev_valid     = false;
    nvs_ev_id        = "";
    nvs_ev_start     = 0;
    nvs_ev_end       = 0;
    nvs_ev_sp        = 24;
    nvs_ev_onsent    = false;
    nvs_ev_endact    = false;
    nvs_ev_owrt      = false;
    nvs_ev_pretemp   = 24;
    nvs_ev_prepwr    = 2;
    nvs_ev_preirc    = 0;
    nvs_ev_skip      = false;
    nvs_ev_hblk      = false;
    DBG_println("[NVS] Cleared — factory reset");
}

// ============================================================
// ── BLE CONFIG additions (Phase 2) ───────────────────────────
//
// These helpers share the "irtrace" NVS namespace with the
// existing nvs_load()/nvs_save_*() functions so that config
// saved via BLE is immediately read by the normal runtime after
// ESP.restart().
//
// All BLE save functions also write "valid"=true so that
// nvs_load() sees nvs_valid=true on the next boot.
//
// gPrefs and gStored* are defined in BLE_CONFIG.h (included
// later).  The extern declarations here let the static functions
// below compile before those definitions are seen.
// ============================================================

// ── Constants re-used by BLE_CONFIG.h ────────────────────────
#define CFG_NAMESPACE         NVS_NAMESPACE      // "irtrace"
#define CFG_DEFAULT_UID       NVS_DEFAULT_UID    // "001"
#define CFG_DEFAULT_WAKE_SEC  NVS_DEFAULT_WAKE   // 600u
#define CFG_DEFAULT_CTRL_MODE 0u                 // CTRL_PROTOCOL
#define CFG_ADMIN_PASS        "1234admin"
#define IRLEARN_PARTITION     "irlearn"           // matches partitions.csv

// ── BLE globals — defined in BLE_CONFIG.h ────────────────────
extern Preferences  gPrefs;
extern String       gStoredUid;
extern uint32_t     gStoredWakeSec;
extern String       gStoredWifiSsid;
extern String       gStoredWifiPass;
extern uint8_t      gStoredCtrlMode;
extern uint8_t      gStoredEvtMode;

// ── UID formatter shared by BLE and main NVS helpers ─────────
static String nvsConfigPadUid(const String& raw) {
    long val = raw.toInt();
    if (val < 1)   val = 1;
    if (val > 999) val = 999;
    char buf[4];
    snprintf(buf, sizeof(buf), "%03ld", val);
    return String(buf);
}

// ── BLE startup config load ───────────────────────────────────
// Populates gStored* globals from NVS.  storedVariantOut
// receives the saved variant (0xFF = key absent / never set).
static void loadStoredConfig(uint8_t* storedVariantOut) {
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/true)) {
        DBG_println(F("[CFG] NVS open failed for read"));
        if (storedVariantOut) *storedVariantOut = 0xFF;
        return;
    }
    gStoredWifiSsid = gPrefs.getString("ssid", "");
    gStoredWifiPass = gPrefs.getString("pass", "");
    if (storedVariantOut)
        *storedVariantOut = gPrefs.getUChar("variant", 1);
    gStoredCtrlMode = gPrefs.getUChar("ctrl",     CFG_DEFAULT_CTRL_MODE);
    gStoredEvtMode  = gPrefs.getUChar("ev_mode",  1u);  // default EVENT_SMART when key absent
    gStoredUid      = nvsConfigPadUid(gPrefs.getString("uid",      CFG_DEFAULT_UID));
    gStoredWakeSec  = gPrefs.getUInt ("wake_sec", CFG_DEFAULT_WAKE_SEC);
    gPrefs.end();

    if (gStoredCtrlMode > 1u)        gStoredCtrlMode = CFG_DEFAULT_CTRL_MODE;
    if (gStoredEvtMode  > 1u)        gStoredEvtMode  = 0u;
    if (gStoredWakeSec  < 60u)       gStoredWakeSec  = 60u;
    if (gStoredWakeSec  > 36000u)    gStoredWakeSec  = 36000u;
}

// ── BLE config save helpers ───────────────────────────────────

static bool saveWifiConfig(const String& ssid, const String& pass) {
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/false)) {
        DBG_println(F("[CFG] NVS open failed for Wi-Fi save"));
        return false;
    }
    gPrefs.putString("ssid",  ssid);
    gPrefs.putString("pass",  pass);
    gPrefs.putBool  ("valid", true);   // nvs_load() checks this key
    const bool ok = (gPrefs.getString("ssid", "") == ssid) &&
                    (gPrefs.getString("pass", "") == pass);
    gPrefs.end();
    if (!ok) return false;
    gStoredWifiSsid = ssid;
    gStoredWifiPass = pass;
    return true;
}

static bool saveVariantConfig(uint8_t variant) {
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/false)) {
        DBG_println(F("[CFG] NVS open failed for variant save"));
        return false;
    }
    gPrefs.putUChar("variant", variant);
    const bool ok = (gPrefs.getUChar("variant", 0xFF) == variant);
    gPrefs.end();
    return ok;
}

static bool saveCtrlModeConfig(uint8_t mode) {
    if (mode > 1u) mode = CFG_DEFAULT_CTRL_MODE;
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/false)) {
        DBG_println(F("[CFG] NVS open failed for ctrl mode save"));
        return false;
    }
    gPrefs.putUChar("ctrl", mode);
    const bool ok = (gPrefs.getUChar("ctrl", 0xFF) == mode);
    gPrefs.end();
    if (!ok) return false;
    gStoredCtrlMode = mode;
    return true;
}

// ============================================================
// saveEventModeConfig() — persist gEventMode to NVS key "ev_mode"
// Called by BLE_CONFIG.h EVT:MODE deferred job handler.
// ============================================================
static bool saveEventModeConfig(uint8_t mode) {
    if (mode > 1u) mode = 0u;   // clamp: unknown → EVENT_SIMPLE
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/false)) {
        DBG_println(F("[CFG] NVS open failed for event mode save"));
        return false;
    }
    gPrefs.putUChar("ev_mode", mode);
    const bool ok = (gPrefs.getUChar("ev_mode", 0xFF) == mode);
    gPrefs.end();
    if (!ok) return false;
    gStoredEvtMode = mode;
    return true;
}

// ============================================================
// nvs_load_event_mode() — read "ev_mode" key from NVS.
// Returns 0=EVENT_SIMPLE, 1=EVENT_SMART, 0xFF=not set.
// ============================================================
uint8_t nvs_load_event_mode() {
#if NVS_ENABLED
    _nvs_prefs.begin(NVS_NAMESPACE, /*readOnly=*/true);
    uint8_t m = _nvs_prefs.getUChar("ev_mode", 1u);   // default EVENT_SMART when key absent
    _nvs_prefs.end();
    return m;
#else
    return 0xFF;
#endif
}

static bool saveAdminConfig(const String& uid, uint32_t wakeSec) {
    const String paddedUid = nvsConfigPadUid(uid);
    if (wakeSec < 60u)    wakeSec = 60u;
    if (wakeSec > 36000u) wakeSec = 36000u;
    if (!gPrefs.begin(CFG_NAMESPACE, /*readOnly=*/false)) {
        DBG_println(F("[CFG] NVS open failed for admin save"));
        return false;
    }
    gPrefs.putString("uid",      paddedUid);
    gPrefs.putUInt  ("wake_sec", wakeSec);
    const bool ok = (gPrefs.getString("uid",      "") == paddedUid) &&
                    (gPrefs.getUInt  ("wake_sec", 0)  == wakeSec);
    gPrefs.end();
    if (!ok) return false;
    gStoredUid     = paddedUid;
    gStoredWakeSec = wakeSec;
    return true;
}

// ── Learned IR NVS helpers — "irlearn" partition ──────────────
// Used by IR_LEARN.h (included after NVS_CONFIG.h).
// Each function opens its own Preferences handle and closes it
// before returning — gPrefs is never involved here.

static bool learnNvsSaveBlob(const char* key, const uint8_t* data, size_t len) {
    Preferences lp;
    if (!lp.begin(IRLEARN_PARTITION, /*readOnly=*/false, IRLEARN_PARTITION)) {
        DBG_printf("[LEARN NVS] Open failed for write (key=%s)\n", key);
        return false;
    }
    const size_t written = lp.putBytes(key, data, len);
    lp.end();
    if (written != len) {
        DBG_printf("[LEARN NVS] Partial write: %u/%u bytes (key=%s)\n",
                   (unsigned)written, (unsigned)len, key);
        return false;
    }
    return true;
}

static size_t learnNvsLoadBlob(const char* key, uint8_t* buf, size_t bufLen) {
    Preferences lp;
    if (!lp.begin(IRLEARN_PARTITION, /*readOnly=*/true, IRLEARN_PARTITION)) return 0;
    const size_t n = lp.getBytes(key, buf, bufLen);
    lp.end();
    return n;
}

static bool learnNvsEraseKey(const char* key) {
    Preferences lp;
    if (!lp.begin(IRLEARN_PARTITION, /*readOnly=*/false, IRLEARN_PARTITION)) return false;
    const bool ok = lp.remove(key);
    lp.end();
    return ok;
}

static bool learnNvsKeyExists(const char* key) {
    Preferences lp;
    if (!lp.begin(IRLEARN_PARTITION, /*readOnly=*/true, IRLEARN_PARTITION)) return false;
    const bool exists = lp.isKey(key);
    lp.end();
    return exists;
}
