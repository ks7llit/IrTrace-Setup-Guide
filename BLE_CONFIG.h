#pragma once
// BLE_CONFIG.h — NimBLE-based configuration portal for IrTrace Main firmware.
// Replaces CONFIG_PORTAL.h (WiFi AP captive portal) on ESP_RST_POWERON.
//
// Entry point (called from setup() on POWERON):
//   learnInit();         // call BEFORE run_ble_config()
//   run_ble_config();    // blocking — exits only via ESP.restart()
//
// Include order required in .ino:
//   NVS_CONFIG.h → LED_INDICATOR.h → IRsendRMT.h → IR_TRANSMITTER.h →
//   IR_RECEIVER.h → IR_LEARN.h → BLE_CONFIG.h
//
// LED: uses LED_PIN (from LED_INDICATOR.h, GPIO10).
//   led_ir_burst() is NOT redefined here; the blocking 4×40ms version from
//   LED_INDICATOR.h is used.  gLedIrPending is never set in the Main firmware
//   (it exists only for pumpLed() structural completeness).
//
// IR receiver: ble_irrecv (standard IRrecv on GPIO3) is active only during
//   BLE config mode.  The hybrid ISR from IR_RECEIVER.h is detached first.
//
// NVS: "irtrace" namespace shared with main runtime (see NVS_CONFIG.h).
//   BLE save commands write "valid"=true so nvs_load() sees a valid config.

#include "IR_DEFS.h"       // IR_TIMEOUT_MS, IR_MAX_EDGES — must precede kBleTimeout definition
#include <NimBLEDevice.h>
#include <IRrecv.h>
#include <IRac.h>
#include <IRtext.h>
#include <IRutils.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <esp_coexist.h>   // esp_coex_preference_set — requires CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y (confirmed in sdkconfig)
#include "esp_timer.h"     // esp_timer_create/start — BLE config hardware guardian timer

// ── BLE UUIDs and device name ─────────────────────────────────────────────────
// The actual advertised name is built at runtime as "IrTrace-<UID>" (e.g. "IrTrace-042").
// This lets users identify which device is theirs when multiple are nearby.
// The UID comes from gStoredUid (loaded by loadStoredConfig before setupBle()).
#define BLE_DEVICE_NAME_PREFIX  "IrTrace-"     // runtime suffix = gStoredUid (3 digits)
#define BLE_DEVICE_NAME         "IrTrace-BLE"  // fallback / compile-time default only
#define BLE_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define IRTRACE_BLE_FW_VERSION "v@.0.0"

// ── BLE globals — extern-declared in NVS_CONFIG.h ────────────────────────────
// Definition point is here; NVS save functions (in NVS_CONFIG.h) use these.
Preferences  gPrefs;
String       gStoredUid      = CFG_DEFAULT_UID;
uint32_t     gStoredWakeSec  = CFG_DEFAULT_WAKE_SEC;
String       gStoredWifiSsid = "";
String       gStoredWifiPass = "";
uint8_t      gStoredCtrlMode = CFG_DEFAULT_CTRL_MODE;
uint8_t      gStoredEvtMode  = 1u;   // 0=EVENT_SIMPLE  1=EVENT_SMART  (default SMART)

// ── BLE state ─────────────────────────────────────────────────────────────────
static NimBLECharacteristic* gTxChar          = nullptr;
static bool                  gBleConnected    = false;
static bool                  gNeedsAdvRestart = false;
static bool                  gAdminUnlocked   = false;

// ── Config portal timeout tracking ───────────────────────────────────────────
// kAdvTimeoutMs   — max wait for a client while advertising (no connection made).
// kInactTimeoutMs — max idle time after connecting with no incoming command.
// Both paths call ESP.restart() → ESP_RST_SW → next boot skips BLE portal
// and goes straight to normal sleep-wake operation.
static const unsigned long kAdvTimeoutMs   = 60UL  * 1000UL;  // 1 minute
static const unsigned long kInactTimeoutMs = 5UL * 60UL * 1000UL;  // 5 minutes
static unsigned long       gAdvStartMs     = 0;  // set when adv starts; reset on disconnect
static unsigned long       gLastActivityMs = 0;  // reset on connect + every BLE command

// ── LED state machine enums ───────────────────────────────────────────────────
// Declared at file scope so BleRxCB and BleServerCB can pass them to setLedBase.
enum LedBase    : uint8_t { LED_WIFI_SCAN, LED_BLE_ADV, LED_BLE_CONN, LED_FIND_RX };
enum LedOverlay : uint8_t { LED_OVL_NONE, LED_OVL_IR, LED_OVL_SUBMIT };

// Pending flags consumed by pumpLed() in the config loop.
// gLedIrPending: set by led_ir_burst() in the BLE standalone firmware.
// In the Main firmware, led_ir_burst() (from LED_INDICATOR.h) is blocking and
// does NOT set this flag — so the IR overlay never fires from pumpLed().
// Visual feedback still comes from the 4×40ms blocking flash.
static bool          gLedIrPending     = false;
static bool          gLedSubmitPending = false;

static LedBase       gLedBase     = LED_WIFI_SCAN;
static LedOverlay    gLedOverlay  = LED_OVL_NONE;
static uint8_t       gLedOvlStep  = 0;
static uint8_t       gLedBaseStep = 0;
static unsigned long gLedNextMs   = 0;

// ── BLE notify queue ─────────────────────────────────────────────────────────
static const uint8_t BLE_NOTIFY_QUEUE_LEN = 48;
static const size_t  BLE_NOTIFY_MAX_LEN   = 160;
struct BleNotifyMsg { char text[BLE_NOTIFY_MAX_LEN]; };
static QueueHandle_t  gBleNotifyQueue   = nullptr;
static unsigned long  gBleNextNotifyMs  = 0;

// ── Find-receiver mode ────────────────────────────────────────────────────────
static bool          gFindRxActive = false;
static unsigned long gFindRxNextMs = 0;

// ── TX job queue ──────────────────────────────────────────────────────────────
struct TxJob { uint8_t temp; uint8_t power; };
enum : uint8_t { TX_POWER_KEEP = 0, TX_POWER_ON = 1, TX_POWER_OFF = 2 };
static const uint8_t TX_JOB_QUEUE_LEN = 4;
static QueueHandle_t gTxJobQueue = nullptr;
static uint8_t       gTxRepeat   = 1;
static int           gTxTemp     = 24;

// ── Deferred job queue ────────────────────────────────────────────────────────
enum DeferredJobType : uint8_t {
    JOB_WIFI_SAVE,
    JOB_ADMIN_SAVE,
    JOB_VARIANT_SAVE,
    JOB_CTRL_MODE_SAVE,
    JOB_EVT_MODE_SAVE,
    JOB_LEARN_SAVE,
    JOB_LEARN_DISCARD,
    JOB_LEARN_DELETE,
    JOB_LEARN_DELETE_ALL,
};
struct DeferredJob {
    DeferredJobType type;
    char     ssid[33];
    char     pass[65];
    char     uid[4];
    uint32_t wakeSec;
    uint8_t  variant;
    uint8_t  mode;
    uint8_t  evtMode;
    uint8_t  slot;
};
static const uint8_t DEFERRED_JOB_QUEUE_LEN = 8;
static QueueHandle_t gDeferredJobQueue = nullptr;

// Learn replay — set by BleRxCB (LRN:REPLAY), consumed by executeTx()
static bool    gLearnReplayPending = false;
static uint8_t gLearnReplaySlot    = 0xFF;

// ── WiFi scan storage ─────────────────────────────────────────────────────────
struct ScannedNet { String ssid; int32_t rssi; uint8_t encryption; };
static ScannedNet gWifiList[10];
static uint8_t    gWifiCount       = 0;
static bool       gWifiScanPending = false;
static bool       gWifiSendPending = false;

// ── IRrecv for BLE config mode ────────────────────────────────────────────────
// Active only inside run_ble_config().  NOT the hybrid receiver from IR_RECEIVER.h.
static const uint16_t kBleRecvPin           = 3;
static const uint16_t kBleCaptureBufferSize = 1024;
static const uint8_t  kBleTimeout           = IR_TIMEOUT_MS;
// kBleTimeout MUST equal IR_TIMEOUT_MS (IR_DEFS.h).
// The three-way symmetry invariant: kBleTimeout (BLE capture) = TIMEOUT_MS (runtime ISR)
// = IR_TIMEOUT_MS × 1000 µs / 1000 (kLearnFrameGapUs truncation).
// If kBleTimeout < IR_TIMEOUT_MS: BLE captures a shorter frame than runtime for protocols
// with intra-frame gaps between the two values → saved blob and runtime capture diverge.
// If kBleTimeout > IR_TIMEOUT_MS: BLE may capture multi-burst frames that runtime splits
// into separate frames → only the first burst is compared at runtime (kLearnFrameGapUs
// truncation handles this), so over-capture is harmless but wasteful.
static const uint16_t kBleMinUnknownSize    = 30;
static const uint8_t  kBleTolerancePct      = kTolerance;  // 25% from IRremoteESP8266
static IRrecv         ble_irrecv(kBleRecvPin, kBleCaptureBufferSize, kBleTimeout, true);
static decode_results ble_results;
static bool           gRawEnabled = false;

// ── Variant table (0-68, canonical BLE table) ─────────────────────────────────
struct VariantEntry { uint8_t id; const char* name; };
static const VariantEntry kVariantTable[] = {
  {  0, "Mitsubishi STD 144-bit"    }, {  1, "Mitsubishi 112-bit"        },
  {  2, "Mitsubishi 136-bit"        }, {  3, "Mitsubishi Heavy 152-bit"  },
  {  4, "Mitsubishi Heavy 88-bit"   }, {  5, "Daikin STD 280-bit"        },
  {  6, "Daikin2 312-bit"           }, {  7, "Daikin64 64-bit"           },
  {  8, "Daikin128 128-bit"         }, {  9, "Daikin152 152-bit"         },
  { 10, "Daikin160 160-bit"         }, { 11, "Daikin176 176-bit"         },
  { 12, "Daikin216 216-bit"         }, { 13, "Fujitsu 56-128-bit"        },
  { 14, "Panasonic 216-bit"         }, { 15, "Panasonic32 32-bit"        },
  { 16, "Samsung 112/168-bit"       }, { 17, "LG Standard 28-32-bit"     },
  { 18, "Hitachi STD 224-bit"       }, { 19, "Hitachi AC1 104-bit"       },
  { 20, "Hitachi AC264 264-bit"     }, { 21, "Hitachi AC296 296-bit"     },
  { 22, "Hitachi AC344 344-bit"     }, { 23, "Hitachi AC424 424-bit"     },
  { 24, "Toshiba 72-bit+"           }, { 25, "Haier STD 72-bit"          },
  { 26, "Haier YRW02 112-bit"       }, { 27, "Haier AC160 160-bit"       },
  { 28, "Haier AC176 176-bit"       }, { 29, "Kelvinator 128-bit"        },
  { 30, "Gree 64-bit"               }, { 31, "Midea 48-bit"              },
  { 32, "Midea24 24-bit"            }, { 33, "Coolix 24-bit"             },
  { 34, "Coolix48 48-bit"           }, { 35, "Carrier64 64-bit"          },
  { 36, "Sharp 104-bit"             }, { 37, "Whirlpool 168-bit"         },
  { 38, "Electra/AUX 104-bit"       }, { 39, "Vestel 56-bit"             },
  { 40, "TCL 112-bit"               }, { 41, "TCL 96-bit"                },
  { 42, "Teco 35-bit"               }, { 43, "Goodweather 48-bit"        },
  { 44, "Neoclima 96-bit"           }, { 45, "Amcor 64-bit"              },
  { 46, "Airwell 34-bit"            }, { 47, "Delonghi 64-bit"           },
  { 48, "Sanyo STD 72-bit"          }, { 49, "Sanyo88 88-bit"            },
  { 50, "Voltas 120-bit"            }, { 51, "Mirage 120-bit"            },
  { 52, "Corona 168-bit"            }, { 53, "Airton 56-bit"             },
  { 54, "EcoClim 56-bit"            }, { 55, "Kelon 48-bit"              },
  { 56, "Kelon168 168-bit"          }, { 57, "Rhoss 96-bit"              },
  { 58, "Technibel 56-bit"          }, { 59, "Transcold 136-bit"         },
  { 60, "Trotec STD 56-bit"         }, { 61, "Trotec3550 120-bit"        },
  { 62, "Truma variable"            }, { 63, "Bosch144 144-bit"          },
  { 64, "Argo WREM2 96-bit"         }, { 65, "Argo WREM3 variable"       },
  { 66, "Eurom 96-bit"              }, { 67, "York 88-bit"               },
  { 68, "LG2 28-32-bit"             },
};
static const uint8_t kVariantCount =
    sizeof(kVariantTable) / sizeof(kVariantTable[0]);

static const char* variantName(uint8_t id) {
    for (uint8_t i = 0; i < kVariantCount; i++)
        if (kVariantTable[i].id == id) return kVariantTable[i].name;
    return "Unknown";
}
static bool isValidVariant(uint8_t id) {
    for (uint8_t i = 0; i < kVariantCount; i++)
        if (kVariantTable[i].id == id) return true;
    return false;
}
static const char* txPowerString(uint8_t power) {
    if (power == TX_POWER_ON)  return "ON";
    if (power == TX_POWER_OFF) return "OFF";
    return "";
}

// ─────────────────────────────────────────────────────────────────────────────
//  BLE SEND — queue one line for delivery to phone
// ─────────────────────────────────────────────────────────────────────────────
void bleSend(const String& msg) {
    if (!gBleConnected || gTxChar == nullptr || gBleNotifyQueue == nullptr) return;
    BleNotifyMsg item = {};
    msg.substring(0, BLE_NOTIFY_MAX_LEN - 1).toCharArray(item.text, BLE_NOTIFY_MAX_LEN);
    if (xQueueSend(gBleNotifyQueue, &item, 0) != pdTRUE) {
        DBG_printf("[BLE TX] Drop (queue full): %s\n", msg.c_str());
    }
}

static void pumpBleNotifications() {
    if (!gBleConnected || gTxChar == nullptr || gBleNotifyQueue == nullptr) return;
    if ((long)(millis() - gBleNextNotifyMs) < 0) return;
    BleNotifyMsg item = {};
    if (xQueueReceive(gBleNotifyQueue, &item, 0) != pdTRUE) return;
    gTxChar->setValue(item.text);
    gTxChar->notify();
    gBleNextNotifyMs = millis() + 15UL;
    DBG_printf("[BLE TX] %s\n", item.text);
}

static bool bleNotifyQueueHasRoom(uint8_t count) {
    if (gBleNotifyQueue == nullptr) return false;
    return uxQueueSpacesAvailable(gBleNotifyQueue) >= count;
}

// ─────────────────────────────────────────────────────────────────────────────
//  LED STATE MACHINE — non-blocking, driven from run_ble_config() loop only
//
//  Two-layer design:
//    Base state  → persistent pattern for current device mode
//    Overlay     → one-shot event animation (IR / submit success)
//
//  Uses LED_PIN (from LED_INDICATOR.h) for GPIO; HIGH = LED ON.
//  Does NOT redefine led_ir_burst() — the blocking version from
//  LED_INDICATOR.h is used.  setLedBase() is safe from BLE callbacks
//  (writes plain variables, never touches GPIO).
// ─────────────────────────────────────────────────────────────────────────────
static void setLedBase(LedBase newBase) {
    if (gLedBase == newBase) return;
    gLedBase     = newBase;
    gLedBaseStep = 0;
    if (gLedOverlay == LED_OVL_NONE) gLedNextMs = 0;
}

static void pumpLed() {
    // Start overlay if pending (submit takes priority over IR)
    if (gLedOverlay == LED_OVL_NONE) {
        if (gLedSubmitPending) {
            gLedSubmitPending = false;
            gLedOverlay = LED_OVL_SUBMIT;
            gLedOvlStep = 0;
            gLedNextMs  = 0;
        } else if (gLedIrPending) {
            gLedIrPending = false;
            gLedOverlay = LED_OVL_IR;
            gLedOvlStep = 0;
            gLedNextMs  = 0;
        }
    }

    if ((long)(millis() - gLedNextMs) < 0) return;

    // ── IR overlay: 3 × flash (60 ms ON / 60 ms OFF) ─────────────────────────
    if (gLedOverlay == LED_OVL_IR) {
        if (gLedOvlStep < 6) {
            digitalWrite(LED_PIN, (gLedOvlStep % 2 == 0) ? HIGH : LOW);
            gLedNextMs = millis() + 60UL;
            gLedOvlStep++;
        } else {
            gLedOverlay  = LED_OVL_NONE;
            gLedBaseStep = 0;
            gLedNextMs   = 0;
        }
        return;
    }

    // ── Submit overlay: 5 × rapid flash (80 ms) + 500 ms solid ───────────────
    if (gLedOverlay == LED_OVL_SUBMIT) {
        if (gLedOvlStep < 10) {
            digitalWrite(LED_PIN, (gLedOvlStep % 2 == 0) ? HIGH : LOW);
            gLedNextMs = millis() + 80UL;
            gLedOvlStep++;
        } else if (gLedOvlStep == 10) {
            digitalWrite(LED_PIN, HIGH);
            gLedNextMs = millis() + 500UL;
            gLedOvlStep++;
        } else {
            gLedOverlay  = LED_OVL_NONE;
            gLedBaseStep = 0;
            gLedNextMs   = 0;
        }
        return;
    }

    // ── Base state patterns ───────────────────────────────────────────────────
    switch (gLedBase) {

        case LED_WIFI_SCAN:
            // Fast blink: 150 ms ON / 150 ms OFF
            digitalWrite(LED_PIN, (gLedBaseStep % 2 == 0) ? HIGH : LOW);
            gLedNextMs = millis() + 150UL;
            gLedBaseStep++;
            break;

        case LED_BLE_ADV:
            // Heartbeat: 200 ms ON / 800 ms OFF
            if (gLedBaseStep % 2 == 0) {
                digitalWrite(LED_PIN, HIGH);
                gLedNextMs = millis() + 200UL;
            } else {
                digitalWrite(LED_PIN, LOW);
                gLedNextMs = millis() + 800UL;
            }
            gLedBaseStep++;
            break;

        case LED_BLE_CONN:
            // Solid ON — re-affirmed every 250 ms
            digitalWrite(LED_PIN, HIGH);
            gLedNextMs = millis() + 250UL;
            break;

        case LED_FIND_RX:
            // Double-tap + long gap (3 s total, synced to IR cadence)
            switch (gLedBaseStep % 4) {
                case 0: digitalWrite(LED_PIN, HIGH); gLedNextMs = millis() +   80UL; break;
                case 1: digitalWrite(LED_PIN, LOW);  gLedNextMs = millis() +   80UL; break;
                case 2: digitalWrite(LED_PIN, HIGH); gLedNextMs = millis() +   80UL; break;
                case 3: digitalWrite(LED_PIN, LOW);  gLedNextMs = millis() + 2760UL; break;
            }
            gLedBaseStep++;
            break;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  WIFI SCAN — top 10 networks, sorted by RSSI
//
//  Scan lifecycle (all paths must reach WiFi.mode(WIFI_OFF)):
//    1. Set WIFI_STA             — driver restart after WIFI_OFF
//    2. Set coex PREFER_WIFI     — must be AFTER WiFi.mode(WIFI_STA) (coex module
//                                  is initialised by the WiFi driver, not before it)
//    3. 800 ms settle + disconnect
//    4. Start async scan         — check return value; abort on failure
//    5. Poll until done or 15 s timeout
//    6. On any failure/timeout:  coex → PREFER_BT  THEN  WIFI_OFF  (ordering critical)
//    7. On success: extract → sort top-10 → coex → PREFER_BT → scanDelete → WIFI_OFF
//
//  Coexistence ordering invariant:
//    esp_coex_preference_set(BT) is called on EVERY exit path BEFORE
//    WiFi.mode(WIFI_OFF).  On the initial scan (before setupBle()), WiFi.mode(OFF)
//    triggers esp_coex_deinit() because no BLE is active.  Calling the restore
//    AFTER that point would write into a deinitialized module.  The mode-fail
//    exit is the sole exception: WiFi.mode(STA) failed so the coex module was
//    never touched — no restore needed on that path.
// ─────────────────────────────────────────────────────────────────────────────
static void performWifiScan() {
    DBG_println(F("[WIFI] Starting scan..."));
    setLedBase(LED_WIFI_SCAN);

    // ── Cache previous results ───────────────────────────────────────────────
    // gWifiCount is cleared so error-path returns produce NET:NONE correctly.
    // Saved here so genuine radio-failure paths can restore it — the phone keeps
    // its valid network list even when a re-scan fails (e.g. coex race, RF noise).
    // Only overwritten with a real scan result (n ≥ 0 returned by scanComplete).
    const uint8_t prevWifiCount = gWifiCount;
    gWifiCount = 0;

    // ── 1. Radio init ────────────────────────────────────────────────────────
    // After a previous scan, WiFi was left in WIFI_OFF.
    // WIFI_OFF → WIFI_STA requires the ESP32-C5 WiFi driver to fully restart
    // (ESP-IDF v5.x).  Calling scanNetworks() before it is ready returns 0
    // results immediately.  800 ms covers driver restart on all observed builds.
    if (!WiFi.mode(WIFI_STA)) {
        DBG_println(F("[WIFI] ERROR: mode(STA) failed — aborting scan"));
        WiFi.mode(WIFI_OFF);
        gWifiCount = prevWifiCount;   // restore — no radio, keep cached list
        return;
        // esp_coex_preference_set NOT called: WiFi.mode(WIFI_STA) failed so the
        // WiFi driver (and therefore the coexistence module) was never initialised.
        // The preference was never changed to PREFER_WIFI, so no restore is needed.
    }

    // ── 2. Coexistence priority — set AFTER WiFi driver is up ─────────────────
    // Root cause of re-scan timeout (CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y confirmed):
    //   After setupBle(), BLE connection events get equal or higher coexistence
    //   priority than WiFi by default.  Each event preempts the radio mid
    //   channel-dwell; an active scan needs ~100–200 ms of uninterrupted time
    //   per channel.  Over 13 channels the sweep exceeds 15 s and times out.
    //
    // Fix: raise WiFi priority for the scan window.  BLE stays connected but
    // may see briefly higher latency — acceptable in a config-portal context.
    //
    // MUST be called after WiFi.mode(WIFI_STA) because the coexistence module
    // is initialised as a side-effect of the WiFi driver start.  Calling it
    // before mode(STA) would touch an uninitialised module (initial scan, no BLE).
    esp_coex_preference_set(ESP_COEX_PREFER_WIFI);

    WiFi.disconnect();   // drop any active connection; keep WiFi in STA mode
                         // NOTE: disconnect(true) means wifioff=true — would undo
                         // mode(STA) above. No argument = disconnect only, radio stays up.
    { unsigned long t = millis(); while ((long)(millis() - t) < 800L) pumpLed(); }

    // ── 3. Start async scan ──────────────────────────────────────────────────
    // scanNetworks(async=true) returns WIFI_SCAN_RUNNING(-1) on success,
    // or WIFI_SCAN_FAILED(-2) if the scan could not be started.
    const int16_t startCode = WiFi.scanNetworks(/*async=*/true);
    if (startCode != WIFI_SCAN_RUNNING) {
        DBG_printf("[WIFI] ERROR: scan failed to start (code=%d)\n", startCode);
        esp_coex_preference_set(ESP_COEX_PREFER_BT);   // restore BEFORE WiFi off
        WiFi.mode(WIFI_OFF);
        gWifiCount = prevWifiCount;   // restore — no new data, keep old list
        return;
    }

    // ── 4. Poll until complete or 15 s timeout ───────────────────────────────
    const unsigned long scanStartMs = millis();
    while (WiFi.scanComplete() == WIFI_SCAN_RUNNING &&
           (long)(millis() - scanStartMs) < 15000L) {
        pumpLed();
        delay(1);
    }

    // ── 5. Check result ───────────────────────────────────────────────────────
    const int n = WiFi.scanComplete();

    if (n == WIFI_SCAN_RUNNING) {
        // Still running after 15 s — guard retained for unexpected hardware issues.
        DBG_println(F("[WIFI] ERROR: scan timed out — cancelling"));
        WiFi.scanDelete();
        esp_coex_preference_set(ESP_COEX_PREFER_BT);   // restore BEFORE WiFi off
        WiFi.mode(WIFI_OFF);
        DBG_println(F("[WIFI] Radio OFF."));
        gWifiCount = prevWifiCount;   // restore — old list still valid
        return;
    }

    if (n == WIFI_SCAN_FAILED || n < 0) {
        DBG_printf("[WIFI] ERROR: scan failed mid-flight (code=%d)\n", n);
        WiFi.scanDelete();
        esp_coex_preference_set(ESP_COEX_PREFER_BT);   // restore BEFORE WiFi off
        WiFi.mode(WIFI_OFF);
        DBG_println(F("[WIFI] Radio OFF."));
        gWifiCount = prevWifiCount;   // restore — old list still valid
        return;
    }

    DBG_printf("[WIFI] Scan done. Found %d network(s).\n", n);

    // ── 6. Extract and sort top-10 by RSSI (selection sort) ──────────────────
    if (n == 0) {
        // Valid scan, genuinely no networks visible — gWifiCount stays 0 (correct).
        WiFi.scanDelete();
        esp_coex_preference_set(ESP_COEX_PREFER_BT);   // restore BEFORE WiFi off
        WiFi.mode(WIFI_OFF);
        DBG_println(F("[WIFI] Scan complete. Radio OFF."));
        return;
    }

    gWifiCount = (uint8_t)((n > 10) ? 10 : n);
    int selectedIdx[10];
    for (uint8_t i = 0; i < 10; i++) selectedIdx[i] = -1;

    for (uint8_t i = 0; i < gWifiCount; i++) {
        int     bestIdx  = -1;
        int32_t bestRssi = INT32_MIN;

        for (int c = 0; c < n; c++) {
            // Skip APs already picked in a previous outer iteration
            bool already = false;
            for (uint8_t p = 0; p < i; p++) {
                if (selectedIdx[p] == c) { already = true; break; }
            }
            if (already) continue;

            // Cache RSSI — avoids calling WiFi.RSSI(c) twice for same index
            const int32_t rssi = WiFi.RSSI(c);
            if (rssi > bestRssi) { bestIdx = c; bestRssi = rssi; }
        }

        if (bestIdx < 0) {
            // Shouldn't happen (gWifiCount ≤ n), but update count and stop safely
            gWifiCount = i;
            break;
        }

        selectedIdx[i]          = bestIdx;
        gWifiList[i].ssid       = WiFi.SSID(bestIdx);
        gWifiList[i].rssi       = bestRssi;              // reuse cached value
        gWifiList[i].encryption = WiFi.encryptionType(bestIdx);
        DBG_printf("  #%u: %s (%ddBm) %s\n", (unsigned)i,
                   gWifiList[i].ssid.c_str(), (int)gWifiList[i].rssi,
                   (gWifiList[i].encryption == WIFI_AUTH_OPEN) ? "Open" : "Secured");
    }

    // ── 7. Clean up ───────────────────────────────────────────────────────────
    WiFi.scanDelete();                                // free ESP scan buffer
    esp_coex_preference_set(ESP_COEX_PREFER_BT);     // restore BEFORE WiFi off
    WiFi.mode(WIFI_OFF);
    DBG_println(F("[WIFI] Scan complete. Radio OFF."));
}

static void sendWifiListToBle() {
    if (!gBleConnected) return;
    if (gWifiCount == 0) { bleSend("NET:NONE"); return; }
    for (uint8_t i = 0; i < gWifiCount; i++) {
        String msg = "NET:" + String(i) + ":" + gWifiList[i].ssid + ":" +
                     String(gWifiList[i].rssi) + ":" +
                     ((gWifiList[i].encryption == WIFI_AUTH_OPEN) ? "Open" : "Secured");
        bleSend(msg);
    }
    bleSend("NET:DONE");
}

// ─────────────────────────────────────────────────────────────────────────────
//  STATUS SENDERS
// ─────────────────────────────────────────────────────────────────────────────
static void bleSendAdminConfig() {
    bleSend("ADM_UID:"  + gStoredUid);
    bleSend("ADM_WAKE:" + String(gStoredWakeSec));
}

void bleSendStatus() {
    bleSend("FW:"   + String(IRTRACE_BLE_FW_VERSION));
    bleSend("VAR:"  + String(acVariant));
    bleSend("PWR:"  + String(acPower ? "ON" : "OFF"));
    bleSend("TEMP:" + String(gTxTemp));
    bleSend("RPT:"  + String(gTxRepeat));
    bleSend("RAW:"  + String(gRawEnabled ? "ON" : "OFF"));
}

// Body for the forward declaration in IR_LEARN.h
void learnSendAllStatus() {
    bleSend("LRN:MODE:" + String(gCtrlMode == CTRL_LEARNED ? "LEARNED" : "PROTOCOL"));
    bleSend("EVT:MODE:" + String(gEventMode == EVENT_SMART ? "SMART" : "SIMPLE"));
    for (uint8_t i = 0; i < LEARN_NUM_SLOTS; i++)
        bleSend("LRN:SLOT:" + String(i) + ":" + learnSlotStateStr(i));
    if (gActiveLearnSlot < LEARN_NUM_SLOTS)
        bleSend("LRN:ACTIVE:" + String(gActiveLearnSlot));
}

// ─────────────────────────────────────────────────────────────────────────────
//  TX QUEUE HELPERS
// ─────────────────────────────────────────────────────────────────────────────
static bool queueTxJob(uint8_t temp, uint8_t power, bool notifyBusy = true) {
    if (gTxJobQueue == nullptr) {
        if (notifyBusy) bleSend("ERR:TX queue unavailable");
        return false;
    }
    TxJob job = { temp, power };
    if (xQueueSend(gTxJobQueue, &job, 0) != pdTRUE) {
        if (notifyBusy) bleSend("ERR:TX busy");
        return false;
    }
    return true;
}

static bool txQueueIsEmpty() {
    return gTxJobQueue == nullptr || uxQueueMessagesWaiting(gTxJobQueue) == 0;
}

static bool queueDeferredJob(const DeferredJob& job) {
    if (gDeferredJobQueue == nullptr ||
        xQueueSend(gDeferredJobQueue, &job, 0) != pdTRUE) {
        bleSend("ERR:Device busy, try again");
        return false;
    }
    return true;
}

static void sendAllLearnSlotStates() {
    for (uint8_t i = 0; i < LEARN_NUM_SLOTS; i++)
        bleSend("LRN:SLOT:" + String(i) + ":" + learnSlotStateStr(i));
}

static void forceProtocolIfLearnedIncomplete() {
    if (gCtrlMode != CTRL_LEARNED || learnAllSlotsSaved()) return;
    if (!saveCtrlModeConfig((uint8_t)CTRL_PROTOCOL)) {
        bleSend("ERR:Control mode save failed");
        return;
    }
    gCtrlMode = CTRL_PROTOCOL;
    bleSend("LRN:MODE:PROTOCOL");
}

// ─────────────────────────────────────────────────────────────────────────────
//  DEFERRED JOBS — processed from main loop, never from BLE callback
// ─────────────────────────────────────────────────────────────────────────────
static void processDeferredJobs() {
    if (gDeferredJobQueue == nullptr) return;
    DeferredJob job = {};
    if (xQueueReceive(gDeferredJobQueue, &job, 0) != pdTRUE) return;

    switch (job.type) {
        case JOB_WIFI_SAVE: {
            const String ssid(job.ssid), pass(job.pass);
            if (!saveWifiConfig(ssid, pass)) { bleSend("ERR:Wi-Fi save failed"); return; }
            DBG_printf("[WIFI] Saved SSID='%s'\n", ssid.c_str());
            bleSend("WIFI:OK");
            gLedSubmitPending = true;
            return;
        }
        case JOB_ADMIN_SAVE: {
            const String uid(job.uid);
            if (!saveAdminConfig(uid, job.wakeSec)) { bleSend("ERR:Admin save failed"); return; }
            DBG_printf("[ADMIN] Saved uid=%s wake=%lu sec\n",
                       gStoredUid.c_str(), (unsigned long)gStoredWakeSec);
            bleSend("ADMIN:SAVED");
            gLedSubmitPending = true;
            bleSendAdminConfig();
            return;
        }
        case JOB_VARIANT_SAVE:
            if (!saveVariantConfig(job.variant)) { bleSend("ERR:Variant save failed"); return; }
            DBG_printf("[CFG] Saved variant=%d (%s)\n", job.variant, variantName(job.variant));
            bleSend("SAVE:OK");
            gLedSubmitPending = true;
            bleSend("VAR:" + String(job.variant));
            return;

        case JOB_CTRL_MODE_SAVE: {
            const CtrlMode newMode = (job.mode == (uint8_t)CTRL_LEARNED) ? CTRL_LEARNED : CTRL_PROTOCOL;
            if (newMode == CTRL_LEARNED && !learnAllSlotsSaved()) {
                bleSend("ERR:Learned mode requires all slots saved");
                bleSend("LRN:MODE:" + String(gCtrlMode == CTRL_LEARNED ? "LEARNED" : "PROTOCOL"));
                return;
            }
            if (!saveCtrlModeConfig((uint8_t)newMode)) { bleSend("ERR:Control mode save failed"); return; }
            gCtrlMode = newMode;
            bleSend("LRN:MODE:" + String(gCtrlMode == CTRL_LEARNED ? "LEARNED" : "PROTOCOL"));
            DBG_println(gCtrlMode == CTRL_LEARNED
                        ? F("[LEARN] Mode → LEARNED") : F("[LEARN] Mode → PROTOCOL"));
            return;
        }
        case JOB_EVT_MODE_SAVE: {
            const EventMode newEvtMode = (job.evtMode == (uint8_t)EVENT_SMART)
                                          ? EVENT_SMART : EVENT_SIMPLE;
            if (!saveEventModeConfig((uint8_t)newEvtMode)) {
                bleSend("ERR:Event mode save failed");
                return;
            }
            gEventMode     = newEvtMode;
            gStoredEvtMode = (uint8_t)newEvtMode;
            bleSend("EVT:MODE:" + String(gEventMode == EVENT_SMART ? "SMART" : "SIMPLE"));
            DBG_println(gEventMode == EVENT_SMART
                        ? F("[EVENT] Mode → SMART") : F("[EVENT] Mode → SIMPLE"));
            return;
        }
        case JOB_LEARN_SAVE:
            if (!learnSaveSlot()) { bleSend("ERR:Save failed — capture first"); return; }
            bleSend("LRN:SAVED:" + String(gActiveLearnSlot));
            bleSend("LRN:SLOT:"  + String(gActiveLearnSlot) + ":SAVED");
            gLedSubmitPending = true;
            return;

        case JOB_LEARN_DISCARD: {
            const uint8_t prevSlot = gActiveLearnSlot;
            learnDiscardCapture();
            if (prevSlot < LEARN_NUM_SLOTS)
                bleSend("LRN:SLOT:" + String(prevSlot) + ":" + learnSlotStateStr(prevSlot));
            bleSend("LRN:DISCARDED");
            return;
        }
        case JOB_LEARN_DELETE:
            if (!learnDeleteSlot(job.slot)) { bleSend("ERR:Delete failed"); return; }
            bleSend("LRN:SLOT:" + String(job.slot) + ":EMPTY");
            forceProtocolIfLearnedIncomplete();
            return;

        case JOB_LEARN_DELETE_ALL:
            if (!learnDeleteAllSlots()) {
                bleSend("ERR:Delete all failed");
                sendAllLearnSlotStates();
                return;
            }
            forceProtocolIfLearnedIncomplete();
            sendAllLearnSlotStates();
            bleSend("LRN:ACTIVE:-1");
            bleSend("LRN:DELETED_ALL");
            return;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  BLE SERVER CALLBACKS
// ─────────────────────────────────────────────────────────────────────────────
class BleServerCB : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
        gBleConnected    = true;
        gAdminUnlocked   = false;
        gLastActivityMs  = millis();  // connection itself counts as activity;
                                      // starts the 5-min inactivity window
        if (gBleNotifyQueue != nullptr) xQueueReset(gBleNotifyQueue);
        gBleNextNotifyMs = millis() + 300UL;
        DBG_println(F("[BLE] Phone connected"));
        setLedBase(LED_BLE_CONN);
        bleSendStatus();
        learnSendAllStatus();
        // Wi-Fi list is NOT pushed on connect — the JS page requests it explicitly
        // via "wget" in onConnected() after CCCD is enabled and the listener is
        // registered.  Auto-push raced against JS initialisation and caused
        // "No networks found" on every fresh connection.  See index.html onConnected().
    }
    void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
        gBleConnected    = false;
        gNeedsAdvRestart = true;
        gAdminUnlocked   = false;
        gFindRxActive    = false;
        gAdvStartMs      = millis();  // give a fresh 1-min advertising window so the
                                      // user can reconnect after an accidental drop
        if (gBleNotifyQueue != nullptr) xQueueReset(gBleNotifyQueue);
        setLedBase(LED_BLE_ADV);
        DBG_printf("[BLE] Disconnected (reason %d)\n", reason);
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  BLE RX CALLBACK
//  RULE: never block here, never call Handle_AC() here.
//        Queue via gTxJobQueue / gDeferredJobQueue; execute in loop() only.
// ─────────────────────────────────────────────────────────────────────────────
class BleRxCB : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
        gLastActivityMs = millis();  // any incoming command resets the 5-min inactivity timer
        String cmd = String(c->getValue().c_str());
        cmd.trim();
        if (cmd.length() == 0) return;
        DBG_printf("[BLE RX] %s\n", cmd.c_str());

        // ── ver ───────────────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("ver") || cmd.equalsIgnoreCase("version")) {
            bleSend("FW:" + String(IRTRACE_BLE_FW_VERSION));
            return;
        }

        // ── restart — trigger controlled reboot after configuration ───────────
        if (cmd.equalsIgnoreCase("restart")) {
            bleSend("OK:Restarting...");
            delay(200);
            ESP.restart();
            return;
        }

        // ── wscan / wget ──────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("wscan")) { gWifiScanPending = true; return; }
        if (cmd.equalsIgnoreCase("wget"))  { sendWifiListToBle(); return; }

        // ── WIFI_SET:<SSID>\n<PASS> ───────────────────────────────────────────
        if (cmd.startsWith("WIFI_SET:")) {
            String payload = cmd.substring(9);
            int nl = payload.indexOf('\n');
            String ssid = (nl == -1) ? payload : payload.substring(0, nl);
            String pass = (nl == -1) ? ""       : payload.substring(nl + 1);
            ssid.trim();
            if (ssid.length() == 0)                    { bleSend("ERR:SSID is required"); return; }
            if (ssid.length() > 32 || pass.length() > 64) { bleSend("ERR:Wi-Fi field too long"); return; }
            DeferredJob job = {};
            job.type = JOB_WIFI_SAVE;
            ssid.toCharArray(job.ssid, sizeof(job.ssid));
            pass.toCharArray(job.pass, sizeof(job.pass));
            queueDeferredJob(job);
            return;
        }

        // ── ADMIN_AUTH:<pass> ─────────────────────────────────────────────────
        if (cmd.startsWith("ADMIN_AUTH:")) {
            String pass = cmd.substring(11); pass.trim();
            gAdminUnlocked = (pass == CFG_ADMIN_PASS);
            bleSend(gAdminUnlocked ? "ADMIN:AUTH_OK" : "ADMIN:AUTH_FAIL");
            if (gAdminUnlocked) bleSendAdminConfig();
            return;
        }

        // ── ADMIN_GET ─────────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("ADMIN_GET")) {
            if (!gAdminUnlocked) { bleSend("ADMIN:LOCKED"); return; }
            bleSendAdminConfig();
            return;
        }

        // ── ADMIN_SAVE:<UID>\n<WAKE_SEC> ──────────────────────────────────────
        if (cmd.startsWith("ADMIN_SAVE:")) {
            if (!gAdminUnlocked) { bleSend("ADMIN:LOCKED"); return; }
            String payload = cmd.substring(11);
            int nl = payload.indexOf('\n');
            if (nl == -1) { bleSend("ERR:ADMIN_SAVE format is UID\\nWAKE_SEC"); return; }
            String uid     = payload.substring(0, nl); uid.trim();
            String wakeRaw = payload.substring(nl + 1); wakeRaw.trim();
            if (wakeRaw.length() == 0) { bleSend("ERR:Wake interval is required"); return; }
            DeferredJob job = {};
            job.type = JOB_ADMIN_SAVE;
            nvsConfigPadUid(uid).toCharArray(job.uid, sizeof(job.uid));
            job.wakeSec = (uint32_t)wakeRaw.toInt();
            queueDeferredJob(job);
            return;
        }

        // ── FIND_RX:ON / FIND_RX:OFF ──────────────────────────────────────────
        if (cmd.equalsIgnoreCase("FIND_RX:ON")) {
            gFindRxActive = true;
            gFindRxNextMs = millis();
            setLedBase(LED_FIND_RX);
            bleSend("FIND_RX:ON");
            DBG_println(F("[FIND] Receiver-hunt mode ON"));
            return;
        }
        if (cmd.equalsIgnoreCase("FIND_RX:OFF")) {
            gFindRxActive = false;
            setLedBase(LED_BLE_CONN);
            bleSend("FIND_RX:OFF");
            DBG_println(F("[FIND] Receiver-hunt mode OFF"));
            return;
        }

        // ── v <id> — select AC variant ────────────────────────────────────────
        if (cmd.startsWith("v ") || cmd.startsWith("V ")) {
            int id = cmd.substring(2).toInt();
            if (!isValidVariant((uint8_t)id)) { bleSend("ERR:Unknown variant " + String(id)); return; }
            acVariant = (uint8_t)id;
            DBG_printf("[VAR] Set to %d (%s)\n", acVariant, variantName(acVariant));
            bleSend("VAR:" + String(acVariant));
            return;
        }

        // ── on <temp> — power ON ──────────────────────────────────────────────
        if (cmd.startsWith("on") || cmd.startsWith("ON")) {
            int temp = gTxTemp;
            if (cmd.length() > 3) temp = cmd.substring(3).toInt();
            if (temp < 16 || temp > 30) { bleSend("ERR:Temp out of range 16-30"); return; }
            gTxTemp = temp;
            queueTxJob((uint8_t)temp, TX_POWER_ON);
            return;
        }

        // ── off — power OFF ───────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("off")) {
            queueTxJob((uint8_t)gTxTemp, TX_POWER_OFF);
            return;
        }

        // ── t <temp> — set temperature ────────────────────────────────────────
        if (cmd.startsWith("t ") || cmd.startsWith("T ")) {
            int temp = cmd.substring(2).toInt();
            if (temp < 16 || temp > 30) { bleSend("ERR:Temp out of range 16-30"); return; }
            gTxTemp = temp;
            queueTxJob((uint8_t)temp, TX_POWER_KEEP);
            return;
        }

        // ── r <1-10> — set repeat count ───────────────────────────────────────
        if (cmd.startsWith("r ") || cmd.startsWith("R ")) {
            int rpt = cmd.substring(2).toInt();
            if (rpt < 1 || rpt > 10) { bleSend("ERR:Repeat must be 1-10"); return; }
            gTxRepeat = (uint8_t)rpt;
            bleSend("RPT:" + String(gTxRepeat));
            return;
        }

        // ── RAW=ON / RAW=OFF ──────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("RAW=ON"))  { gRawEnabled = true;  bleSend("RAW:ON");  return; }
        if (cmd.equalsIgnoreCase("RAW=OFF")) { gRawEnabled = false; bleSend("RAW:OFF"); return; }

        // ── status ────────────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("status")) { bleSendStatus(); return; }

        // ── save — persist selected variant ───────────────────────────────────
        if (cmd.equalsIgnoreCase("save")) {
            DeferredJob job = {};
            job.type    = JOB_VARIANT_SAVE;
            job.variant = acVariant;
            queueDeferredJob(job);
            return;
        }

        // ── LRN:STATUS ────────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("LRN:STATUS")) { learnSendAllStatus(); return; }

        // ── LRN:MODE:PROTOCOL | LRN:MODE:LEARNED ─────────────────────────────
        if (cmd.startsWith("LRN:MODE:")) {
            String mode = cmd.substring(9); mode.trim();
            CtrlMode newMode = mode.equalsIgnoreCase("LEARNED") ? CTRL_LEARNED : CTRL_PROTOCOL;
            if (newMode == CTRL_LEARNED && !learnAllSlotsSaved()) {
                bleSend("ERR:Learned mode requires all slots saved");
                bleSend("LRN:MODE:" + String(gCtrlMode == CTRL_LEARNED ? "LEARNED" : "PROTOCOL"));
                return;
            }
            DeferredJob job = {};
            job.type = JOB_CTRL_MODE_SAVE;
            job.mode = (uint8_t)newMode;
            queueDeferredJob(job);
            return;
        }

        // ── EVT:MODE:SIMPLE | EVT:MODE:SMART ─────────────────────────────────
        if (cmd.startsWith("EVT:MODE:")) {
            String mode = cmd.substring(9); mode.trim();
            DeferredJob job = {};
            job.type    = JOB_EVT_MODE_SAVE;
            job.evtMode = mode.equalsIgnoreCase("SMART")
                          ? (uint8_t)EVENT_SMART : (uint8_t)EVENT_SIMPLE;
            queueDeferredJob(job);
            return;
        }

        // ── LRN:BEGIN:<slot> — start capture ──────────────────────────────────
        if (cmd.startsWith("LRN:BEGIN:")) {
            const int slot = cmd.substring(10).toInt();
            if (slot < 0 || slot >= LEARN_NUM_SLOTS) {
                bleSend("ERR:Invalid slot " + String(slot)); return;
            }
            if (gSlotState[(uint8_t)slot] == SLOT_SAVED) {
                bleSend("ERR:Slot already saved — delete first, then re-learn"); return;
            }
            learnBeginCapture((uint8_t)slot);
            bleSend("LRN:WAIT:" + String(kLearnSlotNames[slot]));
            bleSend("LRN:SLOT:" + String(slot) + ":" + learnSlotStateStr((uint8_t)slot));
            return;
        }

        // ── LRN:REPLAY — test replay from RAM ─────────────────────────────────
        if (cmd.equalsIgnoreCase("LRN:REPLAY")) {
            if (gActiveLearnSlot >= LEARN_NUM_SLOTS ||
                gSlotState[gActiveLearnSlot] != SLOT_CAPTURED) {
                bleSend("ERR:No captured slot to replay"); return;
            }
            if (!learnPrepareTestReplay()) { bleSend("ERR:Replay prepare failed"); return; }
            gLearnReplayPending = true;
            gLearnReplaySlot    = gActiveLearnSlot;
            return;
        }

        // ── LRN:SAVE — commit RAM capture to NVS ──────────────────────────────
        if (cmd.equalsIgnoreCase("LRN:SAVE")) {
            if (gActiveLearnSlot >= LEARN_NUM_SLOTS ||
                gSlotState[gActiveLearnSlot] != SLOT_CAPTURED ||
                gLearnRamLen == 0) {
                bleSend("ERR:Save failed — capture first"); return;
            }
            DeferredJob job = {};
            job.type = JOB_LEARN_SAVE;
            queueDeferredJob(job);
            return;
        }

        // ── LRN:DISCARD ───────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("LRN:DISCARD")) {
            DeferredJob job = {};
            job.type = JOB_LEARN_DISCARD;
            queueDeferredJob(job);
            return;
        }

        // ── LRN:DELETE_ALL ────────────────────────────────────────────────────
        if (cmd.equalsIgnoreCase("LRN:DELETE_ALL")) {
            DeferredJob job = {};
            job.type = JOB_LEARN_DELETE_ALL;
            queueDeferredJob(job);
            return;
        }

        // ── LRN:DELETE:<slot> ─────────────────────────────────────────────────
        if (cmd.startsWith("LRN:DELETE:")) {
            const int slot = cmd.substring(11).toInt();
            if (slot < 0 || slot >= LEARN_NUM_SLOTS) {
                bleSend("ERR:Invalid slot " + String(slot)); return;
            }
            DeferredJob job = {};
            job.type = JOB_LEARN_DELETE;
            job.slot = (uint8_t)slot;
            queueDeferredJob(job);
            return;
        }

        bleSend("ERR:Unknown cmd — use v/on/off/t/r/status/save/restart or LRN:*");
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  BLE SETUP
// ─────────────────────────────────────────────────────────────────────────────
static void setupBle() {
    DBG_println(F("[BLE] Initializing..."));
    if (gBleNotifyQueue  == nullptr) gBleNotifyQueue  = xQueueCreate(BLE_NOTIFY_QUEUE_LEN, sizeof(BleNotifyMsg));
    if (gDeferredJobQueue == nullptr) gDeferredJobQueue = xQueueCreate(DEFERRED_JOB_QUEUE_LEN, sizeof(DeferredJob));
    if (gTxJobQueue       == nullptr) gTxJobQueue       = xQueueCreate(TX_JOB_QUEUE_LEN,  sizeof(TxJob));
    if (!gBleNotifyQueue || !gDeferredJobQueue || !gTxJobQueue)
        DBG_println(F("[BLE] Queue allocation failed"));

    // Build per-device name: "IrTrace-<UID>" e.g. "IrTrace-042"
    // gStoredUid is already populated by loadStoredConfig() in run_ble_config().
    const String bleDeviceName = String(BLE_DEVICE_NAME_PREFIX) +
                                 (gStoredUid.length() ? gStoredUid : String("BLE"));

    NimBLEDevice::init(bleDeviceName.c_str());
    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new BleServerCB());

    NimBLEService* svc = server->createService(BLE_SERVICE_UUID);

    gTxChar = svc->createCharacteristic(BLE_TX_UUID,
                NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
    gTxChar->setValue("IrTrace Ready");

    NimBLECharacteristic* rxChar = svc->createCharacteristic(BLE_RX_UUID,
                NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    rxChar->setCallbacks(new BleRxCB());
    svc->start();

    // ── Advertising PDU layout ────────────────────────────────────────────────
    // A BLE advertising packet is capped at 31 bytes.
    // 128-bit NUS UUID alone needs 18 bytes; the device name needs ~13 bytes.
    // Putting both in the same PDU overflows → name gets dropped → "Unknown Device".
    //
    // Solution: split across two PDUs (both sent automatically on active scan):
    //   • Main adv packet  → flags (3 B) + Complete Local Name ("IrTrace-042", ≤13 B) = 16 B
    //   • Scan response    → 128-bit NUS Service UUID (18 B) = 18 B
    //
    // Chrome Web Bluetooth performs active scanning, so it receives both PDUs
    // and can match on the service UUID while displaying the device name.
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();

    NimBLEAdvertisementData advData;
    advData.setFlags(0x06);                         // LE General Discoverable | BR/EDR Not Supported
    advData.setName(bleDeviceName.c_str());         // Complete Local Name → visible in phone's BLE picker

    NimBLEAdvertisementData scanData;
    scanData.addServiceUUID(BLE_SERVICE_UUID);      // NUS UUID → used by Web BLE filter

    adv->setAdvertisementData(advData);
    adv->setScanResponseData(scanData);
    adv->enableScanResponse(true);
    adv->start();

    DBG_printf("[BLE] Advertising as: %s\n", bleDeviceName.c_str());
}

// ─────────────────────────────────────────────────────────────────────────────
//  LEARNED RAW TX — transmit gLearnReplayBuf[] via RMT hardware
// ─────────────────────────────────────────────────────────────────────────────
static void sendLearnedRawRmt() {
    ble_irrecv.disableIRIn();

    // Keep the entire frame in one RMT burst — captured AC frames can contain
    // long intra-frame spaces that would otherwise trigger an early auto-flush.
    irsend.suppressAutoFlush(true);
    irsend.sendRaw(gLearnReplayBuf, gLearnReplayLen, gLearnReplayCarrier);
    irsend.suppressAutoFlush(false);

    if (gLearnReplayLen & 1U) {
        // Odd-length raw array: last entry is a mark — pair with final silence
        irsend.space(36001);
    } else {
        irsend.flushTx();
    }

    led_ir_burst();          // blocking 4×40ms from LED_INDICATOR.h
    ble_irrecv.enableIRIn();
}

// ─────────────────────────────────────────────────────────────────────────────
//  TX EXECUTOR — always called from run_ble_config() loop, never from callback
// ─────────────────────────────────────────────────────────────────────────────
static void executeTx() {
    // Test replay from learn workflow (LRN:REPLAY command)
    if (gLearnReplayPending) {
        gLearnReplayPending = false;
        if (gLearnReplayLen > 0) {
            sendLearnedRawRmt();
            bleSend("LRN:REPLAYED:" + String(gLearnReplaySlot));
            DBG_printf("[LEARN] Test-replayed slot %d (%s)  %u marks/spaces\n",
                       gLearnReplaySlot, kLearnSlotNames[gLearnReplaySlot], gLearnReplayLen);
        } else {
            bleSend("ERR:Replay buffer empty");
        }
    }

    TxJob txJob = {};
    if (gTxJobQueue == nullptr || xQueueReceive(gTxJobQueue, &txJob, 0) != pdTRUE) return;

    const String txPower = String(txPowerString(txJob.power));

    // ── Learned fallback mode ─────────────────────────────────────────────────
    if (gCtrlMode == CTRL_LEARNED) {
        const uint8_t slot = learnSlotForJob(txPower, txJob.temp);
        if (slot >= LEARN_NUM_SLOTS || gSlotState[slot] != SLOT_SAVED) {
            bleSend("ERR:Slot " +
                    String(kLearnSlotNames[slot < LEARN_NUM_SLOTS ? slot : 0]) +
                    " not learned");
            return;
        }
        if (!learnPrepareReplay(slot)) { bleSend("ERR:Slot load failed"); return; }
        sendLearnedRawRmt();
        if (txJob.power == TX_POWER_ON)  acPower = true;
        if (txJob.power == TX_POWER_OFF) acPower = false;
        if (gFindRxActive) {
            bleSend("FIND_RX:PULSE");
        } else {
            bleSend("TX:OK");
            bleSend("PWR:"  + String(acPower ? "ON" : "OFF"));
            bleSend("TEMP:" + String(txJob.temp));
        }
        return;
    }

    // ── Protocol mode (default) ───────────────────────────────────────────────
    DBG_printf("[TX] variant=%d (%s)  power=%s  temp=%d  repeat=%d\n",
               acVariant, variantName(acVariant),
               txPower.c_str(), txJob.temp, gTxRepeat);

    ble_irrecv.disableIRIn();
    for (uint8_t i = 0; i < gTxRepeat; i++) {
        DBG_printf("[TX] %d/%d\n", i + 1, gTxRepeat);
        Handle_AC(txJob.temp, txPower);
        if (i < gTxRepeat - 1) delay(200);
    }
    ble_irrecv.enableIRIn();

    if (txJob.power == TX_POWER_ON)  acPower = true;
    if (txJob.power == TX_POWER_OFF) acPower = false;

    if (gFindRxActive) {
        bleSend("FIND_RX:PULSE");
    } else {
        bleSend("TX:OK");
        bleSend("PWR:"  + String(acPower ? "ON" : "OFF"));
        bleSend("TEMP:" + String(txJob.temp));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  IR RX DECODE → BLE
// ─────────────────────────────────────────────────────────────────────────────
static void sendDecodedToBle(const decode_results* r) {
    if (!gBleConnected) return;

    // Unknown frame — notify phone so the UI can clear stale field values
    // and show the user that a frame was received but not recognised.
    // kBleMinUnknownSize (30 edges) already filters out noise bursts before
    // we reach here.  Queue drop (xQueueSend timeout=0 in bleSend) handles
    // any burst safely without blocking the config loop.
    if (r->decode_type == decode_type_t::UNKNOWN) {
        bleSend("PROTOCOL:UNKNOWN");
        bleSend("POWER:N/A");
        bleSend("MODE:N/A");
        bleSend("TEMP_RX:N/A");
        bleSend("FAN:N/A");
        return;
    }

    bleSend("PROTOCOL:" + typeToString(r->decode_type, r->repeat));

    stdAc::state_t state;
    IRac::initState(&state);
    const bool hasState = IRAcUtils::decodeToState(r, &state);

    if (hasState) {
        bleSend("POWER:" + String(state.power ? "ON" : "OFF"));
        bleSend("MODE:"  + IRac::opmodeToString(state.mode, true));
        String temp = String(state.degrees, 1);
        temp += state.celsius ? "C" : "F";
        bleSend("TEMP_RX:" + temp);
        bleSend("FAN:"   + IRac::fanspeedToString(state.fanspeed));
    } else {
        bleSend("POWER:N/A");
        bleSend("MODE:N/A");
        bleSend("TEMP_RX:N/A");
        bleSend("FAN:N/A");
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  run_ble_config() — BLE configuration portal entry point
//
//  Called from setup() on ESP_RST_POWERON, NEVER returns.
//  Prerequisites (caller must do before calling):
//    1. irsend.begin()    — already done in setup()
//    2. ir_receiver_setup() — already done in setup()
//    3. nvs_load()        — already done in setup()
//    4. learnInit()       — caller must call immediately before run_ble_config()
// ─────────────────────────────────────────────────────────────────────────────
void run_ble_config() {
    // ── WDT off — BLE config runs indefinitely ────────────────────────────────
    wdt_stop();

    // ── Hardware guardian timer ───────────────────────────────────────────────
    // The WDT is off for the entire duration of this function.  The two software
    // exit paths (advertising timeout + inactivity timeout) require the while()
    // loop body to complete every iteration — they cannot fire if any call inside
    // the loop blocks permanently (e.g. rmt_tx_wait_all_done stalling, NimBLE
    // internal deadlock, NVS flash write hanging).
    // This timer runs in the esp_timer task, fully independent of loopTask and
    // the NimBLE host task.  It calls esp_restart() unconditionally after 10 min,
    // regardless of the loop state.
    // After restart: esp_reset_reason() == ESP_RST_SW → BLE portal not re-entered.
    // If esp_timer_create / start fail (extremely unlikely — low heap), we fall
    // through silently.  The software timeouts remain the only exit mechanism,
    // identical to the pre-fix state — not worse.
    {
        esp_timer_handle_t ble_guardian = nullptr;
        const esp_timer_create_args_t ble_guard_cfg = {
            .callback              = [](void*) { esp_restart(); },
            .arg                   = nullptr,
            .dispatch_method       = ESP_TIMER_TASK,
            .name                  = "ble_guard",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&ble_guard_cfg, &ble_guardian) == ESP_OK) {
            // 10 min in µs — comfortably above any legitimate config session.
            // Typical user workflow (scan → pick WiFi → save → restart): < 3 min.
            esp_timer_start_once(ble_guardian, 10ULL * 60ULL * 1000000ULL);
        }
        // ble_guardian intentionally not stored: run_ble_config() never returns.
        // The timer lives until it fires (→ esp_restart()) or the device restarts
        // normally from the BleRxCB "restart" command or a software timeout.
        // In all exit paths the device restarts, so no leak occurs.
    }

    // ── LED: reset to initial state (was led_on() from setup) ────────────────
    gLedBase     = LED_WIFI_SCAN;
    gLedOverlay  = LED_OVL_NONE;
    gLedBaseStep = 0;
    gLedNextMs   = 0;

    // ── Load BLE-compatible config from "irtrace" NVS ─────────────────────────
    {
        uint8_t storedVariant = 0xFF;
        loadStoredConfig(&storedVariant);
        if (storedVariant != 0xFF && isValidVariant(storedVariant))
            acVariant = storedVariant;
        gCtrlMode  = (gStoredCtrlMode == (uint8_t)CTRL_LEARNED) ? CTRL_LEARNED : CTRL_PROTOCOL;
        gEventMode = (gStoredEvtMode  == (uint8_t)EVENT_SMART)  ? EVENT_SMART  : EVENT_SIMPLE;
        DBG_printf("[BLE CFG] Loaded variant=%d (%s) ctrl=%s evt=%s uid=%s wake=%lu ssid=%s\n",
                   acVariant, variantName(acVariant),
                   gCtrlMode  == CTRL_LEARNED ? "LEARNED"  : "PROTOCOL",
                   gEventMode == EVENT_SMART  ? "SMART"    : "SIMPLE",
                   gStoredUid.c_str(), (unsigned long)gStoredWakeSec,
                   gStoredWifiSsid.length() ? gStoredWifiSsid.c_str() : "(none)");
    }

    // ── Validate stored ctrl mode — revert if not all slots saved ─────────────
    if (gCtrlMode == CTRL_LEARNED && !learnAllSlotsSaved()) {
        if (saveCtrlModeConfig((uint8_t)CTRL_PROTOCOL)) {
            gCtrlMode = CTRL_PROTOCOL;
            DBG_println(F("[LEARN] Stored learned mode invalid; reverted to PROTOCOL"));
        }
    }

    // ── Detach hybrid ISR on GPIO3 — hand GPIO3 to ble_irrecv ────────────────
    // ir_receiver_setup() already attached the hybrid edge ISR on IR_RECV_PIN (=3).
    // Detaching it here lets ble_irrecv.enableIRIn() install its own standard ISR.
    // After BLE config exits via ESP.restart(), ir_receiver_setup() runs again and
    // re-attaches the hybrid ISR.
    detachInterrupt(digitalPinToInterrupt(IR_RECV_PIN));

    // ── WiFi scan (LED stays in fast-blink WIFI_SCAN state) ───────────────────
    performWifiScan();

    // ── BLE setup (advertising starts after this) ─────────────────────────────
    setupBle();
    setLedBase(LED_BLE_ADV);

    // Seed both timeout timers the moment advertising begins.
    // gAdvStartMs    — 1-min window before first connection; reset on disconnect.
    // gLastActivityMs — 5-min idle window once connected; reset on every command.
    gAdvStartMs     = millis();
    gLastActivityMs = millis();
    DBG_printf("[BLE] Timeouts: adv=%lus  inactivity=%lus\n",
               kAdvTimeoutMs / 1000UL, kInactTimeoutMs / 1000UL);

    // ── IR receiver for config mode ───────────────────────────────────────────
#if DECODE_HASH
    ble_irrecv.setUnknownThreshold(kBleMinUnknownSize);
#endif
    ble_irrecv.setTolerance(kBleTolerancePct);
    ble_irrecv.enableIRIn();

    DBG_println(F("[BLE] Config mode running. Point phone's BLE scanner at device."));
    DBG_printf("[BLE] TX pin=GPIO%d  RX pin=GPIO%d  LED=GPIO%d\n",
               kIrLed, kBleRecvPin, LED_PIN);
    DBG_println(F("[BLE] Send 'restart' command to exit config mode after saving."));

    // ── Blocking config loop ──────────────────────────────────────────────────
    while (true) {
        pumpLed();

        // ── Advertising timeout ───────────────────────────────────────────────
        // No client connected within kAdvTimeoutMs of advertising (or last
        // disconnect).  Restart with ESP_RST_SW → next boot skips portal.
        if (!gBleConnected &&
            (long)(millis() - gAdvStartMs) >= (long)kAdvTimeoutMs) {
            DBG_println(F("[BLE] Advertising timeout — no client connected."
                          " Rebooting to normal operation."));
            DBG_flush();
            delay(100);
            ESP.restart();
        }

        // ── Inactivity timeout ────────────────────────────────────────────────
        // Client connected but sent no command for kInactTimeoutMs.
        // Restart with ESP_RST_SW → next boot skips portal.
        if (gBleConnected &&
            (long)(millis() - gLastActivityMs) >= (long)kInactTimeoutMs) {
            DBG_println(F("[BLE] Inactivity timeout — client idle 5 min."
                          " Rebooting to normal operation."));
            DBG_flush();
            delay(100);
            ESP.restart();
        }

        pumpBleNotifications();
        processDeferredJobs();

        // Send cached Wi-Fi list to newly connected phone
        const uint8_t wifiMsgsNeeded = gWifiCount == 0 ? 1 : (uint8_t)(gWifiCount + 1);
        if (gWifiSendPending && bleNotifyQueueHasRoom(wifiMsgsNeeded)) {
            gWifiSendPending = false;
            sendWifiListToBle();
        }

        // Handle live re-scan request (wscan command)
        if (gWifiScanPending) {
            gWifiScanPending = false;
            performWifiScan();
            setLedBase(gBleConnected ? LED_BLE_CONN : LED_BLE_ADV);
            sendWifiListToBle();
        }

        // Restart BLE advertising after disconnect
        if (gNeedsAdvRestart) {
            gNeedsAdvRestart = false;
            NimBLEDevice::startAdvertising();
            DBG_println(F("[BLE] Advertising restarted"));
        }

        // Execute queued TX — always before IR decode
        executeTx();

        // Find-receiver mode — queue t=24 every 3 s while TX slot is free
        if (gFindRxActive && txQueueIsEmpty() &&
            (long)(millis() - gFindRxNextMs) >= 0) {
            if (queueTxJob(24, TX_POWER_KEEP, false))
                gFindRxNextMs = millis() + 3000UL;
        }

        // IR decode — standard IRrecv path (save-buffer mode)
        if (ble_irrecv.decode(&ble_results)) {
            // Print decoded frame to debug port
            uint32_t now = millis();
            DBG_printf(D_STR_TIMESTAMP " : %06u.%03u\n",
                       (uint32_t)(now / 1000), (uint32_t)(now % 1000));
            if (ble_results.overflow)
                DBG_printf(D_WARN_BUFFERFULL "\n", kBleCaptureBufferSize);
            DBG_println(D_STR_LIBRARY "   : v" _IRREMOTEESP8266_VERSION_STR "\n");
            DBG_print(resultToHumanReadableBasic(&ble_results));
            String acDesc = IRAcUtils::resultAcToString(&ble_results);
            if (acDesc.length())
                DBG_println(D_STR_MESGDESC ": " + acDesc);
            yield();
            if (gRawEnabled)
                DBG_println(resultToTimingInfo(&ble_results));
            DBG_println(resultToSourceCode(&ble_results));
            yield();

            // Learn capture hook
            if (gActiveLearnSlot < LEARN_NUM_SLOTS &&
                gLearnCaptureArmed &&
                gSlotState[gActiveLearnSlot] != SLOT_SAVED) {
                if (learnStoreCapture(&ble_results)) {
                    bleSend("LRN:CAPTURED:" + String(gActiveLearnSlot));
                    bleSend("LRN:SLOT:" + String(gActiveLearnSlot) + ":CAPTURED");
                    bleSend("LRN:LEN:"  + String(gLearnRamLen));
                } else {
                    bleSend("ERR:Capture failed — point remote directly at sensor");
                }
            }
            sendDecodedToBle(&ble_results);
        }
    }
    // Never reached — loop exits only via ESP.restart() from BleRxCB "restart"
}
