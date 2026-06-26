/*
 * Now the code wroks this way if the  2 main mode :
 * Battery Powered Mode :
 *  ->the Controller is in sleep wakes up by 2 event 
 *   1)IR frame got recivied  (Realted header files IR_RECEIVER.h)
 *     1.0-device recives the IR frame then it decodes the frame saves  this info in RTC varibales  ( Device act as Tracker , Keep log of User's Ac remote Sended Commands)
 *     ->AC Power state ON or OFF and Set Temperature
 *     1.1 goes back to sleep after 1 sec (AWAKE_WINDOW_MS = 1000 ms)
 *   2)Periodic Timer (Realted header files IR_TRANSMITTER.h,MQTT.h)
 *      2.0-device Wakes Up connects to the wifi established mqtt connetion
 *      2.1-then device check on the reatained mqtt message is there any message for the device to execute, if there is then it perform accordingly(send IR command to AC to set Temp/Power, device ACT as AC remote)
 *      2.2-then reads temperature SHT20 sensor
 *      2.3- send the last recived frame(from user's own AC remote) info to the mqtt topic , with the latest accquried temp,data
 *      2.4- disbled the WiFi then goes back to sleep
 *      
 * Supply Mode:
 *    same proceddure but device will not be putted in the sleep always awake:
 *   
 * 
*/
#include <HardwareSerial.h>

// ── NVS persistence ──────────────────────────────────────────────────────────
// 1 = Production : reads/writes NVS flash (credentials survive reboot)
// 0 = Testing    : uses hardcoded defaults only, NVS flash never touched
#define NVS_ENABLED  1   // <── change only here

// ── Task Watchdog Timer ───────────────────────────────────────────────────────
// Single place to tune the WDT timeout.
// Must exceed the longest single blocking phase between consecutive resets:
//   WiFi connect   : resets every 500 ms  (max 5 s)
//   NTP sync       : resets every 200 ms  (max 5 s per attempt)
//   MQTT connect   : resets every 1 s     (max 1 s)
//   Commissioning  : resets every 10 ms   (max 30 s window, but keeps resetting)
// 30 s sits comfortably above all phases. Raise only if you lengthen WIFI_MAX_ATTEMPTS.
#define WDT_TIMEOUT_SEC  30   // ← change only here

// ── Debug serial port selection ───────────────────────────────────────────────
// DBG_PORT_UART  — hardware UART1 on TX=GPIO11 / RX=GPIO12  (default, battery use)
// DBG_PORT_USB   — USB CDC Serial  (plug-in dev/debug on a desk)
// Change ONLY this one line to switch:
#define DBG_PORT_UART  0
#define DBG_PORT_USB   1
#define DBG_PORT  DBG_PORT_UART   // <── change only here

// ── Debug UART pins (used only when DBG_PORT == DBG_PORT_UART) ───────────────
#define UART_TX_PIN  11
#define UART_RX_PIN  12
#define UART_BAUD    115200

// MySerial instance is defined once in the .ino file.
extern HardwareSerial MySerial;




#include <ArduinoJson.h>
#include <Arduino.h>
#include <esp_task_wdt.h>   // esp_task_wdt_delete / esp_task_wdt_add for OTA safety

#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <NimBLEDevice.h>

#include <otadrive_esp.h>
// ── IR brand headers ──────────────────────────────────────────
#include "ir_Mitsubishi.h"
#include "ir_MitsubishiHeavy.h"
#include "ir_Daikin.h"
#include "ir_Fujitsu.h"
#include "ir_Panasonic.h"
#include "ir_Samsung.h"
#include "ir_LG.h"
#include "ir_Hitachi.h"
#include "ir_Toshiba.h"
#include "ir_Haier.h"
#include "ir_Kelvinator.h"
#include "ir_Gree.h"
#include "ir_Midea.h"
#include "ir_Coolix.h"
#include "ir_Carrier.h"
#include "ir_Sharp.h"
#include "ir_Whirlpool.h"
#include "ir_Electra.h"
#include "ir_Vestel.h"
#include "ir_Tcl.h"
#include "ir_Teco.h"
#include "ir_Goodweather.h"
#include "ir_Neoclima.h"
#include "ir_Amcor.h"
#include "ir_Airwell.h"
#include "ir_Delonghi.h"
#include "ir_Sanyo.h"
#include "ir_Voltas.h"
#include "ir_Mirage.h"
#include "ir_Corona.h"
#include "ir_Airton.h"
#include "ir_Ecoclim.h"
#include "ir_Kelon.h"
#include "ir_Rhoss.h"
#include "ir_Technibel.h"
#include "ir_Transcold.h"
#include "ir_Trotec.h"
#include "ir_Truma.h"
#include "ir_Bosch.h"
#include "ir_Argo.h"
#include "ir_Eurom.h"
#include "ir_York.h"




// MySerial instance — UART1 (only used when DBG_PORT == DBG_PORT_UART)
HardwareSerial MySerial(1);

// ── DBG port alias — resolved at compile time ─────────────────────────────────
// All DBG_* functions write to DBG_SERIAL, which resolves to either
// MySerial (UART1) or Serial (USB CDC) depending on DBG_PORT above.
// No runtime overhead — the compiler inlines the correct object directly.
#if DBG_PORT == DBG_PORT_UART
  #define DBG_SERIAL  MySerial
#else
  #define DBG_SERIAL  Serial
#endif

void DBG_BEGIN() {
#if DBG_PORT == DBG_PORT_UART
  MySerial.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(200);
#else
  Serial.begin(115200);
  delay(1000);   // wait for USB CDC to enumerate
#endif
}

void DBG_println(String cmd) {
  DBG_SERIAL.println(cmd);
}

void DBG_print(String cmd) {
  DBG_SERIAL.print(cmd);
}

// Printf-style formatting
void DBG_printf(const char* format, ...) {
  static char buffer[768];  // lives in BSS — FW-04 fix: 512→768 to fit ~700-byte event JSON
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  DBG_SERIAL.print(buffer);
}

void DBG_flush() {
  DBG_SERIAL.flush();
}

// ── WDT helpers ───────────────────────────────────────────────────────────────
// wdt_start() — subscribe current task to TWDT and immediately reset the timer.
//               Safe to call even if the task is already registered.
// wdt_stop()  — unsubscribe current task from TWDT.
//               Safe to call even if the task was never registered (no-op).
// Use wdt_stop() before any indefinitely-long or CPU-halting operation
// (light sleep, config portal, OTA flash) and wdt_start() immediately after.
inline void wdt_start() {
    esp_task_wdt_add(NULL);   // subscribe loopTask to TWDT
    esp_task_wdt_reset();     // immediately pet — starts fresh WDT_TIMEOUT_SEC window
}
inline void wdt_stop() {
    esp_task_wdt_delete(NULL); // unsubscribe — silently ignores if not registered
}

// ── AC state tracker ─────────────────────────────────────────────────────────
// Shared by IR_RECEIVER.h (writes Ac_Remote) and MQTT.h (writes Smart_Ac_Remote,
// reads both for publish). Defined here — before the #includes — so all headers
// see the type. Light sleep preserves SRAM, so plain globals are sufficient.

struct Ac_Command_Tracker {
    bool     valid     = false;
    String   power;          // "ON" | "OFF" | ""
    String   mode;           // "cool" | "heat" | "dry" | "auto" | "fan"
    uint8_t  temp      = 24;
    String   fan;            // populated from IR decode; always "" for MQTT-sourced
    String   timestamp;      // ISO8601 "YYYY-MM-DDTHH:MM:SS" from ESP internal RTC
    time_t   epochTime  = 0; // UNIX epoch of last decoded frame; 0 = never set / unknown
    String   protocol;       // IR protocol name (e.g. "TEKNOPOINT", "DAIKIN", "NEC"); "" for MQTT-sourced
    uint32_t irCount   = 0;  // monotonic counter — incremented on every decoded IR frame
};

Ac_Command_Tracker Ac_Remote;        // last state seen from user's physical AC remote
Ac_Command_Tracker Smart_Ac_Remote;  // last state sent by this device via MQTT /event

// Last /event eventId this device has already executed.
// On every periodic wake the broker re-delivers the retained /event message.
// If the eventId matches what we already ran, we skip IR transmission.
// Backend must include an "eventId" field in every /event JSON and change it
// only when a new demand-response event should be executed.
String lastProcessedCmdUID = "";

// Tracks when the last MQTT sync cycle completed.
// Set to millis() at end of setup() so the first loop sync is one full interval later.
unsigned long lastSyncMs = 0;

// Adjusted wake timer — set by _getNextEventBoundarySec() in EVENT_HANDLER.h,
// consumed by enter_light_sleep() in IR_RECEIVER.h.
// 0 = use nvs_wake_sec (default); >0 = shortened sleep to hit event boundary.
// Defined here (before #includes) so both IR_RECEIVER.h and MQTT.h see it.
uint32_t nextWakeSec = 0;

// ── Include order ─────────────────────────────────────────────────────────────
//   NVS_CONFIG    → nvs_* globals + BLE NVS helpers (learnNvsSaveBlob etc.)
//   LED_INDICATOR → LED_PIN must be defined before IR_RECEIVER.h and BLE_CONFIG.h
//   IR_TRANSMITTER → includes IRsendRMT.h; defines irsend, acVariant, Handle_AC
//   IR_RECEIVER    → hybrid IR capture ISR + decoder bridge, writes Ac_Remote
//   IR_LEARN.h     → 16-slot learn model; learnNvs* from NVS_CONFIG.h must be above
//   BLE_CONFIG.h   → NimBLE config portal (run_ble_config) — replaces CONFIG_PORTAL.h
//   SHT20          → sensor driver
//   MQTT           → WiFi + MQTT logic; pulls in NTP_HANDLER.h and EVENT_HANDLER.h
#include "NVS_CONFIG.h"
#include "LED_INDICATOR.h"    // must be before IR_RECEIVER.h so LED_PIN is defined
#include "IR_TRANSMITTER.h"   // pulls in IRsendRMT.h
#include "IR_LEARN.h"         // must be before IR_RECEIVER.h — defines LEARN_MAX_RAWLEN,
                               // LEARN_NUM_SLOTS, gSlotState[], gCtrlMode, learnNvsLoadBlob()
                               // all used by learnMatchSlot() inside IR_RECEIVER.h
#include "IR_RECEIVER.h"
#include "BLE_CONFIG.h"       // NimBLE config portal — replaces CONFIG_PORTAL.h
#include "SHT20.h"
#include "BATTERY.h"
#include "MQTT.h"     // pulls in NTP_HANDLER.h and EVENT_HANDLER.h at the bottom



void setup() {

    DBG_BEGIN();
    DBG_printf("[HEAP] setup entry: free=%u min=%u maxBlock=%u\n",
               ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap());

    
  static const esp_task_wdt_config_t wdt_cfg = {
      .timeout_ms     = WDT_TIMEOUT_SEC * 1000UL,  // convert s → ms
      .idle_core_mask = 0,                          // don't monitor idle tasks
      .trigger_panic  = true                        // panic + reboot on timeout
  };
  // On ESP-IDF v5.x (ESP32-C5) esp_task_wdt_reconfigure() requires the TWDT
  // to be already initialised — the Arduino framework does not guarantee this.
  // Strategy: try reconfigure first; if the TWDT is not yet running
  // (ESP_ERR_INVALID_STATE), initialise it from scratch instead.
  // Any other error is fatal — ESP_ERROR_CHECK panics so a broken WDT
  // configuration never silently passes through to production.
  {
      const esp_err_t wdt_err = esp_task_wdt_reconfigure(&wdt_cfg);
      if (wdt_err == ESP_ERR_INVALID_STATE) {
          ESP_ERROR_CHECK(esp_task_wdt_init(&wdt_cfg));   // first-time init
      } else {
          ESP_ERROR_CHECK(wdt_err);                        // any other error = fatal
      }
  }
  wdt_start();
  DBG_printf("[WDT] Armed: timeout=%ds  panic=true\n", WDT_TIMEOUT_SEC);
  delay(200);

  
  // Drive IR TX pin LOW immediately — prevents floating GPIO5 from leaking current
  // through the TX LED circuit during the ~300 ms of init calls before irsend.begin().
  // irsend.begin() → IRsendRMT::begin() calls gpio_set_level(LOW) before handing
  // the pin to the RMT peripheral, so the pin stays LOW through the mux switch.
  pinMode(kIrLed, OUTPUT);
  digitalWrite(kIrLed, LOW);

  led_init();             // status LED — GPIO LED_PIN
  led_on();               // ON immediately at boot — off again before first sleep
  battery_setup();        // ADC resolution + attenuation for battery divider on GPIO4
  _readAndStoreBattery(); // pre-WiFi initial snapshot — gives _publishHealth() a valid value on first boot
  sht20_setup();
  if (sht20_check()) { led_sht20_ok(); } else { led_sht20_fail(); }

  // ── IR TX LED boot verification ───────────────────────────────────────────
  // Blinks GPIO5 (IR transmit LED) 3× so the field installer can confirm
  // the IR LED circuit is physically intact — open LED, broken PCB trace,
  // or missing drive transistor would produce no flashes.
  //
  // ⚠️  IR LEDs emit at 940 nm — INVISIBLE to the naked eye.
  // Verification: point a smartphone camera at the IR LED window.
  //   PASS : camera shows 3 clear white / purple flashes
  //   FAIL : no flashes visible → IR LED circuit fault
  //
  // GPIO5 is still in plain GPIO mode here — irsend.begin() is called below.
  // Loop ends LOW, which is the same state irsend.begin() enforces via
  // gpio_set_level(0) before handing the pin to the RMT peripheral.
  for (int i = 0; i < 3; i++) {
      digitalWrite(kIrLed, HIGH); delay(200);
      digitalWrite(kIrLed, LOW);  delay(200);
  }

  ir_receiver_setup();    // hybrid GPIO ISR + hardware timer, no enableIRIn()
  irsend.begin();
    


  


  // ── 2. NVS config ─────────────────────────────────────────────────────────
  nvs_load();
  nvs_inc_boot_count();
  // ── Sync acPower from restored NVS IR state ──────────────────────────────
  // If NVS has a valid IR snapshot, align the acPower tracker so Handle_AC()
  // uses the correct pre-reboot power state on the very first timer wake.
  // Only done when nvs_ir_valid=true — leaves default false if no prior data.
  if (nvs_ir_valid) acPower = (Ac_Remote.power == "ON");

  // ── Restore currentEvent from NVS event snapshot ─────────────────────────
  // nvs_load() read all nvs_ev_* globals. Populate currentEvent here, after
  // all headers are in scope. The evaluator in _evaluateAndExecuteEvent() will
  // pick it up on the first timer wake and continue from the saved state.
  if (nvs_ev_valid) {
      currentEvent.valid           = true;
      currentEvent.eventId         = nvs_ev_id;
      currentEvent.startEpoch      = (time_t)nvs_ev_start;
      currentEvent.endEpoch        = (time_t)nvs_ev_end;
      currentEvent.setPoint        = nvs_ev_sp;
      currentEvent.onSent          = nvs_ev_onsent;
      currentEvent.endActed        = nvs_ev_endact;
      currentEvent.overwritten     = nvs_ev_owrt;
      currentEvent.preEventTemp    = nvs_ev_pretemp;
      currentEvent.preEventPower   = (nvs_ev_prepwr == 1) ? "ON" : (nvs_ev_prepwr == 0) ? "OFF" : "";
      currentEvent.preEventIrCount = nvs_ev_preirc;
      currentEvent.skipped         = nvs_ev_skip;
      currentEvent.hardBlocked     = nvs_ev_hblk;
  }

  DBG_printf("[HEAP] after nvs_load: free=%u\n", ESP.getFreeHeap());


   

  DBG_println("\n[SYSTEM] Starting...");







/*
  // ── 1. Serial init ────────────────────────────────────────────────────────
#if CODE_OPERATION_MODE == SUPPLY_MODE
  Serial.begin(115200);
  delay(1000);  // wait for USB CDC to enumerate
#else
  MySerial.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(200);
#endif

*/


 

  acVariant = nvs_variant;
  DBG_println("========== NVS Saved Configuration ==========");
  DBG_printf("  Config valid  : %s\n",    nvs_valid ? "YES" : "NO (first boot)");
  DBG_printf("  WiFi SSID     : %s\n",    nvs_ssid.length()  ? nvs_ssid.c_str()  : "(not set)");
  DBG_printf("  WiFi Password : %s\n",    nvs_pass.length()  ? nvs_pass.c_str()  : "(not set)");
  DBG_printf("  AC Variant    : %d\n",    nvs_variant);
  DBG_printf("  Device UID    : %s\n",    nvs_uid.length()   ? nvs_uid.c_str()   : "(not set)");
  DBG_printf("  Wake Interval : %u s (%u min)\n", nvs_wake_sec, nvs_wake_sec / 60);
  DBG_println("=============================================");
  lastProcessedCmdUID = nvs_last_uid;   // restore from NVS — prevents power-cycle replay

  DBG_println("========== NVS Restored IR State    ==========");
  if (nvs_ir_valid) {
    DBG_printf("  IR Valid    : YES\n");
    DBG_printf("  Last Temp   : %d C\n",  Ac_Remote.temp);
    DBG_printf("  Last Power  : %s\n",    Ac_Remote.power.length() ? Ac_Remote.power.c_str() : "UNKNOWN");
    DBG_printf("  Last Seen   : %s\n",    Ac_Remote.timestamp.length() ? Ac_Remote.timestamp.c_str() : "(no timestamp)");
    DBG_printf("  IR Count    : %lu\n",   (unsigned long)Ac_Remote.irCount);
    DBG_printf("  acPower set : %s\n",    acPower ? "true (ON)" : "false (OFF)");
  } else {
    DBG_println("  IR Valid    : NO — first boot or factory reset, using defaults");
  }
  DBG_println("===============================================");

  DBG_println("========== NVS Restored Event State ==========");
  if (nvs_ev_valid) {
    DBG_printf("  Event Valid  : YES\n");
    DBG_printf("  Event ID     : %s\n",  nvs_ev_id.c_str());
    DBG_printf("  Start Epoch  : %lld\n", (long long)nvs_ev_start);
    DBG_printf("  End Epoch    : %lld\n", (long long)nvs_ev_end);
    DBG_printf("  Set Point    : %d C\n", nvs_ev_sp);
    DBG_printf("  onSent       : %s\n",   nvs_ev_onsent ? "YES" : "NO");
    DBG_printf("  endActed     : %s\n",   nvs_ev_endact ? "YES" : "NO");
    DBG_printf("  overwritten  : %s\n",   nvs_ev_owrt   ? "YES" : "NO");
    DBG_printf("  PreEvent Tmp : %d C\n", nvs_ev_pretemp);
    DBG_printf("  PreEvent Pwr : %s\n",   nvs_ev_prepwr == 1 ? "ON" : nvs_ev_prepwr == 0 ? "OFF" : "UNKNOWN");
    DBG_printf("  PreEvent IRC : %lu\n",  (unsigned long)nvs_ev_preirc);
    DBG_printf("  Skipped      : %s\n",   nvs_ev_skip ? "YES" : "NO");
    DBG_printf("  HardBlocked  : %s\n",   nvs_ev_hblk ? "YES" : "NO");
  } else {
    DBG_println("  Event Valid  : NO — no active event in NVS");
  }
  DBG_println("===============================================");



  // ── 3. BLE config portal on every manual POWERON ─────────────────────────
  // ESP_RST_POWERON fires only when power is physically cycled by the user.
  // Timer wakes (light sleep) and software restarts (after BLE save → restart)
  // produce ESP_RST_SW or ESP_RST_DEEPSLEEP — those skip the portal entirely.
  // run_ble_config() exits only via ESP.restart() (user sends "restart" BLE cmd),
  // which sets reset reason to ESP_RST_SW so the next boot goes straight to ops.
  if (esp_reset_reason() == ESP_RST_POWERON) {
    DBG_println("[SETUP] POWERON detected — launching BLE config portal...");
    DBG_flush();
    learnInit();         // scan irlearn NVS, mark saved slots (required before run_ble_config)
    run_ble_config();    // never returns — exits via ESP.restart()
  }

  // ── Normal boot: load ctrl mode + IR learn slot states from NVS ─────────────
  // learnInit() scans the irlearn NVS partition and populates gSlotState[] so
  // learnPrepareReplay() can check SLOT_SAVED before attempting NVS reads at
  // event time.  gCtrlMode must also be loaded here — it defaults to
  // CTRL_PROTOCOL (0) and stays wrong for the whole session if not loaded.
  // (learnInit() is already called in the POWERON path above, before run_ble_config.)
  learnInit();
  // nvs_load_ctrl() returns 0xFF on a fresh device (key never written).
  // Casting 0xFF to CtrlMode gives 255 — not CTRL_PROTOCOL(0) or CTRL_LEARNED(1).
  // IR_RECEIVER uses  "if (CTRL_PROTOCOL) ... else (learned)":  0xFF → learned RX  ❌
  // EVENT_HANDLER uses "if (CTRL_LEARNED) ... else (protocol)":  0xFF → protocol TX ✅
  // Clamp to CTRL_PROTOCOL for any value that is not explicitly CTRL_LEARNED.
  { const uint8_t raw = nvs_load_ctrl();
    gCtrlMode = (raw == (uint8_t)CTRL_LEARNED) ? CTRL_LEARNED : CTRL_PROTOCOL; }
  DBG_printf("[SETUP] ctrlMode=%s\n", gCtrlMode == CTRL_LEARNED ? "LEARNED" : "PROTOCOL");

  { const uint8_t raw = nvs_load_event_mode();
    gEventMode = (raw == (uint8_t)EVENT_SMART) ? EVENT_SMART : EVENT_SIMPLE; }
  DBG_printf("[SETUP] eventMode=%s\n", gEventMode == EVENT_SMART ? "SMART" : "SIMPLE");

  // ── 4. Peripheral init ────────────────────────────────────────────────────
  
  
  // ── 8. Read SHT20 — 3 attempts, fallback 0.0 on all failures ─────────────
  float roomTemp = 0.0f, roomHum = 0.0f;
  bool sht20Ok = false;
  for (int i = 0; i < 3; i++) {
    sht20_read(&roomTemp, &roomHum);
    if (roomTemp < 998.0f && roomTemp > -40.0f) {
      sht20Ok = true;
      break;
    }
    DBG_printf("[SHT20] Read attempt %d/3 failed (temp=%.1f hum=%.1f) — retrying\n", i + 1, roomTemp, roomHum);
    roomTemp = 0.0f; roomHum = 0.0f;
    delay(200);
  }

  DBG_println("========== SHT20 Sensor Reading ==========");
  if (sht20Ok) {
    DBG_printf("  Temperature : %.2f C\n", roomTemp);
    DBG_printf("  Humidity    : %.2f %%\n", roomHum);
    DBG_println("  Status      : OK");
  } else {
    DBG_println("  Status      : ERROR — sensor not responding");
    DBG_printf("  Last raw    : temp=%.1f  hum=%.1f\n", roomTemp, roomHum);
    DBG_println("  Check       : I2C wiring (SDA=GPIO8, SCL=GPIO9), pull-ups, sensor power");
  }
  DBG_println("===========================================");



  // ── 5. WiFi connect + NTP sync ──────────────────────────────────────────
  if (!connectWiFi()) {
    DBG_println("[SETUP] WiFi failed — timestamps will show null until next sync");
  }
  String envTime = _getNTPTime();

  // ── 6. MQTT connect ─────────────────────────────────────────────────────
  if (WiFi.status() == WL_CONNECTED) {
    if (!connectMQTT()) {
      DBG_println("[SETUP] MQTT failed — will retry on first timer wake");
    }
  }

  // ── 7. Process retained /event (5-second window) ────────────────────────
  // Broker delivers any retained message within ~200ms; 5s gives headroom
  // for slow brokers. eventId dedup skips it if already executed before the reboot.
  // If "update1" arrives during this window, break out immediately to start OTA.
  if (mqtt.connected()) {
    unsigned long cmdDeadline = millis() + 5000UL;
    while (millis() < cmdDeadline) {
      mqtt.loop();
      esp_task_wdt_reset();
      delay(50);
      if (_otaTriggered) {
        DBG_println("[SETUP] OTA trigger received — exiting commissioning window early");
        break;
      }
    }
  }

  // ── 8. Publish initial /status + /health ────────────────────────────────
  if (mqtt.connected()) {
    bool sht20Err = (roomTemp == 0.0f && roomHum == 0.0f);
    _publishHeartbeatStatus(roomTemp, roomHum, envTime, sht20Err);
    _publishHealth(roomTemp, roomHum, envTime, sht20Err);
    DBG_println("[SETUP] Initial /status + /health published");
  }

  // ── 9. OTA — execute if triggered during the 5-second commissioning window ─
  // Must run BEFORE wifiDisconnect() — download still needs WiFi.
  // _runOTA() disables the task WDT internally so the blocking flash won't cause
  // a mid-flash reboot. On success the library calls ESP.restart() automatically;
  // on no-update or error it returns and the normal sleep sequence continues.
  if (_otaTriggered) {
    DBG_println("[SETUP] OTA triggered — running update before first sleep...");
    led_ir_burst();   // visual cue: OTA about to start
    _runOTA();
    DBG_println("[SETUP] OTA done (no update or error) — proceeding to sleep");
  }

  // ── 10. Disconnect WiFi + radio before first sleep ───────────────────────
  // Reconnects on each periodic timer wake via battery_mode_report_cycle().
  wifiDisconnect();
  _readAndStoreBattery(); // post-WiFi snapshot — stored for the first timer-wake health publish

  // ── 11. Evaluate stored /event with WiFi off — zero radio interference on IR TX ─
  // _publishEventStatus() queues to _pendingEventStatusJson (MQTT offline).
  // Flushed at step 3b on the next resync wake.
  _evaluateAndExecuteEvent();
  nextWakeSec = _getNextEventBoundarySec();   // FW-01 fix: adjust first sleep

  lastSyncMs = millis();


  DBG_println("[SETUP] Complete — entering loop");
  DBG_flush();
}

void loop() {
  esp_task_wdt_reset();
  // Light-sleep FSM — handles all wakeup causes:
  //   GPIO  IR_RECV_PIN  → decode frame → update Ac_Remote → 5s window → sleep
  //   Timer nvs_wake_sec → battery_mode_report_cycle() → sleep
  ir_receiver_loop();
}
