#pragma once
#include <Arduino.h>

// ── Status LED GPIO ───────────────────────────────────────────────────────────
// Change LED_PIN to whichever free GPIO your PCB uses for the indicator LED.
// Used GPIO summary: 3=IR_RX  5=IR_TX  10=LED  11=UART_TX  12=UART_RX  (GPIO6 free — button removed)
#define LED_PIN  10

// ── Internal state ────────────────────────────────────────────────────────────
static bool          _led_state       = false;
static unsigned long _led_last_toggle = 0;

// ── led_init() ────────────────────────────────────────────────────────────────
// Call once in setup() during peripheral init.
inline void led_init() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
}

// ── led_off() ─────────────────────────────────────────────────────────────────
// Turn LED off. Call before entering light sleep.
inline void led_off() {
    _led_state = false;
    digitalWrite(LED_PIN, LOW);
}

// ── led_on() ──────────────────────────────────────────────────────────────────
// Turn LED on solidly. Used on timer wake before WiFi is attempted.
// Also resets _led_last_toggle so that a subsequent led_update() call does NOT
// immediately flip the LED off (the 500ms guard would otherwise pass instantly
// because _led_last_toggle still holds a timestamp from the previous wake cycle).
inline void led_on() {
    _led_state = true;
    _led_last_toggle = millis();   // anchor — prevents immediate override by led_update()
    digitalWrite(LED_PIN, HIGH);
}

// ── led_sht20_ok() ───────────────────────────────────────────────────────────
// 2 slow blinks after sht20_setup() — confirms sensor is responding correctly.
// Blocking ~1200 ms total (2 × 300ms ON + 300ms OFF).
inline void led_sht20_ok() {
    for (int i = 0; i < 2; i++) {
        digitalWrite(LED_PIN, HIGH); delay(300);
        digitalWrite(LED_PIN, LOW);  delay(300);
    }
    _led_state = false;
}

// ── led_sht20_fail() ─────────────────────────────────────────────────────────
// 5 rapid blinks after sht20_setup() — signals sensor read failure (I2C error).
// Blocking ~800 ms total (5 × 80ms ON + 80ms OFF).
inline void led_sht20_fail() {
    for (int i = 0; i < 5; i++) {
        digitalWrite(LED_PIN, HIGH); delay(80);
        digitalWrite(LED_PIN, LOW);  delay(80);
    }
    _led_state = false;
}

// ── led_ir_burst() ────────────────────────────────────────────────────────────
// Brief rapid 4-flash burst after Handle_AC() completes — confirms IR was sent.
// Blocks ~320 ms total (4 × 40ms ON + 40ms OFF). Called inside Handle_AC().
inline void led_ir_burst() {
    for (int i = 0; i < 4; i++) {
        digitalWrite(LED_PIN, HIGH); delay(40);
        digitalWrite(LED_PIN, LOW);  delay(40);
    }
    _led_state = false;
}

// ── led_update(wifiOk, mqttOk) ────────────────────────────────────────────────
// Non-blocking status indicator. Call at the start of each WiFi resync wake.
//   WiFi + MQTT both up → solid ON
//   Otherwise           → slow 500 ms blink (connecting / no network)
inline void led_update(bool wifiOk, bool mqttOk) {
    if (wifiOk && mqttOk) {
        digitalWrite(LED_PIN, HIGH);
        _led_state = true;
        return;
    }
    unsigned long now = millis();
    if (now - _led_last_toggle >= 500UL) {
        _led_last_toggle = now;
        _led_state = !_led_state;
        digitalWrite(LED_PIN, _led_state ? HIGH : LOW);
    }
}

// ── led_scanning() ────────────────────────────────────────────────────────────
// 3 slow blinks (~1.2 s total) before WiFi scan — distinct from portal rapid blink.
// Blocking but harmless: called once before WiFi.scanNetworks() which itself blocks.
inline void led_scanning() {
    for (int i = 0; i < 3; i++) {
        digitalWrite(LED_PIN, HIGH); delay(200);
        digitalWrite(LED_PIN, LOW);  delay(200);
    }
    _led_state = false;   // portal loop's led_portal_update() starts from known OFF state
}

// ── led_portal_update() ───────────────────────────────────────────────────────
// Rapid 100 ms blink — non-blocking, call every config portal loop iteration.
inline void led_portal_update() {
    unsigned long now = millis();
    if (now - _led_last_toggle >= 100UL) {
        _led_last_toggle = now;
        _led_state = !_led_state;
        digitalWrite(LED_PIN, _led_state ? HIGH : LOW);
    }
}
