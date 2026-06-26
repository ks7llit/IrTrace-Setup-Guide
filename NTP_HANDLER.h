#pragma once
#include <Arduino.h>
#include <time.h>
#include <esp_task_wdt.h>

// ── NTP configuration ─────────────────────────────────────────────────────────
#define NTP_SERVER  "216.239.35.0"   // time.google.com IP — no DNS needed
#define NTP_GMT_OFFSET_SEC  19800       // GMT+5:30 = 5*3600 + 30*60

// =============================================================================
// NTP helper
// =============================================================================
static String _getNTPTime() {
    struct tm ti;
    if (!getLocalTime(&ti, 500)) return "null";
    char buf[20];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &ti);
    return String(buf);
}

// =============================================================================
// ISO 8601 datetime parser
// =============================================================================

// Parse "YYYY-MM-DDTHH:MM:SS" (local IST time, no TZ suffix) → UTC epoch (time_t).
// configTime(NTP_GMT_OFFSET_SEC, …) is called in connectWiFi() before any MQTT
// callback fires, so the POSIX TZ is already set to GMT+5:30 by the time this
// function runs. mktime() therefore treats the struct as IST local time and
// returns the correct UTC epoch directly — no manual offset subtraction needed.
// Returns 0 on parse failure.
static time_t _parseIso8601(const char* s) {
    struct tm t = {};
    if (sscanf(s, "%d-%d-%dT%d:%d:%d",
               &t.tm_year, &t.tm_mon, &t.tm_mday,
               &t.tm_hour, &t.tm_min, &t.tm_sec) != 6) return 0;
    t.tm_year -= 1900;   // tm_year is years since 1900
    t.tm_mon  -= 1;      // tm_mon is 0-based
    t.tm_isdst = -1;
    time_t epoch = mktime(&t);   // TZ=IST set by configTime → returns UTC epoch
    if (epoch == (time_t)-1) return 0;
    return epoch;
}

// =============================================================================
// NTP sync helper — up to 3 attempts × 5 s each.
// Calls configTime() to set TZ=IST and kick the NTP query, then polls
// time(nullptr) until a valid epoch (> year 2001) arrives or all retries expire.
// Updates internal RTC automatically (SNTP does this); logs the drift if the
// RTC already had a valid time and the correction exceeds 2 s.
// Returns true on success, false if all attempts fail.
// =============================================================================
static bool _ntpSync() {
    time_t rtcBefore = time(nullptr);
    bool   rtcWasValid = (rtcBefore > 1000000000L);

    if (rtcWasValid) {
        struct tm ti; localtime_r(&rtcBefore, &ti);
        char buf[24]; strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &ti);
        DBG_printf("[NTP] RTC before sync: epoch=%ld  local=%s IST\n",
                   (long)rtcBefore, buf);
    } else {
        DBG_printf("[NTP] RTC before sync: epoch=%ld  ← NOT SYNCED / invalid\n",
                   (long)rtcBefore);
    }

    // configTime sets TZ to IST and sends the first NTP request
    configTime(NTP_GMT_OFFSET_SEC, 0, NTP_SERVER);

    for (int attempt = 1; attempt <= 3; attempt++) {
        DBG_printf("[NTP] Attempt %d/3 — querying %s (5 s window)...\n",
                   attempt, NTP_SERVER);
        unsigned long t0 = millis();
        while (millis() - t0 < 5000UL) {
            time_t now = time(nullptr);
            if (now > 1000000000L) {                       // valid epoch
                struct tm ti; localtime_r(&now, &ti);
                char buf[24]; strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &ti);
                DBG_printf("[NTP] Synced on attempt %d  epoch=%ld  local=%s IST\n",
                           attempt, (long)now, buf);
                if (!rtcWasValid) {
                    DBG_println("[NTP] RTC was unset — initialized from NTP");
                } else {
                    long drift = (long)(now - rtcBefore);
                    if (labs(drift) > 2) {
                        DBG_printf("[NTP] RTC corrected: drift was %+lds\n", drift);
                    } else {
                        DBG_printf("[NTP] RTC was accurate (drift %+lds < 2s — no update needed)\n",
                                   drift);
                    }
                }
                return true;
            }
            esp_task_wdt_reset();   // pet every 200 ms inside the 5 s NTP window
            delay(200);
        }
        DBG_printf("[NTP] Attempt %d/3 timed out — %s\n",
                   attempt, (attempt < 3 ? "retrying..." : "giving up"));
        if (attempt < 3) { configTime(NTP_GMT_OFFSET_SEC, 0, NTP_SERVER); delay(500); }
    }

    // All attempts failed — report fallback RTC state
    time_t fallback = time(nullptr);
    if (fallback > 1000000000L) {
        struct tm ti; localtime_r(&fallback, &ti);
        char buf[24]; strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &ti);
        DBG_printf("[NTP] FAILED — using cached RTC  epoch=%ld  local=%s IST\n",
                   (long)fallback, buf);
    } else {
        DBG_printf("[NTP] FAILED — RTC is INVALID (epoch=%ld)  event timing unreliable!\n",
                   (long)fallback);
    }
    return false;
}
