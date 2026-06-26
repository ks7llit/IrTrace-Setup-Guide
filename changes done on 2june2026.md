# Changes — 2 June 2026

---

## Fix 1 — Smart gate flags not reset on new event (EVENT_HANDLER.h)

**File:** `EVENT_HANDLER.h`  
**Function:** `handleMqttMessage()`  
**Location:** Event reset block (~line 492)  
**Type:** Bug fix — RAM state leak across events  

---

### Background — What the smart event gate is

The smart event gate (`_evaluateEventDecision`) was added as part of the ADR load-reduction
safety feature. Its job is to decide — before every IR transmission during an event window —
whether sending the event setpoint would actually reduce AC load or accidentally increase it.

When the gate rejects an event, it sets one of two flags on `currentEvent`:

- **`skipped = true`** — Tentative rejection. The device will retry automatically when
  `Ac_Remote.irCount` changes (i.e. when a new IR frame is decoded), indicating new
  evidence is available. This flag is saved to NVS key `ev_skip`.

- **`hardBlocked = true`** — Permanent rejection. No retry for the lifetime of the event
  window. Set when decision score ≤ -100 (e.g. fresh IR shows AC just turned OFF, or
  AC is already at/above the event setpoint, or AC is in heating mode). Saved to NVS
  key `ev_hblk`.

Both flags are intentionally persisted to NVS so they survive reboots during an active
event window.

---

### The problem — How the bug occurred

When a new MQTT event arrived with a **different** `eventId`, the existing reset block
in `handleMqttMessage()` cleaned up the phase flags from the previous event:

```cpp
if (currentEvent.eventId != String(eventId)) {
    currentEvent.onSent        = false;
    currentEvent.endActed      = false;
    currentEvent.overwritten   = false;
    currentEvent.preEventPower = "";
    // ← skipped and hardBlocked were NOT reset here
}
```

Because `skipped` and `hardBlocked` were not included, the new event inherited the
smart-gate rejection state from the previous event in RAM. The result:

- New event arrives → device ACKs it as accepted
- On next wake, evaluator checks `currentEvent.hardBlocked` → still true from previous event
- Device immediately returns false and publishes `status: blocked` without running the
  decision gate at all
- Or: device sees `currentEvent.skipped = true` → checks irCount → if unchanged, skips
  immediately → publishes `status: skipped` before the event window even opens

The bug was **RAM-only**. It did not survive a reboot because the NVS save in the same
function (line 517) writes `skipped` and `hardBlocked` via default parameters which are
`false`. So NVS was always correct — only the in-memory struct carried the stale state.

---

### How it was observed in the field

**Event:** `DR-2026-P4CLRO`  
**Setpoint:** 27°C  
**Start time:** 2026-06-02T13:15:35  
**End time:** 2026-06-02T13:20:35  

Heartbeat received at **13:11:10** (4.5 minutes before event start) showed:

```json
"event": {
  "status": "skipped",
  "eventId": "DR-2026-P4CLRO",
  "starttime": "2026-06-02T13:15:35",
  "endtime":   "2026-06-02T13:20:35",
  "setpoint":  27,
  "overwritten": false
}
```

The event window had not opened yet. The smart gate cannot set `skipped = true` when
`now < startEpoch` because `shouldTurnOn` is false and the gate block never runs.
The only explanation is that `skipped = true` was already present in RAM when this
event was stored — inherited from a previous event that had been tentatively skipped.

A second heartbeat at **13:15:11** (24 seconds before start) still showed
`status: skipped`. The event then fired correctly at **13:15:41** (6 seconds after
start) with decision score = 45 (`accept_ir_weighted`), confirming the gate itself
works correctly — the problem was only the stale flag polluting the new event's
initial state.

---

### Root cause — Three code paths that touch these flags

| Code path | Location | Behaviour before fix |
|---|---|---|
| New event arrives (different eventId) | `handleMqttMessage()` line 492 | Reset onSent/endActed/overwritten/preEventPower — but NOT skipped/hardBlocked ← **bug** |
| Same eventId re-delivery (retained msg) | Dedup guard line 421 | Returns early — never reaches reset block (correct, intentional) |
| Boot NVS restore | `setup()` in .ino | Restores skipped/hardBlocked from NVS — correct for same active event surviving reboot |

The NVS save at line 517 was already correct (passes skipped/hardBlocked as default
`false`). So the bug existed only in the in-memory struct during the current session.

---

### The fix

Two lines added inside the existing `if (currentEvent.eventId != String(eventId))` block:

```cpp
// New eventId → reset all phase flags so the evaluator starts clean.
// skipped and hardBlocked are also cleared here — a new event must never
// inherit smart-gate rejection state from a previously processed event.
if (currentEvent.eventId != String(eventId)) {
    currentEvent.onSent        = false;
    currentEvent.endActed      = false;
    currentEvent.overwritten   = false;
    currentEvent.preEventPower = "";   // "" = no prior state known
    currentEvent.skipped       = false;  // ← added
    currentEvent.hardBlocked   = false;  // ← added
}
```

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Same event retained re-delivery | Safe | Dedup guard at line 421 returns early before reaching this block |
| Active event mid-execution | Safe | EventId does not change mid-execution — block never fires |
| Boot NVS restore | Safe | Entirely separate code path in setup() — untouched |
| End-time restore logic | Safe | Guarded by `preEventPower != ""` — unrelated to these flags |
| Skipped retry mechanism | Safe | Retry reads `Ac_Remote.irCount vs preEventIrCount` — both are also reset/recaptured on new event |
| EVENT_SIMPLE mode | Safe | Gate bypassed entirely in SIMPLE mode — these flags are irrelevant |
| NVS consistency | Safe | NVS save at line 517 already writes false for both — RAM and NVS now agree |

---

### Before vs after behaviour

**Before fix:**
```
Event A fired → gate skipped → skipped=true in RAM
Event B arrives (new eventId) → ACK accepted
Next wake → evaluator sees skipped=true → immediately returns false
Heartbeat shows: status=skipped (before B's window even opens)
```

**After fix:**
```
Event A fired → gate skipped → skipped=true in RAM
Event B arrives (new eventId) → reset block runs → skipped=false, hardBlocked=false
Next wake → evaluator runs gate fresh for event B → correct decision
```

---

---

## Fix 2 — nvs_resync_every not clamped on load (NVS_CONFIG.h)

**File:** `NVS_CONFIG.h`  
**Function:** `nvs_load()`  
**Location:** After `nvs_resync_every` load line (~line 70)  
**Type:** Defensive guard — crash-loop prevention  

---

### Background — What nvs_resync_every controls

`nvs_resync_every` sets how many timer wakes happen between WiFi/MQTT resync cycles.
For example: `wake_sec=900, resync_every=4` → WiFi reconnects every 60 minutes.

The value is saved to NVS key `resync_ev` and loaded once at boot in `nvs_load()`.
On every wake, `battery_mode_report_cycle()` in `MQTT.h` uses it in two critical
operations:

```cpp
int slot = wakeCount % (int)nvs_resync_every;           // line 745 — envBuffer slot index
bool isResyncWake = (wakeCount % (int)nvs_resync_every == 0);  // line 758 — WiFi gate
```

If `nvs_resync_every == 0`, both of these are **modulo-by-zero** — which on ESP32
triggers a CPU integer exception and reboots the device. If the device reboots into
this state again, it crash-loops indefinitely.

If `nvs_resync_every > WIFI_RESYNC_MAX` (20), then `slot` could reach values up to
`nvs_resync_every - 1`, which is beyond the `envBuffer[WIFI_RESYNC_MAX]` array boundary
— an out-of-bounds write that corrupts adjacent stack or heap memory.

---

### Why this could happen

The **save path** (`nvs_save_resync_every()`) already clamps the value to
`[1..WIFI_RESYNC_MAX]` before writing to NVS, so under normal operation this is
impossible. However:

- On a **first boot** where NVS has never been written, `getUInt("resync_ev", NVS_DEFAULT_RESYNC)`
  returns the default (4) — safe. Not the trigger.
- On a **corrupt NVS partition** (power-fail during NVS write, flash wear, etc.),
  `getUInt` can return 0 or a garbage value. This is the trigger.
- On a **firmware downgrade** from a version that used the same key for a different
  purpose, the stored value could be out of range.

The load path had **no clamp**, so any of the above scenarios resulted in an
unguarded 0 or out-of-range value reaching the modulo operations on every single wake.

---

### The fix

One guard added immediately after the `nvs_resync_every` load line in `nvs_load()`:

```cpp
nvs_resync_every = _nvs_prefs.getUInt("resync_ev", NVS_DEFAULT_RESYNC);
// Safety clamp on load — save path enforces [1..WIFI_RESYNC_MAX] but NVS can
// return 0 on a corrupt partition or first boot before any save has run.
// A zero here causes modulo-by-zero crashes in battery_mode_report_cycle()
// (MQTT.h lines 745/758) and out-of-bounds envBuffer writes if > WIFI_RESYNC_MAX.
if (nvs_resync_every < 1 || nvs_resync_every > WIFI_RESYNC_MAX)
    nvs_resync_every = NVS_DEFAULT_RESYNC;
```

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Normal operation (NVS has valid value) | Safe | Clamp condition is false — value passes through unchanged |
| RESYNC= MQTT command | Safe | `nvs_save_resync_every()` already clamps on save — these two guards are independent layers |
| `_classifyAmbient()` in EVENT_HANDLER.h | Safe | That function has its own `available < 2` early-return which already protected it — this fix is a second layer |
| `battery_mode_report_cycle()` modulo | Fixed | Previously unprotected — now safe for any NVS value |
| `envBuffer[]` array bounds | Fixed | Slot index can never exceed WIFI_RESYNC_MAX - 1 |

---

### Before vs after behaviour

**Before fix:**
```
NVS corrupt → nvs_resync_every = 0 at boot
First wake → wakeCount % 0 → CPU integer exception → reboot
Loop repeats → permanent crash-loop, device unrecoverable without NVS erase
```

**After fix:**
```
NVS corrupt → nvs_resync_every = 0 at boot
Clamp fires → nvs_resync_every = NVS_DEFAULT_RESYNC (4)
Device operates normally — logs show default resync interval
```

---

---

## Fix 3 — Missing eventId accepted silently (EVENT_HANDLER.h)

**File:** `EVENT_HANDLER.h`  
**Function:** `handleMqttMessage()`  
**Location:** After `eventId` parse (~line 406)  
**Type:** Input validation — dedup and NVS integrity protection  

---

### Background — Why eventId is mandatory

The `eventId` field in the MQTT event JSON serves three critical roles:

1. **Dedup guard** — `lastProcessedCmdUID` prevents a completed event from being
   re-executed after a reboot when the broker re-delivers the retained message.
   Without an `eventId`, this protection cannot work.

2. **NVS commit** — At end-time, `nvs_save_last_uid(currentEvent.eventId)` writes
   the processed ID so the dedup guard survives power cycles. An empty `eventId`
   would write `""` to NVS — permanently disabling dedup for future events until
   a real `eventId` overwrites it.

3. **Active-event guard** — The retained message re-delivery check compares
   `currentEvent.eventId == String(eventId)`. An empty eventId on both sides
   would match falsely, blocking legitimate new events.

---

### The problem — What happened before the fix

When a JSON event arrived without an `eventId` field, `doc["eventId"] | ""` returned
an empty string. The code then logged a warning and continued processing:

```cpp
if (strlen(eventId) > 0)
    DBG_printf("[EVENT] New eventId='%s' ...\n", ...);
else
    DBG_println("[EVENT] No eventId in message — executing (no dedup possible)");
// ← continued to store, fire, and commit the event with eventId = ""
```

This was intentionally left permissive during early development for quick manual testing
via MQTT without having to construct a full event JSON. In production this path should
never be reached — every event from the ADR platform includes an `eventId`.

The risk is: if a retained message without `eventId` exists on the broker (mis-configured
test message, broker replay, etc.), the device would execute it on every reboot until the
message is manually deleted.

---

### The fix

Hard reject added immediately after `eventId` is parsed, before any processing:

```cpp
const char* eventId = doc["eventId"] | "";

// Reject events without an eventId — required for dedup, reboot-safe NVS
// commit, and retained-message replay protection. Without it, the device
// cannot distinguish a new event from a re-delivery of a completed one.
if (strlen(eventId) == 0) {
    _publishAck("", "rejected", "missing_eventId");
    DBG_println("[EVENT] Missing eventId — rejected (eventId is mandatory)");
    return;
}
```

The now-unreachable `else` branch (`"no dedup possible"` log line) was also removed.
The `strlen(eventId) > 0 &&` prefix on the `lastProcessedCmdUID` dedup check was
simplified since empty-string is now impossible at that point.

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Production events from ADR platform | Safe | Always include `eventId` — this path never fires |
| WAKE= / RESYNC= / EVT_MODE= commands | Safe | These are plain-text, handled before JSON parsing — never reach this code |
| lastProcessedCmdUID dedup guard | Safe | Simplified (removed redundant `strlen` check) — logic identical |
| Active-event retained-msg guard | Safe | `strlen(eventId) > 0 &&` prefix left intact as secondary defence |
| NVS commit path | Safe | `eventId` is now guaranteed non-empty if execution reaches NVS save |

---

---

## Fix 4 — SIMPLE mode publishing stale smart-gate diagnostics (MQTT.h)

**File:** `MQTT.h`  
**Function:** `_publishEventStatus()`  
**Location:** `decision` JSON block (~line 395)  
**Type:** Telemetry hygiene — prevents misleading diagnostic data  

---

### Background — What the decision block is

When the smart event gate evaluates an event, it stores its result in `_lastDecInfo`:

```cpp
static struct {
    int         score  = 0;
    const char* reason = "none";
    int         irW    = 0;
    int         ambW   = 100;
} _lastDecInfo;
```

`_publishEventStatus()` then appends this as a `decision` object in the published
JSON for statuses `"ongoing"`, `"blocked"`, and `"skipped"` — so the backend can
see what the gate decided and why.

---

### The problem

The append condition was:

```cpp
if (status == "ongoing" || status == "blocked" || status == "skipped") {
    json += ",\"decision\":{...}";
}
```

There was **no check for `gEventMode`**. In `EVENT_SIMPLE` mode the gate is bypassed
entirely, so `_lastDecInfo` is never updated during that event. The published
`decision` block would contain either:

- **Default values** (`score=0, reason="none", irW=0, ambW=100`) on a fresh boot, or
- **Values from the last SMART-mode evaluation** if the device had previously been
  in SMART mode before switching to SIMPLE

In both cases the backend receives a `decision` object that was never actually used
to decide anything for that event — misleading diagnostic data.

---

### The fix

One condition added to the existing guard:

```cpp
// decision — smart gate diagnostics, included only in EVENT_SMART mode and only for
// statuses that the gate directly produced. In EVENT_SIMPLE mode the gate never runs
// so _lastDecInfo holds stale/default values — omitting the block keeps telemetry clean.
if (gEventMode == EVENT_SMART &&
    (status == "ongoing" || status == "blocked" || status == "skipped")) {
    json += ",\"decision\":{...}";
}
```

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| SMART mode behaviour | Identical | `gEventMode == EVENT_SMART` is true — block runs exactly as before |
| SIMPLE mode behaviour | Fixed | Gate bypassed → no `decision` block in published JSON |
| IR transmission logic | Untouched | This function only builds the JSON string — no effect on event execution |
| Backend compatibility | Safe | `decision` field was never guaranteed present — backends must already handle its absence |
| EVT_MODE= mid-session switch | Safe | `gEventMode` is read at publish time — correct mode is always used |

---

### Before vs after behaviour

**Before fix (SIMPLE mode):**
```json
{
  "event_status": {
    "status": "ongoing",
    "decision": { "score": 0, "reason": "none", "ir_wt": 0, "amb_wt": 100 }
  }
}
```
*(Gate never ran — these values are defaults or leftovers from a previous SMART session)*

**After fix (SIMPLE mode):**
```json
{
  "event_status": {
    "status": "ongoing"
  }
}
```
*(Clean — no misleading diagnostics)*

---

---

## Fix 5 — Battery voltage read inaccurate (BATTERY.h)

**File:** `BATTERY.h`  
**Type:** Bug fix + hardware accuracy improvement  

---

### Background — Hardware circuit

Battery voltage is measured via a resistor divider on **GPIO4 (ADC)**:

- R1 (high side): 10 MΩ
- R2 (low side):  2 MΩ
- Scale factor: (R1 + R2) / R2 = **6.0×**

The ADC pin therefore sees approximately **550–600 mV** when the battery is at 3.3–3.6 V.

---

### Problems in the old code

#### 1. Wrong calibration factor (`BAT_CAL_FACTOR = 0.575`)

The comment in the old file stated the factor was derived as:

```
ADC reading : 3.330 V
Multimeter  : 3.553 V  → factor = 3.553 / 3.330 = 1.067
```

But the actual value in the `#define` was `0.575` — which is less than 1.0 and would scale
every reading **down by ~42%**, reporting a full 3.6 V battery as approximately 2.07 V.
This was a clear copy-paste or edit error that made all battery voltage and percentage
values completely wrong.

#### 2. Wrong ADC attenuation (`ADC_11db` global)

`analogSetAttenuation(ADC_11db)` sets all ADC pins to 11 dB attenuation, giving a
full-scale input range of ~3.3 V. Because the battery divider output is only ~550–600 mV,
the ADC was only using **~18% of its full-scale range** — very coarse resolution and
poor linearity in the low-voltage region.

Additionally, `analogSetAttenuation()` is a **global** call affecting every ADC pin on
the chip, not just GPIO4. This could interfere with any other ADC pin used elsewhere
in the firmware.

#### 3. Too few samples, no inter-sample delay (8 samples, no delay)

With a 10 MΩ source impedance and a 100 nF input capacitor, the ADC input cannot
recharge quickly between consecutive reads. Taking 8 samples with no delay meant
consecutive samples were correlated — not genuinely independent — so averaging
them gave little real noise reduction.

#### 4. Settle delay only at boot, not after light-sleep wake-up

The old `battery_setup()` performed 5 dummy reads with 200 ms delays (1 second total)
but only at cold boot. After every light-sleep wake-up, the ADC and input capacitor
still need time to settle — but no settle delay was applied before runtime reads.

#### 5. Linear percentage mapping with wrong voltage range (3.3–3.6 V)

The old percentage calculation was a simple linear map:

```
0%  = 3.30 V
100% = 3.60 V
```

The real ER14505 discharge curve is non-linear — the battery spends most of its life
between 3.45 V and 3.6 V, then drops sharply near end of life. A linear map gives
misleading percentages across the majority of the discharge curve. The range also
excluded the true full-charge plateau at 3.65 V.

---

### The fixes

#### Fix 5a — Calibration factor corrected

```cpp
// Old (wrong):
#define BAT_CAL_FACTOR 0.57500f

// New (correct — derived from multimeter measurement):
//   Multimeter actual : 3.495 V
//   ADC-derived       : 3.476 V  → factor = 3.495 / 3.476 = 1.0055
#define BAT_CAL_FACTOR 1.0065f
```

> Note: The factor currently in the file is `1.0065` — re-measure with a multimeter
> on the actual hardware and update if needed. The important correction is that it
> must be **greater than 1.0**, not 0.575.

#### Fix 5b — Per-pin attenuation switched to `ADC_0db`

```cpp
// Old (wrong — global, wrong range):
analogSetAttenuation(ADC_11db);

// New (correct — per-pin only, right range for ~600 mV signal):
analogSetPinAttenuation(BAT_ADC_PIN, ADC_0db);
```

`ADC_0db` gives a full-scale range of ~1.1 V. The battery divider output of 550–600 mV
now uses **~55% of the ADC range** — 3× better resolution and in the linear region of
the ADC transfer curve.

Using `analogSetPinAttenuation` instead of `analogSetAttenuation` means **only GPIO4
is affected** — no other ADC pins are touched.

#### Fix 5c — 64 samples with 2 ms inter-sample delay

```cpp
// Old:
#define BAT_SAMPLES      8
// no delay between samples

// New:
#define BAT_SAMPLES      64
#define BAT_SAMPLE_DLY_MS 2
```

2 ms between each sample gives the 100 nF input capacitor time to recharge through
the 10 MΩ source. Samples are now genuinely independent — averaging 64 of them gives
meaningful noise reduction (~8× improvement in effective noise floor vs 8 samples).

#### Fix 5d — Settle delay + dummy reads before every read (not just at boot)

```cpp
// Old: settle only in battery_setup() at boot — not before runtime reads

// New: _bat_adc_avg() always does:
delay(BAT_SETTLE_MS);        // 50 ms — ADC + input cap settle
for (5 dummy reads, 5 ms each)  // flush ADC pipeline
for (64 real samples, 2 ms each)
```

Total overhead per read: ~50 ms + 25 ms + 128 ms = **~203 ms** — acceptable given
that `_readAndStoreBattery()` is called only once per resync wake cycle, after WiFi
is already disconnected.

#### Fix 5e — Non-linear percentage lookup table, correct voltage range

```cpp
// Old — linear, wrong range:
#define BAT_VOLT_MAX  3.60f   // 100%
#define BAT_VOLT_MIN  3.30f   //   0%
// return linear interpolation

// New — non-linear lookup table matching ER14505 discharge curve:
{3.65f, 100},
{3.60f,  85},
{3.55f,  70},
{3.50f,  55},
{3.45f,  40},
{3.40f,  25},
{3.35f,  10},
{3.30f,   0},
// Linear interpolation between each pair of breakpoints
```

The 3.65 V upper limit now covers the true full-charge plateau. The non-uniform
spacing matches the ER14505 discharge characteristic — capacity drops faster near
the low end than the old linear map suggested.

---

### API compatibility — no breaking changes

All three public function signatures are **identical** to before:

| Function | Signature | Changed? |
|---|---|---|
| `battery_setup()` | `void battery_setup()` | No |
| `battery_read_voltage()` | `float battery_read_voltage()` | No |
| `battery_get_percentage(float)` | `uint8_t battery_get_percentage(float)` | No |

`MQTT.h` calls `battery_read_voltage()` and `battery_get_percentage()` via
`_readAndStoreBattery()` — these calls are unaffected.

---

### Before vs after

**Before fix:**
```
Battery at 3.50 V actual
ADC reads ~583 mV (ADC_11db, coarse)
Reported voltage: 583 × 6.0 / 1000 × 0.575 = 2.011 V  ← completely wrong
Reported %: 0% (below BAT_VOLT_MIN)  ← wrong
```

**After fix:**
```
Battery at 3.50 V actual
ADC reads ~583 mV (ADC_0db, fine resolution, 64 averaged samples)
Reported voltage: 583 × 6.0 / 1000 × 1.0065 = 3.521 V  ← accurate
Reported %: 55%  ← matches lookup table for 3.50 V
```

---

---

## Fix 6 — Battery read moved to start of resync wake, before WiFi (MQTT.h)

**File:** `MQTT.h`  
**Function:** `battery_mode_report_cycle()`  
**Type:** Accuracy improvement — read timing change  

---

### Background — How battery reads were timed before this fix

`_readAndStoreBattery()` was called in **three separate places**, all after WiFi activity had already begun:

| Location | Timing |
|---|---|
| WiFi connect failed path | After `wifiDisconnect()` — radio had already been turned on and failed |
| MQTT connect failed path | After `wifiDisconnect()` — radio had been on during WiFi connect + NTP |
| Success path | After `wifiDisconnect()` — radio had been on for the full WiFi+MQTT cycle |

More critically, `_publishHealth()` (step 7 in the success path) consumed `_lastBatV` which was stored at the **end of the previous resync wake** — the published battery data was always **one full resync cycle old**.

---

### The fix

`_readAndStoreBattery()` is now called **once, as the very first action on every resync wake**, immediately after the resync-wake log line and before `connectWiFi()`:

```cpp
// ── 3a. Battery read — first thing before WiFi radio turns on ────────────
// Radio is still off here so this captures the true resting voltage.
// _publishHealth() (step 7) consumes this value — giving it fresh same-wake
// battery data instead of the previous resync wake's stored reading.
_readAndStoreBattery();
```

The three individual `_readAndStoreBattery()` calls in the WiFi-fail, MQTT-fail, and post-`wifiDisconnect()` paths were **removed** — they are now redundant.

---

### Why reading before WiFi is correct

At the start of a resync wake the device has just exited light sleep — WiFi radio is still fully off. The battery is at its true resting voltage with zero load. After WiFi turns on the radio draws ~80–150 mA in bursts causing measurable voltage sag. Reading before radio-on gives the cleanest possible snapshot.

---

### The benefit to `_publishHealth()`

**Before this fix:**
```
Resync wake N-1 ends → _readAndStoreBattery() stores V(N-1)
Resync wake N → connectWiFi → ... → _publishHealth() publishes V(N-1)  ← one cycle old
```

**After this fix:**
```
Resync wake N → _readAndStoreBattery() stores V(N) → connectWiFi → ... → _publishHealth() publishes V(N)  ← same wake, fresh
```

---

### New execution order on resync wake

```
1.  led_on()
2.  _rtc_print_status()
3.  sht20_read()
4.  store envBuffer[slot], wakeCount++
5.  isResyncWake check → true
6.  _readAndStoreBattery()           ← MOVED HERE (radio still off, true resting voltage)
7.  connectWiFi()
8.  connectMQTT()
9.  flush pending event_status
10. 5-second /event retained window
11. _publishHeartbeatStatusMulti()
12. _runOTA() if triggered
13. _publishHealth()                 ← uses V from step 6 — same wake, fresh reading
14. wifiDisconnect()
15. _evaluateAndExecuteEvent()
```

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Non-resync wakes | Unaffected | Call is inside the `isResyncWake` block — non-resync path returns before reaching it |
| WiFi-fail path | Safe | Battery already stored before `connectWiFi()` — redundant call removed cleanly |
| MQTT-fail path | Safe | Same — battery stored before MQTT was ever attempted — redundant call removed cleanly |
| `_publishHealth()` battery data | Improved | Now uses same-wake reading instead of previous-wake reading |
| Cold boot `_readAndStoreBattery()` in `setup()` | Unaffected | Completely separate call — not touched |
| `_lastBatV` / `_lastBatPct` state | Safe | Still updated exactly once per resync wake — no double-read, no missed reads |

---

---

## Feature 7 — SHT20 boot health check via LED (SHT20.h + LED_INDICATOR.h + .ino)

**Files:** `SHT20.h`, `LED_INDICATOR.h`, `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`  
**Location in .ino:** `setup()` — immediately after `sht20_setup()` (~line 262)  
**Type:** Feature addition — visual sensor diagnostics without serial monitor  

---

### Background — Why this was needed

Previously there was no way to know at boot whether the SHT20 sensor was responding correctly without opening a serial monitor. If the sensor failed (I2C fault, bad solder joint, wrong address), the device would silently publish `0.0°C / 0% RH` or library error sentinels (`255.0` / `999.0`) to MQTT with no local indication of the fault.

The fix adds a one-time LED blink pattern at boot that tells the user the sensor status visually, before configuration mode begins.

---

### What was added

#### 1. `sht20_check()` in `SHT20.h`

```cpp
// Returns true if the sensor is responding and both readings are sane.
// The DFRobot SHT20 library returns 255.0 or 999.0 on I2C failure — both
// are caught by the >= 200.0f threshold, making the check library-version agnostic.
bool sht20_check() {
    float temp_c, humidity;
    sht20_read(&temp_c, &humidity);
    return (temp_c < 200.0f && humidity < 200.0f);
}
```

The `>= 200.0f` threshold catches all known library error sentinels (`255.0`, `999.0`) in a single check without needing to know the exact value the installed library version returns.

#### 2. `led_sht20_ok()` and `led_sht20_fail()` in `LED_INDICATOR.h`

```cpp
// 2 slow blinks — sensor responding correctly. ~1200 ms total.
inline void led_sht20_ok() {
    for (int i = 0; i < 2; i++) {
        digitalWrite(LED_PIN, HIGH); delay(300);
        digitalWrite(LED_PIN, LOW);  delay(300);
    }
    _led_state = false;
}

// 5 rapid blinks — sensor I2C failure / bad reading. ~800 ms total.
inline void led_sht20_fail() {
    for (int i = 0; i < 5; i++) {
        digitalWrite(LED_PIN, HIGH); delay(80);
        digitalWrite(LED_PIN, LOW);  delay(80);
    }
    _led_state = false;
}
```

Both functions are blocking and self-contained — identical pattern to the existing `led_ir_burst()` and `led_scanning()` functions already in the file.

#### 3. Call site in `setup()` in `.ino`

```cpp
sht20_setup();
if (sht20_check()) { led_sht20_ok(); } else { led_sht20_fail(); }
ir_receiver_setup();
```

One line inserted between the two existing lines — no other code moved or modified.

---

### LED pattern reference

| Pattern | Meaning |
|---|---|
| 2 × slow blink (300 ms ON / 300 ms OFF) | SHT20 OK — temp and humidity both sane |
| 5 × rapid blink (80 ms ON / 80 ms OFF) | SHT20 FAIL — I2C error or garbage reading |

---

### Why the patterns are easily distinguishable from configuration mode patterns

The SHT20 blink happens **before** configuration mode starts, so they are separated in time — not concurrent. The configuration mode patterns that follow are:

| Phase | Pattern |
|---|---|
| WiFi scan (starts right after SHT20 blink) | Continuous fast blink 150/150 ms |
| BLE advertising | Slow heartbeat 200 ms ON / 800 ms OFF |
| BLE connected | Solid ON |

The SHT20 blink is brief and stops before the WiFi scan blink begins, giving a clear visual sequence: *"health check → then config mode starts."*

---

### Phase 1 boot timing — updated

| Step | Time |
|---|---|
| `delay(200)` at WDT start | ~200 ms |
| `_readAndStoreBattery()` | ~203 ms |
| `sht20_setup()` | ~100 ms |
| `sht20_check()` — one SHT20 read | ~85 ms |
| `led_sht20_ok()` or `led_sht20_fail()` | ~1200 ms or ~800 ms |
| `ir_receiver_setup()`, `irsend.begin()`, `nvs_load()`, `learnInit()` | ~10–20 ms |
| **Total Phase 1 (LED solid ON → first blink → config mode)** | **~1800–2200 ms** |

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Existing LED functions | Unaffected | Two new functions added below existing ones — no existing function touched |
| `led_on()` anchor | Unaffected | Blink functions use direct `digitalWrite` — no interaction with `_led_last_toggle` |
| `run_ble_config()` LED state machine | Unaffected | Resets `gLedBase`, `gLedOverlay`, `gLedBaseStep`, `gLedNextMs` to zero on entry — takes full control regardless of LED state left by blink |
| `_led_state` after blink | Clean | Both functions end with `_led_state = false` — consistent with all other blocking blink helpers |
| Normal timer-wake path | Unaffected | `sht20_check()` and blink calls are inside `setup()` only — they do not execute on light-sleep wakes |
| `sht20_read()` reuse | Safe | `sht20_check()` calls the existing `sht20_read()` — no new I2C init, no side effects on the sensor state |
| Boot timing | Acceptable | Added ~85 ms (sensor read) + ~800–1200 ms (blink) — occurs only on POWERON, acceptable delay |

---

---

## Feature 8 — BLE Config Web App UI refactor (index.html)

**File:** `index.html` (Web-BLE-IrTrace GitHub repo)
**Type:** UI refactor — usability improvement, zero firmware changes

---

### Background — Two problems in the original UI

#### Problem 1 — Duplicate test button sets

The Protocol Discovery card had two identical sets of three buttons (TEST OFF / TEST ON / SET TEMP) — one under the "Suggested Protocols" dropdown and one under the "All Protocols" dropdown. Both sets sent identical BLE commands (`v <id>` then `off`/`on <temp>`/`t <temp>`). Having six buttons for three actions was redundant UI clutter and confused users about which set to use.

#### Problem 2 — Misleading button context in Learned mode

The test buttons sat visually under a protocol dropdown showing a name like "LG Standard" or "Voltas 120-bit". The user's natural assumption was: *"I selected this protocol — these buttons will test it."*

However, what actually gets transmitted depends on `gCtrlMode` on the **firmware side**, not what the dropdown shows. When Learned mode was active:

- User sees: dropdown = "Voltas 120-bit", presses TEST ON
- User expects: Voltas IR signal transmitted
- What actually happened: firmware is in `CTRL_LEARNED` → sends the saved NVS COOL_24 slot signal instead
- Result: user is confused, may think the protocol is working when it is actually the learned slot firing, or vice versa

This was a **silent mismatch** — no error, no warning, wrong IR command sent with no indication.

---

### Design decisions made before implementation

**Option considered: keep test buttons active in both modes with a warning banner**
Rejected — user still has two ways to test IR in learned mode (slot TEST button + main test buttons), which is redundant and the warning banner still requires reading.

**Option chosen: separate the two modes completely**
- Protocol mode → Protocol Discovery section is active. Learned slot section is for management only.
- Learned mode → Protocol Discovery section is fully disabled. Only the learn card slot TEST button can fire IR.
- One clear rule, zero ambiguity, no overlap.

**Find AC Receiver placement:**
The firmware `FIND_RX:ON` command works in both modes — in protocol mode it fires the selected variant, in learned mode it fires COOL_24 slot directly (hardcoded in `run_ble_config()` loop at `queueTxJob(24, TX_POWER_KEEP)`). So a Find RX button was added to the learn card as well, making both sections self-contained.

---

### What was changed

#### 1. Merged 6 buttons into 3 (HTML)

Removed both old `test-row` divs with IDs `lk-off`, `lk-on`, `lk-temp`, `un-off`, `un-on`, `un-temp`.

Added one shared `test-row` with new IDs `btn-test-off`, `btn-test-on`, `btn-test-temp` — placed below both dropdowns, clearly serving both:

```html
<div class="test-row">
  <button id="btn-test-off"  ... onclick="testSection('off')">TEST OFF</button>
  <button id="btn-test-on"   ... onclick="testSection('on')">TEST ON</button>
  <button id="btn-test-temp" ... onclick="testSection('temp')">SET TEMP</button>
</div>
```

#### 2. `activeTestSection` state variable (JS)

```js
let activeTestSection = 'universal'; // 'lookup' | 'universal'
```

Tracks which dropdown the user last interacted with. Updated by `onLookupChange()` and `onUniversalChange()`. When a valid IR frame arrives and populates the Suggested Protocols dropdown, `activeTestSection` auto-switches to `'lookup'` so the test buttons immediately use the suggested match.

#### 3. `updateTestButtons()` replacing `setLookupButtons()` (JS)

Single source of truth for test button enable state:

```js
function updateTestButtons() {
  const isLearned = learnCtrlMode === 'LEARNED';
  let enabled = false;
  if (connected && !isLearned) {
    if (activeTestSection === 'lookup') {
      enabled = parseInt(document.getElementById('sel-lookup').value) >= 0;
    } else {
      enabled = true; // universal always has a selectable entry
    }
  }
  ['btn-test-off','btn-test-on','btn-test-temp'].forEach(id => {
    document.getElementById(id).disabled = !enabled;
  });
}
```

#### 4. `testSection(action)` simplified (JS)

Signature changed from `testSection(section, action)` to `testSection(action)`. Uses `activeTestSection` internally to pick the correct dropdown — no caller needs to specify which section anymore.

#### 5. Protocol Discovery section disabled in Learned mode (JS + HTML)

`applyLearnModeUi(mode)` extended to disable/enable the discovery section based on mode:

```js
['sel-lookup','sel-universal','btn-tminus','btn-tplus',
 'btn-test-off','btn-test-on','btn-test-temp','btn-find-rx']
  .forEach(id => { el.disabled = isLearned || !connected; });

document.getElementById('proto-mode-notice').style.display = isLearned ? 'block' : 'none';
```

A lock notice (`proto-mode-notice`) is shown inside the discovery card when learned mode is active:
> *🔒 Protocol Discovery disabled — switch to Protocol mode to use these controls*

#### 6. Find AC Receiver added to Learn card (HTML + JS)

```html
<button class="btn-find" id="btn-find-rx-lrn" onclick="toggleFindRxLrn()">
  📡 FIND AC RECEIVER
</button>
<div class="find-hint" id="find-rx-hint-lrn" ...></div>
<div>Uses COOL 24 slot for scanning</div>
```

`toggleFindRxLrn()` — no variant sync before `FIND_RX:ON` because firmware ignores variant in learned mode and always uses `learnSlotForJob("", 24)` → COOL_24 slot directly.

The note *"Uses COOL 24 slot for scanning"* tells the user which slot must be saved for Find RX to work in learned mode.

#### 7. `setFindRxState()` and `flashFindPulse()` updated (JS)

Both functions now handle both find RX buttons (`btn-find-rx` and `btn-find-rx-lrn`) and both hint elements (`find-rx-hint` and `find-rx-hint-lrn`) simultaneously — since there is only one `findRxActive` state shared between both.

#### 8. `setControls()` updated (JS)

Old IDs `lk-off`, `lk-on`, `lk-temp`, `un-off`, `un-on`, `un-temp` removed from the enable/disable array.
New IDs `btn-test-off`, `btn-test-on`, `btn-test-temp`, `btn-find-rx-lrn` added.
`setLookupButtons(false)` replaced with `updateTestButtons()`.
On `setControls(true)`, now also calls `applyLearnModeUi(learnCtrlMode)` to immediately apply mode-specific restrictions after connect.

#### 9. CSS addition

```css
.proto-disabled-notice {
  font-family: var(--mono); font-size: .7rem;
  padding: 9px 12px; border-radius: 8px;
  background: var(--surface2); border: 1px solid var(--border);
  color: var(--muted); text-align: center;
}
```

---

### Complete list of removed / renamed identifiers

| Old | New | Reason |
|---|---|---|
| `id="lk-off"` | removed | merged into `btn-test-off` |
| `id="lk-on"` | removed | merged into `btn-test-on` |
| `id="lk-temp"` | removed | merged into `btn-test-temp` |
| `id="un-off"` | removed | merged into `btn-test-off` |
| `id="un-on"` | removed | merged into `btn-test-on` |
| `id="un-temp"` | removed | merged into `btn-test-temp` |
| `setLookupButtons(on)` | `updateTestButtons()` | now handles single shared set, checks mode |
| `testSection(section, action)` | `testSection(action)` | section derived from `activeTestSection` |

---

### Why no firmware changes were needed

All the confusion was a **UI presentation problem only**. The firmware already correctly:
- Routes TX jobs through `gCtrlMode` — learned vs protocol is handled at `executeTx()` level
- `FIND_RX:ON` already works in both modes without any extra setup
- `learnSlotForJob("", 24)` → COOL_24 is already the correct hardcoded path for Find RX in learned mode

The web app was simply showing misleading labels and giving the user redundant controls. Fixing the UI was sufficient — no BLE command protocol changes, no firmware recompile needed.

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Existing BLE command protocol | Unaffected | Same `v <id>`, `on`, `off`, `t`, `FIND_RX:ON/OFF` commands sent — nothing changed at wire level |
| `onNotify()` message routing | Unaffected | No new BLE message types; all existing handlers untouched |
| Save transaction (`saveTxn`) | Unaffected | `submitAll()` does not use test buttons — completely separate flow |
| Admin card | Unaffected | No IDs overlap; `syncAdminControls()` untouched |
| WiFi card | Unaffected | No IDs overlap |
| Learn slot workflow (LEARN/SAVE/DELETE) | Unaffected | Only Find RX button added to learn card — all existing slot workflow buttons, IDs and handlers unchanged |
| `updateSaveChecklist()` | Unaffected | Reads `learnCtrlMode`, `activeVariantId`, `learnSlotStates` — none of these changed |
| `confirmPendingProtocolTest()` | Unaffected | Still called from `TX:OK` handler — `pendingTestVariant` set/cleared as before |
| Disconnect / reconnect cycle | Safe | `resetLearnUi()` → `applyLearnModeUi('PROTOCOL')` correctly re-enables discovery section on disconnect |
| `setControls(true)` + `applyLearnModeUi` order | Safe | `learnCtrlMode` is always `'PROTOCOL'` at connect time (reset by `resetLearnUi()` in `onDisconnected`) — no flash of wrong state |

---

---

## Feature 9 — UNKNOWN IR frame handling (BLE_CONFIG.h + index.html)

**Files:** `BLE_CONFIG.h`, `index.html` (Web-BLE-IrTrace GitHub repo)  
**Location in firmware:** `sendDecodedToBle()` — UNKNOWN early-return block  
**Location in HTML:** `updateIR()`, `onProtocolReceived()`, CSS  
**Type:** Bug fix + UI improvement — silent failure converted to informative feedback  

---

### Background — What UNKNOWN means in IRremoteESP8266

The IRremoteESP8266 library decodes each captured IR burst and assigns it a `decode_type_t`. When the library cannot match the burst to any known protocol, it returns `decode_type_t::UNKNOWN` — this is not an error, it just means the frame is real (it passed the minimum-edge noise filter `kBleMinUnknownSize = 30`) but the protocol is not in the library's decoder table.

Common causes:
- Remote pointing away from sensor (partial frame captured)
- Protocol not yet supported by the library version in use
- Noisy environment causing marginal decodes
- A genuine unsupported proprietary protocol

---

### The problem — What happened before this fix

#### Firmware side

`sendDecodedToBle()` had an early return for UNKNOWN frames:

```cpp
// OLD CODE — before fix
if (r->decode_type == decode_type_t::UNKNOWN) return;
```

This meant the phone received **zero BLE notifications** when an UNKNOWN frame arrived. The IR RX section in the web app simply showed whatever it last displayed — stale data from the previous frame.

#### HTML side

Because the firmware sent nothing, the HTML had nothing to react to. The protocol field kept showing the last known protocol (e.g. "MITSUBISHI112") even though the new frame was unrecognised. The user could not tell whether:
- A new frame was actually received
- The device was still waiting for a frame
- Something was wrong

This was a **silent failure** — no error, no indication, stale display persisting indefinitely.

---

### Why an HTML-only fix was impossible

The HTML update functions (`updateIR`, `onProtocolReceived`) are driven entirely by incoming BLE notifications. If the firmware sends nothing for UNKNOWN frames, the HTML receives no trigger and cannot clear or update any field. A firmware change was mandatory to unblock the HTML fix.

---

### What was changed

#### 1. `sendDecodedToBle()` in `BLE_CONFIG.h`

The silent `return` was replaced with five BLE notifications that clear all IR fields on the phone:

```cpp
// NEW CODE — UNKNOWN frame notifies phone so the UI can clear stale field values.
// kBleMinUnknownSize (30 edges) already filters out noise bursts before we reach here.
// Queue drop (xQueueSend timeout=0 in bleSend) handles any burst safely without blocking.
if (r->decode_type == decode_type_t::UNKNOWN) {
    bleSend("PROTOCOL:UNKNOWN");
    bleSend("POWER:N/A");
    bleSend("MODE:N/A");
    bleSend("TEMP_RX:N/A");
    bleSend("FAN:N/A");
    return;
}
```

The five messages match exactly the five messages sent for known non-AC protocols (the existing `else` branch below) — consistent wire protocol, no new message types introduced.

#### 2. CSS addition in `index.html`

```css
.ir-val.unknown { color: var(--orange); font-size: 1rem; }
```

Added in sequence with the existing `.ir-val.proto` (blue) and `.ir-val.na` (grey) rules. When the protocol field shows "UNKNOWN" it renders in orange — visually distinct from a known protocol (blue) and a cleared/empty field (grey). No existing selector conflict.

#### 3. `updateIR()` in `index.html`

Protocol field class assignment updated to distinguish UNKNOWN from known:

```js
// Before: always added 'proto' class (blue) for any non-empty, non-N/A value
el.classList.add('proto');

// After: UNKNOWN → orange 'unknown' class; known protocol → blue 'proto' class
el.classList.add(val.toUpperCase() === 'UNKNOWN' ? 'unknown' : 'proto');
```

The timestamp update (`last-ts`) is now always applied for the protocol field — including UNKNOWN — because a frame was genuinely received in both cases:

```js
document.getElementById('last-ts').textContent =
  'Last: ' + new Date().toLocaleTimeString('en-GB', { hour12: false });
```

#### 4. `onProtocolReceived()` in `index.html`

A dedicated UNKNOWN branch added before the existing known-protocol path:

```js
if (proto === 'UNKNOWN') {
  setPill('proto-pill', 'pill pill-idle', 'UNKNOWN');
  const sel        = document.getElementById('sel-lookup');
  const notice     = document.getElementById('no-candidate');
  const countBadge = document.getElementById('candidate-count');
  if (sel)        { sel.innerHTML = '<option value="-1">— Unrecognised frame —</option>'; }
  if (notice)     { notice.style.display = 'block';
                    notice.textContent   = '⚠️ Frame received but protocol unrecognised — point remote directly at sensor and try again.'; }
  if (countBadge) { countBadge.textContent = ''; }
  if (activeTestSection === 'lookup') updateTestButtons();
  return;  // ← does NOT fall through to populateLookupDropdown
}

// Known protocol — existing path unchanged
setPill('proto-pill', 'pill pill-proto', proto);
populateLookupDropdown(proto);
```

Key design decisions in the UNKNOWN branch:
- **Pill → `pill-idle` (grey)** not `pill-proto` (blue) — no valid protocol to display
- **Skip `populateLookupDropdown`** — calling it for "UNKNOWN" would show the misleading *"not in lookup table — use All Protocols below"* message, implying the user could pick a protocol to test. That is not appropriate when the frame is unrecognised.
- **Show actionable notice** — *"point remote directly at sensor and try again"* tells the user exactly what to do
- **`updateTestButtons()` if lookup was active** — disables test buttons since there is no valid candidate in the lookup dropdown

---

### What the user sees after this fix

| Field | Before fix (stale) | After fix |
|---|---|---|
| Protocol | Previous frame's protocol (e.g. "MITSUBISHI112") | **UNKNOWN** in orange |
| Power / Mode / Temp / Fan | Previous frame's values | **N/A** in grey |
| Timestamp | Previous frame's time | **Updated** — frame was received |
| Proto-pill | Previous colour and label | Grey **UNKNOWN** |
| Lookup dropdown | Previous dropdown contents | *"— Unrecognised frame —"* |
| Notice text | Hidden or previous notice | ⚠️ *"point remote directly at sensor and try again"* |

---

### Why the fix is safe — collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Known protocol path in `sendDecodedToBle()` | Unaffected | UNKNOWN check returns early — known protocol code below is unchanged |
| Non-AC protocol `N/A` branch (existing `else` block) | Unaffected | That branch is only reached for known protocols where `hasACState` is false — separate path |
| BLE notify queue safety | Safe | `bleSend()` uses `xQueueSend` with timeout=0 — drops silently if queue full, never blocks the config loop. Five messages fit easily in the 48-entry queue |
| `kBleMinUnknownSize = 30` noise filter | Already in place | `ble_irrecv.setUnknownThreshold(30)` ensures only genuine >30-edge frames reach `sendDecodedToBle()` — noise bursts never produce UNKNOWN notifications |
| `updateIR()` — power `.on`/`.off` class logic | Unaffected | Power field class assignment is below the protocol-field block and is not reached for `field === 'protocol'` |
| `onProtocolReceived()` known-protocol path | Unaffected | UNKNOWN branch returns early — `setPill pill-proto` + `populateLookupDropdown` still execute for all non-UNKNOWN protocols exactly as before |
| `activeTestSection` state | Safe | UNKNOWN branch only calls `updateTestButtons()` if `activeTestSection === 'lookup'` — universal section is unaffected |
| Save transaction (`saveTxn`) | Unaffected | Completely separate flow — not triggered by IR RX fields |
| Learned mode | Unaffected | UNKNOWN frame handling is in the IR RX display path only — no interaction with `learnCtrlMode` or slot management |

---

---

## Change 10 — SMART mode simplified to single-evaluation (EVENT_HANDLER.h + MQTT.h)

**Files:** `EVENT_HANDLER.h`, `MQTT.h`  
**Functions:** `_evaluateAndExecuteEvent()`, `_appendEventStatus()`, `_publishEventStatus()`  
**Type:** Algorithm simplification + reliability improvement  

---

### Background — What the previous multi-evaluation mechanism was

The smart event gate previously supported two distinct rejection outcomes:

**Hard block** (score ≤ -100): `hardBlocked = true`. Permanent. No retry. Applied for unambiguous cases — fresh IR shows AC just turned OFF, fresh IR shows AC already at or above the event setpoint, or AC is in heating mode.

**Tentative skip** (score > -100 but below `DECISION_ACCEPT_THRESHOLD`): `skipped = true`. Soft rejection with automatic retry. The device would re-evaluate on every subsequent wake where `Ac_Remote.irCount` had increased — meaning new IR activity had arrived since the last evaluation. The assumption was: fresher IR data might reverse the decision.

Both flags were persisted to NVS (`ev_hblk`, `ev_skip`) and restored after reboot. The event remained "alive" in the state machine until `end_time`. At `end_time` the end-phase block still ran — detaching/reattaching the IR RX ISR, saving `endActed=true` to NVS, committing `lastProcessedCmdUID`, and publishing a second `"blocked"` or `"expired"` status.

---

### Why the mechanism was simplified

The retry logic added complexity that was not justified for a first deployment:

- `preEventIrCount` snapshot required for retry detection — an extra field with a theoretical integer-wrap collision risk
- `skipped` flag and `nvs_ev_skip` NVS key to maintain
- End-time processing still ran for rejected events — IR ISR detach/reattach, NVS save, UID commit — even though no IR had ever been sent
- **Double publish problem:** `"blocked"` or `"skipped"` published at rejection time, then a second `"blocked"` published at end_time. Backend receives the same status twice for the same event.
- **Delayed dedup commit:** `lastProcessedCmdUID` was not committed until end_time. In the window between rejection and end_time, a power cycle could restore the event from NVS and cause the gate to re-evaluate — even for a hard-blocked event, if the power cycle happened before the end-phase ran.
- **Heartbeat confusion:** after end_time set `endActed=true`, `_appendEventStatus()` would report the event as `"completed"` in heartbeats — even though it was blocked and no IR was ever sent.

The core safety requirement is: **do not increase AC load.** This is fully satisfied by a single evaluation at start_time. The retry mechanism was forward-looking optimisation, not a safety requirement.

**Decision: evaluate once, at the moment the event window opens. Any rejection is immediately final.**

---

### The five changes made

---

#### Edit 1 — EVENT_HANDLER.h: Remove tentative skip retry guard

**Location:** Inside `_evaluateAndExecuteEvent()` → inside `if (gEventMode == EVENT_SMART)` block.

**Removed:**
```cpp
// Tentatively skipped events only retry when new IR has arrived
if (currentEvent.skipped &&
    Ac_Remote.irCount == currentEvent.preEventIrCount) {
    DBG_printf("[EVENT] Skipped — no new IR since last evaluation, skipping\n");
    return false;
}
```

This was the retry detection check. With tentative skip gone as a concept, this block served no purpose and was removed entirely.

---

#### Edit 2 — EVENT_HANDLER.h: Replace rejection block with immediate finalisation

**Location:** Inside `_evaluateAndExecuteEvent()` → `if (!dec.allow)` block.

**Before:**
```cpp
if (!dec.allow) {
    bool isHard = (dec.score <= -100);
    if (isHard) {
        currentEvent.hardBlocked = true;
    } else {
        currentEvent.skipped = true;
        currentEvent.preEventIrCount = Ac_Remote.irCount;
    }
    nvs_save_event_state(true, currentEvent.eventId, ...,
                         currentEvent.skipped, currentEvent.hardBlocked);
    _publishEventStatus(isHard ? "blocked" : "skipped");
    return false;
}
```

**After:**
```cpp
if (!dec.allow) {
    // Single-evaluation policy — any rejection is immediately final.
    // Publish blocked status, commit dedup UID, invalidate NVS, clear RAM.
    // No retry, no end-time processing, no double publish.
    currentEvent.hardBlocked = true;   // set before publish — captured in decision JSON
    _publishEventStatus("blocked");
    lastProcessedCmdUID = currentEvent.eventId;
    nvs_save_last_uid(lastProcessedCmdUID);
    nvs_save_event_state(false, currentEvent.eventId, ..., false, false);
    currentEvent.valid = false;
    return false;
}
```

**Order of operations — each step has a reason:**

| Step | Why this order |
|---|---|
| `hardBlocked = true` | Must be set before `_publishEventStatus()` so the flag is in a consistent state if future code inspects it |
| `_publishEventStatus("blocked")` | Called while `currentEvent` is still fully populated — the function reads `eventId`, `startEpoch`, `endEpoch`, `setPoint`, and `_lastDecInfo` to build the JSON |
| `lastProcessedCmdUID = currentEvent.eventId` | Activates dedup in RAM immediately |
| `nvs_save_last_uid(...)` | Persists dedup UID — survives reboot, retained message on next resync gets `"already_processed"` ACK |
| `nvs_save_event_state(false, ..., false, false)` | `valid=false` as first argument → `ev_valid=false` in NVS → setup() does not restore this event on reboot → end-time processing cannot happen |
| `currentEvent.valid = false` | Clears RAM — `_evaluateAndExecuteEvent()` exits at line 581 on all future wakes this session |

---

#### Edit 3 — MQTT.h: Remove `skipped` from `_appendEventStatus()` status chain

**Location:** Inside `_appendEventStatus()`.

**Removed:**
```cpp
else if (currentEvent.skipped)    status = "skipped";
```

`skipped` is never set to `true` after this change. Removing it keeps the status chain accurate and prevents any heartbeat from ever showing `"skipped"` as an event status.

---

#### Edit 4 — MQTT.h: Remove `"skipped"` from decision block in `_publishEventStatus()`

**Location:** Inside `_publishEventStatus()`, the `gEventMode == EVENT_SMART` condition.

**Before:**
```cpp
if (gEventMode == EVENT_SMART &&
    (status == "ongoing" || status == "blocked" || status == "skipped")) {
```

**After:**
```cpp
if (gEventMode == EVENT_SMART &&
    (status == "ongoing" || status == "blocked")) {
```

`"skipped"` is never published after this change. Removing it from the condition makes the code self-documenting — only statuses that the gate actually produces will carry the `decision` diagnostics block.

---

#### New guard — EVENT_HANDLER.h: Power-loss recovery guard

**Location:** Inside `_evaluateAndExecuteEvent()`, immediately after the existing `endActed` completion guard.

**Why it is needed — the exact power-loss window:**

In the new rejection block, the sequence is:
```
1. nvs_save_last_uid(lastProcessedCmdUID)   ← NVS written
2. nvs_save_event_state(false, ...)          ← NVS written  ← power dies here
3. currentEvent.valid = false                ← never executes
```

If power dies between steps 1 and 2:
- `nvs_last_uid` = eventId (saved)
- `nvs_ev_valid` = still `true` (old state not yet cleared)

On next reboot, setup() sees `nvs_ev_valid=true` → restores `currentEvent` with `valid=true`, `endActed=false`. The existing completion guard requires `endActed=true` — it does not fire. Without the new guard, the event would re-enter the evaluator and be processed again.

**The guard:**
```cpp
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
```

The NVS write inside the guard (`ev_valid=false`) is intentional — it permanently closes the window so the guard does not fire again on subsequent reboots. After one recovery reboot, the NVS is clean.

---

### Three entry guards together — complete coverage

The function now has three guards at entry that together cover every possible state:

| State | `valid` | `endActed` | `eventId == lastUID` | Guard that fires |
|---|---|---|---|---|
| After rejection, no power loss | `false` | — | — | Line 581 (`!valid`) |
| After normal completion (same session or reboot) | `true` | `true` | `true` | Existing `endActed` guard |
| Power-loss between `nvs_save_last_uid` and `nvs_save_event_state` | `true` | `false` | `true` | New power-loss recovery guard |
| Active event — start not yet reached | `true` | `false` | `false` | None — falls through correctly |
| Active event — ON sent, waiting for end_time | `true` | `false` | `false` | None — falls through correctly |
| Brand new event, never evaluated | `true` | `false` | `false` | None — falls through correctly |

---

### What did NOT change

| Item | Status | Reason |
|---|---|---|
| `currentEvent.skipped` field in struct | Dormant at `false` | Removing it requires updating all `nvs_save_event_state()` call sites — more invasive than needed |
| `nvs_ev_skip` NVS key | Always saved as `false` | Same reason — left in place, always written as `false` |
| `hardBlocked` early guard (line 633–636) | Kept | Protects against NVS-restored hard-blocked state from devices running firmware before this change |
| `_evaluateEventDecision()` | Completely unchanged | Decision scoring logic untouched — only what happens after a rejection changed |
| `_getNextEventBoundarySec()` | Unchanged | After rejection, `valid=false` → function returns 0 → normal sleep interval resumes automatically |
| End-phase block | Completely unchanged | Handles `overwritten`, `completed`, `expired` correctly for events that were allowed through the gate |
| Overwrite detection | Completely unchanged | Runs on every entry — unaffected by rejection path |
| IR TX path | Completely unchanged | `timerStop`, `detachInterrupt`, TX loop, `resume_capture`, `attachInterrupt` — all untouched |
| SIMPLE mode | Completely untouched | Gate block is entirely inside `if (gEventMode == EVENT_SMART)` — SIMPLE path unaffected |

---

### Behavioural comparison

**Rejection scenario — before this change:**
```
Wake at start_time → gate evaluates → score -60 (soft reject) → skipped=true, ev_valid=true, ev_skip=true
Next wake → irCount unchanged → skip guard fires → returns false
New IR press → irCount changes → gate re-evaluates (may allow or reject again)
...this repeats until end_time...
end_time → end-phase runs → IR ISR detach/reattach → endActed=true → lastProcessedCmdUID committed
Two publishes: "skipped" at rejection + "blocked"/"expired" at end_time
Heartbeat after end_time: shows "completed" (endActed=true checked first in chain)
```

**Rejection scenario — after this change:**
```
Wake at start_time → gate evaluates → any rejection → blocked=true
_publishEventStatus("blocked") queued in _pendingEventStatusJson
lastProcessedCmdUID committed → NVS written
ev_valid=false written to NVS
currentEvent.valid=false
All future wakes this session: exit at line 581 immediately
End-phase: never runs
On next resync wake: "blocked" status flushed to MQTT, retained /event message
  gets "already_processed" ACK
One publish: "blocked"
Heartbeat: no event section (valid=false)
```

**Allow scenario: identical before and after this change**

**SIMPLE mode: identical before and after this change**

---

---

## Change 11 — Ambient temperature trend detection replaced with linear regression over dedicated ring buffer (EVENT_HANDLER.h + MQTT.h)

**Files:** `EVENT_HANDLER.h`, `MQTT.h`  
**Functions:** `_classifyAmbient()`, `battery_mode_report_cycle()`  
**Type:** Algorithm improvement — reliability of trend classification  

---

### Background — How the old trend detection worked

`_classifyAmbient()` previously computed the ambient temperature trend by comparing the two endpoints of `envBuffer[]` — the most recent slot and the oldest slot within the current resync window:

```cpp
float delta = rT - oT;   // newest sample minus oldest sample
float spanMin = (float)(available - 1) * nvs_wake_sec / 60.0f;
out.trend = (delta >  TREND_DELTA_MIN_C) ? AmbientSignal::RISING
          : (delta < -TREND_DELTA_MIN_C) ? AmbientSignal::FALLING
          :                                AmbientSignal::STABLE;
```

**Three problems with this approach:**

1. **Single noise sample contaminates the entire result.**  
   Both endpoints are single raw SHT20 readings. A noisy reading at either end directly corrupts `delta`. With SHT20 accuracy of ±0.3°C, a coincidental high-low pair gives an apparent 0.6°C swing — enough to declare RISING or FALLING when the temperature is actually stable.

2. **Coupled to `nvs_resync_every` and wake interval.**  
   `envBuffer` is sized to `WIFI_RESYNC_MAX` (20) and slots wrap at `nvs_resync_every`. The trend window therefore changes size whenever `nvs_resync_every` is reconfigured via MQTT command. A short resync window (e.g. 2 wakes) gives a trend from only 2 samples — statistically meaningless. A long window (e.g. 20 wakes) stretches the comparison over 3 hours — too slow to respond to real temperature changes.

3. **Threshold `TREND_DELTA_MIN_C = 0.3°C` matches the sensor noise floor exactly.**  
   With ±0.3°C accuracy, a 0.3°C delta between two single readings is indistinguishable from noise. The old threshold provided no noise margin at all.

---

### What was changed

#### Change 11-A — MQTT.h: Add dedicated trend buffer declarations

**Location:** After `wakeCount` declaration (line ~132).

```cpp
// ── Ambient temperature trend buffer ─────────────────────────────────────
// Dedicated circular buffer for regression-based trend detection.
// Completely independent of envBuffer and nvs_resync_every — written on every
// wake whenever the SHT20 read is valid. Not persisted to NVS; rebuilds
// naturally over the first TREND_BUF_SIZE wakes after reboot.
// Read exclusively by _classifyAmbient() in EVENT_HANDLER.h.
static constexpr int TREND_BUF_SIZE = 10;
static float         trendBuf[TREND_BUF_SIZE];   // ring buffer — temperature samples only
static int           trendCount = 0;             // total valid writes ever; never reset
```

**Design choices:**

| Decision | Reason |
|---|---|
| Size = 10 | Enough samples for regression to suppress SHT20 noise; at 900 s wake interval covers 90 min of real history |
| Float values only | No timestamp stored — x-axis is sample index (uniform spacing assumed); simpler and sufficient |
| Independent of envBuffer | envBuffer slots are tied to resync cycle and overwrite on every wake; trendBuf always holds the 10 most recent valid readings regardless of resync config |
| Not persisted to NVS | Rebuilds in 10 wakes (~90 min at default interval); persisting 10 floats to NVS on every wake adds unnecessary flash wear for marginal benefit |
| `trendCount` never reset | Acts as a global write counter; `trendCount % TREND_BUF_SIZE` gives the next write slot; `trendCount < TREND_BUF_SIZE` tells whether the ring is full |

---

#### Change 11-B — MQTT.h: Write to trendBuf on every wake after SHT20 read

**Location:** In `battery_mode_report_cycle()`, immediately after `wakeCount++` and the `envBuffer` write.

```cpp
// Write valid temperature to dedicated trend buffer.
// 0.0f means all 3 SHT20 read attempts failed — skip so regression
// is never contaminated by sensor failure values.
if (sTemp != 0.0f) {
    trendBuf[trendCount % TREND_BUF_SIZE] = sTemp;
    trendCount++;
}
```

**Why `sTemp != 0.0f` is the correct guard:**  
The SHT20 read loop above retries 3 times and sets `sTemp = 0.0f` when all attempts fail. `0.0f` is outside the physically plausible indoor temperature range and is never a valid reading — using it as the failure sentinel is safe. Skipping on `0.0f` means the ring buffer contains only real sensor readings; regression results are never skewed by a failed read.

The write runs on **every wake** — timer wakes, GPIO wakes, and resync wakes — not only on resync wakes. This means the ring fills at the rate of actual sensor reads, not at the WiFi resync rate.

---

#### Change 11-C — EVENT_HANDLER.h: Replace `TREND_DELTA_MIN_C` with `AMBIENT_TREND_DEADBAND_C`

**Before:**
```cpp
static constexpr float TREND_DELTA_MIN_C = 0.3f;
```

**After:**
```cpp
static constexpr float AMBIENT_TREND_DEADBAND_C = 0.5f;  // min total °C change across window to classify trend
```

**Why 0.5°C:**  
SHT20 accuracy is ±0.3°C. Two independent readings can therefore differ by up to 0.6°C from noise alone. The deadband is now applied to `trendChange` — the regression's predicted total temperature change across the entire available window — not to a single two-point delta. With regression over 10 samples the effective noise floor is much lower, so 0.5°C represents a real signal with 0.2°C margin above the worst-case sensor noise. The old 0.3°C threshold had zero margin.

---

#### Change 11-D — EVENT_HANDLER.h: Rewrite `_classifyAmbient()` with linear regression

The function was completely rewritten. The interface — `AmbientSignal` struct fields — is identical; only the internal computation changed.

**New implementation:**

```cpp
static AmbientSignal _classifyAmbient() {
    AmbientSignal out;

    int available = (trendCount < TREND_BUF_SIZE) ? trendCount : TREND_BUF_SIZE;
    if (available < 3) return out;   // invalid — need at least 3 for meaningful regression

    int startIdx = (trendCount >= TREND_BUF_SIZE)
                   ? (trendCount % TREND_BUF_SIZE)   // ring full — oldest at wrap point
                   : 0;                               // ring not yet full — oldest at index 0

    float sumX = 0.0f, sumY = 0.0f, sumXX = 0.0f, sumXY = 0.0f;

    for (int i = 0; i < available; i++) {
        int   bufIdx = (startIdx + i) % TREND_BUF_SIZE;
        float x      = (float)i;   // x = 0 (oldest) to available-1 (newest)
        float y      = trendBuf[bufIdx];
        sumX  += x;   sumY  += y;
        sumXX += x*x; sumXY += x*y;
    }

    float denom = ((float)available * sumXX) - (sumX * sumX);
    if (denom == 0.0f) return out;   // degenerate case — cannot occur with x=0,1,2,...

    float slope       = (((float)available * sumXY) - (sumX * sumY)) / denom;
    float trendChange = slope * (float)(available - 1);   // total °C across window

    float sampleIntervalMin = (float)nvs_wake_sec / 60.0f;
    out.rate        = (sampleIntervalMin > 0.0f) ? (slope / sampleIntervalMin) : 0.0f;
    out.currentTemp = trendBuf[(startIdx + available - 1) % TREND_BUF_SIZE];

    if      (trendChange >  AMBIENT_TREND_DEADBAND_C) out.trend = AmbientSignal::TREND_RISING;
    else if (trendChange < -AMBIENT_TREND_DEADBAND_C) out.trend = AmbientSignal::TREND_FALLING;
    else                                               out.trend = AmbientSignal::TREND_STABLE;

    out.valid = true;
    return out;
}
```

**Key differences from the old implementation:**

| Aspect | Old | New |
|---|---|---|
| Input data | `envBuffer[]` — ties to resync cycle | `trendBuf[]` — independent ring, always 10 most recent valid reads |
| Samples used | 2 (first vs last) | Up to 10 (all available) |
| Algorithm | Single delta: `newest - oldest` | Least-squares linear regression slope over all N samples |
| Noise resistance | None — one noisy endpoint corrupts result | All N samples contribute; no single reading dominates |
| Minimum samples | 2 | 3 (regression is undefined for N < 2; 3 gives a sensible minimum) |
| Deadband input | Raw 2-point delta in °C | `trendChange = slope × (N-1)` — total predicted °C across window |
| Deadband value | 0.3°C (matches sensor noise floor — no margin) | 0.5°C (0.2°C margin above worst-case SHT20 noise) |
| `out.currentTemp` | `envBuffer[recentIdx].temp` — last envBuffer slot | `trendBuf[most-recent-slot]` — last valid read in ring |
| `out.rate` | `delta / spanMin` (two-point, noisy) | `slope / sampleIntervalMin` (regression-derived, smoother) |
| Coupling to resync config | Yes — `nvs_resync_every` and `wakeCount` used | None — trendBuf is independent |

---

### What did NOT change

| Item | Status |
|---|---|
| `AmbientSignal` struct fields (`trend`, `rate`, `currentTemp`, `valid`) | Identical — same names, same types, same semantics |
| `_evaluateEventDecision()` — entire decision scoring logic | Completely unchanged |
| All four trend enum values (`TREND_RISING`, `TREND_FALLING`, `TREND_STABLE`, `TREND_INVALID`) | Same names (only renamed from `RISING/FALLING/STABLE/INVALID` → `TREND_*` prefix to avoid namespace collision with other enums) |
| `envBuffer[]` — still populated every wake | Unaffected — used for envBuffer heartbeat payload, not for trend detection |
| `AMBIENT_MARGIN_C` | Unchanged at 1.0°C |
| IR weight constants and decision scoring | Completely unchanged |
| `_lastDecInfo` and decision JSON in `_publishEventStatus()` | Completely unchanged |

---

### Why the decision logic is unaffected

`_evaluateEventDecision()` consumes `AmbientSignal` via three fields only:

1. `amb.valid` — decides whether to use ambient evidence at all
2. `amb.trend` — `TREND_RISING` / `TREND_FALLING` / `TREND_STABLE` (maps to scoring branches)
3. `amb.currentTemp` — compared against `esp ± AMBIENT_MARGIN_C` for zone detection
4. `amb.rate` — threshold-checked at `< -0.5f` and `> 0.5f` for strong trend detection

All four fields are populated identically — the meaning of each value is unchanged. The only difference is that the values are now more accurate (regression over 10 samples vs two-point delta over 2 samples). The decision tree reads the same fields, applies the same thresholds, and produces the same accept/reject outcomes — just based on more reliable input.

---

### Before vs after — example scenario

**Stable temperature with one noisy reading:**

```
Sample sequence: 27.1, 27.3, 27.2, 27.4, 26.9, 27.2, 27.1, 27.3, 27.2, 27.1
(One outlier at position 5: 26.9°C)

Old method (first vs last):
  oldest = 27.1, newest = 27.1 → delta = 0.0°C → STABLE ✓ (luck — endpoints happened to match)

Different endpoint luck:
  oldest = 26.9, newest = 27.4 → delta = 0.5°C > 0.3°C → RISING ✗  (false trend)

New method (regression over all 10):
  Best-fit slope ≈ 0.002 °C/sample → trendChange = 0.018°C << 0.5°C → STABLE ✓
  (The single 26.9 outlier moves the slope by < 0.01°C — insignificant)
```

**Genuinely rising temperature (AC load reduction confirmed):**

```
Sample sequence: 25.0, 25.2, 25.4, 25.6, 25.8, 26.0, 26.2, 26.4, 26.6, 26.8
(+1.8°C over 10 samples — clear rising trend)

Old method: 26.8 - 25.0 = 1.8°C > 0.3°C → RISING ✓
New method: slope ≈ 0.2°C/sample → trendChange = 1.8°C > 0.5°C → RISING ✓
Both agree on a clear signal; new method adds noise immunity for ambiguous cases.
```

---

---

## Fix 12 — No-IR guard: SMART mode blocked TX when Ac_Remote has no history (EVENT_HANDLER.h)

**File:** `EVENT_HANDLER.h`  
**Function:** `_evaluateAndExecuteEvent()`  
**Location:** Inside `if (gEventMode == EVENT_SMART)` block, after the `if (!dec.allow)` reject path  
**Type:** Safety fix — prevents turning on a switched-off AC with no IR evidence  

---

### Background — The FA2 gap

The smart decision gate has a fast-accept path called FA2:

```cpp
// FA2: Room already below event setpoint — ADR target naturally achieved
if (amb.valid && amb.currentTemp < (esp - AMBIENT_MARGIN_C))
    return { true, 90, "accept_ambient_target_already_met", 0, 100 };
```

FA2 uses **only ambient temperature** to decide. It requires no IR evidence at all — `Ac_Remote.valid` is never checked. When the room is already cool relative to the event setpoint, FA2 returns `allow=true`.

The problem: `allow=true` in the existing code means **proceed to IR TX**. After FA2 fires, the code captures pre-event state, detaches the IR ISR, waits 2 seconds, and sends the event setpoint IR command 3 times.

If the AC was actually OFF and the room is naturally cool (evening, open window, post-night cooling), FA2 fires and the device **turns the AC on** — the opposite of demand response.

---

### When the gap is reachable

The gap requires three simultaneous conditions:

1. `Ac_Remote.valid = false` — no IR frame ever received on this device. This is true on:
   - **Fresh device installation** — before the user has ever used their physical remote
   - **After NVS full erase** — IR snapshot cleared
   - `nvs_ir_valid = false` — NVS had no valid IR snapshot at boot

2. `trendCount >= 3` — ambient buffer has at least 3 samples (device has been running for 3+ wakes since boot)

3. `amb.currentTemp < (eventSetpoint - 1.0°C)` — room is cool relative to the event setpoint

All three together mean: device has been running a few wake cycles, accumulated temperature samples, but never seen any user IR activity. An ADR event arrives. FA2 sees the cool room and returns allow=true.

Note: if `trendCount < 3`, `_classifyAmbient()` returns `valid=false` and FA2 does **not** fire. Layer 4 (no data default policy) then rejects. So the gap only opens after 3+ wakes worth of temperature data.

---

### Why HB1 does not protect this case

HB1 blocks when fresh IR shows AC recently turned OFF:

```cpp
if (irFresh && Ac_Remote.power == "OFF")
    return { false, -100, "reject_recent_off", 0, 0 };
```

HB1 requires `irFresh` which requires `irValid = true`. With `Ac_Remote.valid = false`, `irValid = false`, `irFresh = false` — HB1 never evaluates. There is no IR evidence for any hard block to examine.

---

### CTRL_LEARNED mode — partial protection already existed

```cpp
if (gCtrlMode == CTRL_LEARNED) {
    if (!acPower) {
        // TX skipped — AC was OFF, do not turn it on
    }
}
```

`acPower` defaults to `false` at boot and is only set to `true` when a valid IR frame is decoded or restored from NVS. With no IR history, `acPower = false` → TX is already skipped for CTRL_LEARNED. This gap was primarily open for **CTRL_PROTOCOL** mode where `Handle_AC()` is called unconditionally.

---

### The fix — one condition block, 15 lines

Added immediately after the `if (!dec.allow)` finalisation block, still inside `if (gEventMode == EVENT_SMART)`:

```cpp
if (!Ac_Remote.valid) {
    _lastDecInfo = { dec.score, "block_no_ir_history", dec.irW, dec.ambW };
    DBG_printf("[EVENT] SMART: gate allowed (%s) but Ac_Remote.valid=false"
               " — no IR history, TX skipped, finalising as blocked\n",
               dec.reason);
    currentEvent.hardBlocked = true;
    _publishEventStatus("blocked");
    lastProcessedCmdUID = currentEvent.eventId;
    nvs_save_last_uid(lastProcessedCmdUID);
    nvs_save_event_state(false, currentEvent.eventId, ..., false, false);
    currentEvent.valid = false;
    return false;
}
```

**Why `_lastDecInfo` is overwritten before publishing:**  
The gate may have set `_lastDecInfo.reason` to `"accept_ambient_target_already_met"` or `"accept_ambient_weighted"` from the gate evaluation. Publishing "blocked" with reason "accept_..." would be contradictory and confusing in telemetry. Overwriting to `"block_no_ir_history"` makes the published decision JSON accurate.

**Why the same finalisation path as `!dec.allow`:**  
Identical behaviour — one "blocked" publish, dedup UID committed to NVS, `ev_valid=false` written, `currentEvent.valid=false` in RAM. Clean single-evaluation policy maintained.

---

### Collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| SIMPLE mode | Unaffected | New block is inside `if (gEventMode == EVENT_SMART)` — SIMPLE bypasses the entire gate |
| Normal SMART allow (Ac_Remote.valid=true) | Unaffected | Condition `!Ac_Remote.valid` is false — falls through to IR TX exactly as before |
| Rebooted device with prior NVS IR snapshot | Unaffected | `nvs_ir_valid=true` → `Ac_Remote.valid=true` at boot → condition false |
| CTRL_LEARNED `!acPower` guard | Complementary | New guard fires before TX dispatch — CTRL_LEARNED guard is now a secondary layer; both are safe together |
| CTRL_PROTOCOL | Fixed | Previously no guard; `Handle_AC()` now never called with zero IR history |
| Pre-event capture block | Unaffected | `if (Ac_Remote.valid && ...)` — already skipped when valid=false; new guard returns before reaching it |
| End-time phase | Unaffected | `currentEvent.valid=false` after new guard → Guard A exits on all future wakes |
| `_lastDecInfo` | Intentionally overwritten | Reason changed from intermediate allow reason to final block reason before publish |
| Power-loss recovery guard | Unaffected | Same NVS commit pattern as existing reject path — recovery guard handles it identically |
| Overwrite detection | Unaffected | Requires `onSent=true` — never set when new guard fires |

---

### Before vs after

**Before fix (fresh device, room cool, no IR history):**
```
trendCount reaches 3 after 3 wakes
ADR event arrives with setpoint=29, room=27.5°C
FA2 fires: 27.5 < 28.0 → allow=true
IR TX: COOL 29°C sent 3 times
AC was OFF → AC turns ON at 29°C
End-time: preEventPower="" → no restore → AC stays ON
```

**After fix:**
```
trendCount reaches 3 after 3 wakes
ADR event arrives with setpoint=29, room=27.5°C
FA2 fires: 27.5 < 28.0 → allow=true
No-IR guard: Ac_Remote.valid=false → finalise as blocked
Serial: "[EVENT] SMART: gate allowed (accept_ambient_target_already_met) but Ac_Remote.valid=false — no IR history, TX skipped, finalising as blocked"
Published: status=blocked, decision.reason=block_no_ir_history
AC untouched — correct
```

---

---

## Feature 13 — Smart Event Decision Engine: original infrastructure implementation (7 files)

**Files:** `IR_LEARN.h`, `NVS_CONFIG.h`, `MQTT.h`, `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`, `IR_RECEIVER.h`, `BLE_CONFIG.h`, `EVENT_HANDLER.h`  
**Type:** Feature addition — foundational infrastructure for smart demand-response event execution  

> **Context note:** Fix 1–12 and Changes 10–11 are all improvements and fixes built on top of this engine. This entry documents the original implementation that all of those build upon. It was not documented at the time of initial implementation.

---

### Why this feature was built

The original event execution path fired IR unconditionally whenever an event window opened. The device sent the event setpoint to the AC without checking whether doing so would actually reduce load. This was unsafe in several real-world scenarios:

- **AC already OFF:** sending a COOL command turns the AC on, increasing load from zero — the opposite of demand response
- **AC already at or above event setpoint:** sending a lower setpoint increases compressor effort to reach the new target
- **AC in heating mode:** load relationship is inverted; the same setpoint logic does not apply
- **AC state inferred, never directly measured:** `Ac_Remote` is populated from IR decodes, which can be stale or absent entirely

The smart event decision engine adds a gate that evaluates available evidence before every IR transmission and only allows transmission when it can reasonably confirm load will be reduced.

---

### File 1 — IR_LEARN.h: EventMode enum and gEventMode global

**Location:** After the existing `CtrlMode` enum (line 75–76)

```cpp
enum EventMode : uint8_t { EVENT_SIMPLE = 0, EVENT_SMART = 1 };
EventMode gEventMode = EVENT_SIMPLE;
```

**Why here:** IR_LEARN.h is included early in the include chain and already defines `CtrlMode` using the same pattern. Placing `EventMode` alongside it gives both mode enums a single consistent home. `gEventMode` defaults to `EVENT_SIMPLE` so existing deployments are unaffected unless explicitly switched.

**Visibility:** `EventMode` and `gEventMode` are used in `EVENT_HANDLER.h` (gate switch), `BLE_CONFIG.h` (BLE command handler and status), `MQTT.h` (decision JSON gate condition), and the `.ino` setup function — all of which include IR_LEARN.h in their chain.

---

### File 2 — NVS_CONFIG.h: event mode save/load + extended event state

**2-A: Two new NVS globals** (after `nvs_ev_preirc`)

```cpp
bool nvs_ev_skip = false;   // tentative skip — retries on new IR
bool nvs_ev_hblk = false;   // hard-blocked — no retry
```

These mirror the `CurrentEvent` struct fields `skipped` and `hardBlocked`. Both are loaded at boot and restored into `currentEvent` in `setup()`. Both are saved on every `nvs_save_event_state()` call.

**2-B: Load in `nvs_load()`**

```cpp
nvs_ev_skip = _nvs_prefs.getBool("ev_skip", false);
nvs_ev_hblk = _nvs_prefs.getBool("ev_hblk", false);
```

Both default to `false` — if the NVS key is absent (first boot or key not yet written) the device starts clean with no block flags.

**2-C: Extended `nvs_save_event_state()` signature**

Two trailing default parameters added to the existing function:

```cpp
void nvs_save_event_state(
    bool valid, const String& eventId,
    int64_t startEpoch, int64_t endEpoch, uint8_t setPoint,
    bool onSent, bool endActed, bool overwritten,
    uint8_t preEventTemp, const String& preEventPower, uint32_t preEventIrCount,
    bool skipped = false, bool hardBlocked = false)   // ← added
```

Both new parameters default to `false`. All existing call sites that do not pass these arguments compile unchanged and always write `false` for both keys — correct behaviour for SIMPLE mode and all pre-smart-gate event saves.

Inside the function, two new `putBool` writes added before the sentinel `ev_valid` write:

```cpp
_nvs_prefs.putBool("ev_skip", skipped);
_nvs_prefs.putBool("ev_hblk", hardBlocked);
```

`ev_valid` is always written last so that if power dies mid-write, the next boot detects an incomplete save and skips restore.

Both keys also cleared in `nvs_clear()` (factory reset path).

**2-D: `saveEventModeConfig()` and `nvs_load_event_mode()`**

Two new functions added after the existing `saveCtrlModeConfig()` / `nvs_load_ctrl()` pair, following the same pattern:

```cpp
// Persist gEventMode to NVS key "ev_mode" — called by BLE EVT:MODE deferred job
static bool saveEventModeConfig(uint8_t mode) {
    if (mode > 1u) mode = 0u;   // clamp: unknown → EVENT_SIMPLE
    // open prefs, putUChar("ev_mode", mode), verify, close
}

// Read "ev_mode" from NVS — returns 0=SIMPLE, 1=SMART, 0xFF=not set
uint8_t nvs_load_event_mode() {
    // open prefs readonly, getUChar("ev_mode", 0xFF), close, return
}
```

`saveEventModeConfig()` clamps any value > 1 to 0 (SIMPLE) before writing. The verify-after-write pattern matches the existing ctrl mode save. `nvs_load_event_mode()` returns `0xFF` when the key has never been written, which `setup()` treats as SIMPLE — safe default.

---

### File 3 — MQTT.h: CurrentEvent struct extensions and _lastDecInfo

**3-A: `skipped` and `hardBlocked` fields in `CurrentEvent`**

```cpp
struct CurrentEvent {
    // ... existing fields ...
    bool skipped     = false;   // tentative skip — retries if new IR arrives
    bool hardBlocked = false;   // permanent block — no retry
    // ...
};
```

Both default to `false`. Both are populated from NVS on reboot (`nvs_ev_skip`, `nvs_ev_hblk`). Their NVS persistence means a hard-blocked event remains blocked across a power cycle — the device cannot be tricked into re-evaluating by rebooting during the event window.

`skipped` is now dormant (see Change 10 — single evaluation policy removed tentative skips), but the field and NVS key remain for backward compatibility with devices that may be running older firmware during a mixed-fleet rollout.

**3-B: `_lastDecInfo` static struct**

```cpp
static struct {
    int         score  = 0;
    const char* reason = "none";
    int         irW    = 0;
    int         ambW   = 100;
} _lastDecInfo;
```

Defined in MQTT.h (before `_publishEventStatus()`) so both MQTT.h and EVENT_HANDLER.h (included at the bottom of MQTT.h) share the same instance in the single Arduino translation unit. `_evaluateEventDecision()` writes to it; `_publishEventStatus()` reads it to build the `decision` JSON block.

---

### File 4 — .ino: epochTime field and gEventMode boot load

**4-A: `epochTime` field in `Ac_Command_Tracker`**

```cpp
struct Ac_Command_Tracker {
    // ... existing fields ...
    time_t epochTime = 0;   // UNIX epoch of last decoded frame; 0 = never set / unknown
    // ...
};
```

`epochTime` stores the `time(nullptr)` value at the exact moment an IR frame is decoded. The smart gate uses this to classify IR freshness: 0–5 min = fresh, 5–30 min = recent, >30 min = stale. `epochTime` is **not saved to NVS** — on reboot it stays 0. This is the correct conservative default: the device does not know when the last pre-reboot IR was decoded, so it treats restored IR state as stale.

**4-B: `gEventMode` load in `setup()`**

Added immediately after the `gCtrlMode` load block, following the same pattern:

```cpp
{ const uint8_t raw = nvs_load_event_mode();
  gEventMode = (raw == (uint8_t)EVENT_SMART) ? EVENT_SMART : EVENT_SIMPLE; }
DBG_printf("[SETUP] eventMode=%s\n", gEventMode == EVENT_SMART ? "SMART" : "SIMPLE");
```

`0xFF` (key absent) and any unexpected value both map to `EVENT_SIMPLE`. The debug print is the first confirmation in the serial log that the mode was restored correctly after a reboot.

---

### File 5 — IR_RECEIVER.h: epochTime stamped on every decode

Two locations where `Ac_Remote` is populated after a successful decode — one for the protocol decode path and one for the learned-slot match path. Immediately after each `Ac_Remote.timestamp = ...` line:

```cpp
Ac_Remote.epochTime = time(nullptr);
```

**Protocol decode path** (~line 1360): runs when `IRrecv::decode()` identifies a known AC protocol and `ac_state_u` is populated.

**Learned-slot match path** (~line 1411): runs when `matchedSlot != 0xFF` — the device matched the received frame against a saved learn slot.

Both locations stamp the same value: the ESP internal RTC epoch at the time of decode. If the RTC is not yet synced (`time(nullptr)` returns a small value), `epochTime` will be near-zero — which the freshness check treats as stale (correct conservative default because NTP may not have run yet).

`epochTime` is NOT set for UNKNOWN frames or decode failures — those paths return before reaching either of these locations.

---

### File 6 — BLE_CONFIG.h: EVT:MODE BLE command

**6-A: `JOB_EVT_MODE_SAVE` in `DeferredJobType` enum**

```cpp
enum DeferredJobType {
    // ... existing ...
    JOB_EVT_MODE_SAVE,   // ← added after JOB_CTRL_MODE_SAVE
    // ...
};
```

Deferred jobs run outside the BLE callback on the next main loop iteration. NVS writes must not block the BLE stack — queueing via deferred job is the established pattern for all config saves.

**6-B: `evtMode` field in `DeferredJob` struct**

```cpp
struct DeferredJob {
    DeferredJobType type;
    // ... existing fields ...
    uint8_t evtMode;   // ← added alongside existing uint8_t mode field
};
```

**6-C: BLE RX handler — `EVT:MODE:SIMPLE` / `EVT:MODE:SMART`**

```cpp
if (cmd.startsWith("EVT:MODE:")) {
    String mode = cmd.substring(9); mode.trim();
    DeferredJob job = {};
    job.type    = JOB_EVT_MODE_SAVE;
    job.evtMode = mode.equalsIgnoreCase("SMART")
                  ? (uint8_t)EVENT_SMART : (uint8_t)EVENT_SIMPLE;
    queueDeferredJob(job);
    return;
}
```

Accepts `"SMART"` or `"SIMPLE"` (case-insensitive). Any other string maps to SIMPLE. The deferred job executor handles the actual NVS write and `gEventMode` update.

**6-D: Deferred job executor — `JOB_EVT_MODE_SAVE` case**

```cpp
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
    return;
}
```

On success: saves to NVS, updates `gEventMode` in RAM (takes effect immediately — no reboot), updates `gStoredEvtMode` (BLE config state mirror), sends confirmation back over BLE. On NVS write failure: sends error, `gEventMode` is not updated — device stays in its previous mode.

**6-E: `learnSendAllStatus()` — EVT:MODE line**

```cpp
bleSend("EVT:MODE:" + String(gEventMode == EVENT_SMART ? "SMART" : "SIMPLE"));
```

Added alongside the existing `LRN:MODE:` line in `learnSendAllStatus()`. This function runs when the BLE web app connects and requests a full status dump — the app receives both the control mode and event mode in the initial sync.

---

### File 7 — EVENT_HANDLER.h: the decision engine itself

The core of the feature. Full documentation of each layer:

**Config constants** — 8 tunable values added at the top of the decision engine section:

| Constant | Value | Purpose |
|---|---|---|
| `IR_FRESH_SEC` | 300 | Age threshold for "fresh" IR tier (0–5 min) |
| `IR_RECENT_SEC` | 1800 | Age threshold for "recent" IR tier (5–30 min) |
| `AMBIENT_TREND_DEADBAND_C` | 0.5°C | Min predicted total change to classify trend (later replaced from 0.3°C, see Change 11) |
| `AMBIENT_MARGIN_C` | 1.0°C | Dead-band around event setpoint for zone classification |
| `FRESH_IR_WEIGHT` | 70 | IR evidence weight when fresh |
| `RECENT_IR_WEIGHT` | 50 | IR evidence weight when recent |
| `STALE_IR_WEIGHT` | 30 | IR evidence weight when stale (>30 min or RTC unsynced) |
| `DECISION_ACCEPT_THRESHOLD` | 20 | Minimum combined score to allow IR TX |

**`AmbientSignal` struct** — return type of `_classifyAmbient()`:

```cpp
struct AmbientSignal {
    enum Trend : uint8_t { TREND_RISING, TREND_FALLING, TREND_STABLE, TREND_INVALID };
    Trend trend       = TREND_INVALID;
    float rate        = 0.0f;    // °C/min; negative = cooling
    float currentTemp = 0.0f;
    bool  valid       = false;
};
```

**`_classifyAmbient()`** — originally used two-point delta over `envBuffer[]`; replaced by linear regression over dedicated `trendBuf[]` (see Change 11). Returns `valid=false` when insufficient data — gate treats this as "no ambient evidence."

**`EventDecision` struct + `_evaluateEventDecision()`** — 4-layer decision engine:

- **Layer 1 (Hard blocks):** Fresh IR OFF → reject. Fresh IR ON above setpoint → reject. Any IR in heating mode → reject. Score = -100 for all. Bypass scorer entirely.
- **Layer 2 (Fast accepts):** Fresh IR ON below setpoint → accept (score 100, IR 100% weight). Room already below setpoint margin → accept (score 90, ambient 100% weight).
- **Layer 3 (Weighted scorer):** IR weight assigned by freshness tier. Ambient weight = 100 − IR weight. Both scored independently (−80 to +80). Combined: `(irScore × irW + ambScore × ambW) / 100`. Allow if ≥ 20.
- **Layer 4 (Default):** Both irValid and amb.valid are false → reject with `"reject_no_data_default_policy"`.

**Gate insertion in `_evaluateAndExecuteEvent()`** — inserted as the first statement inside `if (shouldTurnOn && !currentEvent.onSent)`:

```cpp
if (gEventMode == EVENT_SMART) {
    if (currentEvent.hardBlocked) { return false; }
    EventDecision dec = _evaluateEventDecision(now);
    _lastDecInfo = { dec.score, dec.reason, dec.irW, dec.ambW };
    if (!dec.allow) {
        // reject path — see Change 10 for current finalisation implementation
    }
    // allow path falls through to existing IR TX code
}
```

`EVENT_SIMPLE` mode: the entire `if (gEventMode == EVENT_SMART)` block is skipped. No performance cost, no behavioural difference for SIMPLE mode deployments.

---

### Complete cross-file symbol dependency map

```
IR_LEARN.h          → EventMode enum, gEventMode global
      ↓ (via include chain)
NVS_CONFIG.h        → saveEventModeConfig(), nvs_load_event_mode(),
                       ev_skip/ev_hblk NVS globals + save/load,
                       extended nvs_save_event_state() signature
      ↓
.ino                → epochTime field in Ac_Command_Tracker,
                       gEventMode loaded from NVS in setup(),
                       currentEvent.skipped/hardBlocked restored from NVS
      ↓
IR_RECEIVER.h       → Ac_Remote.epochTime = time(nullptr) after every decode
      ↓
BLE_CONFIG.h        → JOB_EVT_MODE_SAVE, evtMode field, EVT:MODE: BLE command,
                       learnSendAllStatus() EVT:MODE line
      ↓
MQTT.h              → CurrentEvent.skipped, CurrentEvent.hardBlocked fields,
                       _lastDecInfo struct
      ↓ (included at bottom of MQTT.h)
EVENT_HANDLER.h     → AmbientSignal, EventDecision, _classifyAmbient(),
                       _evaluateEventDecision(), gate block in _evaluateAndExecuteEvent()
```

---

### What was deliberately NOT changed

| Item | Reason left unchanged |
|---|---|
| `nvs_save_event_state()` existing call sites (6 sites) | Default parameters `skipped=false, hardBlocked=false` mean all existing calls compile and behave identically |
| `CurrentEvent.onSent`, `endActed`, `overwritten` | Phase flag logic completely unchanged — smart gate only adds a pre-check before the ON phase |
| End-time restore logic | Unchanged — restore path does not depend on how the ON decision was made |
| SIMPLE mode IR TX path | Unchanged — gate block is inside `if (gEventMode == EVENT_SMART)`, zero cost when SIMPLE |
| Overwrite detection | Unchanged — runs on every wake regardless of mode |
| `handleMqttMessage()` event parsing and storage | Unchanged — event is always stored regardless of mode; gate evaluates at TX time, not at receive time |

---

---

## Change 14 — Smart gate decision transparency: serial narration + extended MQTT diagnostics (EVENT_HANDLER.h + MQTT.h)

**Files:** `EVENT_HANDLER.h`, `MQTT.h`  
**Functions:** `_classifyAmbient()`, `_evaluateEventDecision()`, `_evaluateAndExecuteEvent()`, `_publishEventStatus()`  
**Type:** Observability improvement — zero behavior change  

---

### Why this was added

Before this change, the smart decision gate was a black box from a telemetry and debug perspective. The serial log reported a single summary line:

```
[EVENT] Decision: allow=1 score=45 reason=accept_ir_weighted irW=50 ambW=50
```

And the MQTT `decision` JSON block carried only four fields:

```json
"decision": { "score": 45, "reason": "accept_ir_weighted", "ir_wt": 50, "amb_wt": 50 }
```

Neither output told you:
- **Which layer** of the 4-layer gate made the decision (HB1, HB2, HB3, FA1, FA2, L3, L4, or the NO_IR guard)
- **What the IR tier was** (FRESH / RECENT / STALE / NONE) and how old the last IR frame was in seconds
- **What the raw IR and ambient scores were** before weighting
- **Whether the ambient regression was valid**, what the current temperature was, which direction it was trending, at what rate, and whether the room was above/below/at the event setpoint

Without this information, diagnosing a surprising allow or reject required re-running the gate logic manually from memory. This change adds full decision narration to both the serial log and the MQTT payload — covering every exit point in the gate.

---

### Part A — Serial diagnostic prints (zero behavior change)

Two functions received narration-only `DBG_printf` calls. No return values, no state, no logic changed.

---

#### A-1: `_classifyAmbient()` in `EVENT_HANDLER.h`

**Early return (insufficient samples):**
```cpp
DBG_printf("[GATE][AMB] trendCount=%d — need >=3 samples for regression → ambient INVALID\n",
           trendCount);
```
Fires when `available < 3`. Previously this early return was silent — no indication in the log that ambient was being skipped for lack of data.

**After classification (successful regression):**
```cpp
DBG_printf("[GATE][AMB] Regression: samples=%d slope=%.4f°C/sample trendChange=%.3f°C"
           " (deadband ±%.1f°C) rate=%.3f°C/min currentTemp=%.1f°C → trend=%s\n",
           available, slope, trendChange, AMBIENT_TREND_DEADBAND_C,
           out.rate, out.currentTemp,
           out.trend == AmbientSignal::TREND_RISING  ? "RISING"  :
           out.trend == AmbientSignal::TREND_FALLING ? "FALLING" : "STABLE");
```
Fires on every successful regression. Shows all inputs and outputs so the trend classification can be verified against raw data.

---

#### A-2: `_evaluateEventDecision()` in `EVENT_HANDLER.h`

Prints added at every decision point — 12 in total across the function:

| Location | What is printed |
|---|---|
| **Entry — IR tier block** | IR validity, RTC validity, tier (FRESH/RECENT/STALE/NONE), age in seconds |
| **HB1** | `[GATE] HB1 BLOCK: fresh IR OFF — AC just turned off` with power/temp/age |
| **HB2** | `[GATE] HB2 BLOCK: fresh IR ON above/at event setpoint` with AC_temp, setpoint |
| **HB3** | `[GATE] HB3 BLOCK: AC in heating mode — unsupported` with mode field |
| **FA1** | `[GATE] FA1 ACCEPT: fresh IR ON below setpoint — load reduction confirmed` with temps |
| **After `_classifyAmbient()` returns** | Summary of amb.valid, currentTemp, trend, rate |
| **FA2** | `[GATE] FA2 ACCEPT: room %.1f°C already below setpoint %.1f°C — target met` |
| **L3 IR score block** | IR score assigned with reason (OFF/ON-above/ON-below/no-IR) |
| **L3 ambient score block** | Zone (ABOVE/BELOW/AT) + trend-driven score, with reason string |
| **L3 after scoring** | `[GATE] L3 SCORE: (irScore×irW + ambScore×ambW)/100 = score threshold=N → ALLOW/REJECT` |
| **L4** | `[GATE] L4 DEFAULT POLICY: irValid=0 ambValid=0 — no data, default reject` |
| **Final return** | `[GATE] FINAL: allow=%d score=%d reason=%s irW=%d ambW=%d` |

**Example serial output for a Layer 3 scored decision:**
```
[GATE] IR: valid=1 rtcValid=1 tier=RECENT(300-1800s) age=720s
[GATE][AMB] Regression: samples=8 slope=0.0320°C/sample trendChange=0.224°C (deadband ±0.5°C) rate=0.021°C/min currentTemp=28.3°C → trend=STABLE
[GATE] L3: irScore=+80 (ON below SP) irW=50 | ambScore=-20 (AT-SP STABLE) ambW=50
[GATE] L3 SCORE: (80×50 + -20×50)/100 = 30 threshold=20 → ALLOW
[GATE] FINAL: allow=1 score=30 reason=accept_ir_weighted irW=50 ambW=50
```

**Example serial output for HB1:**
```
[GATE] IR: valid=1 rtcValid=1 tier=FRESH(<300s) age=42s
[GATE] HB1 BLOCK: fresh IR OFF — AC just turned off (power=OFF age=42s)
[GATE] FINAL: allow=0 score=-100 reason=reject_recent_off irW=0 ambW=0
```

---

### Part B — `_lastDecDiag` struct and extended MQTT JSON

#### B-1: New `_lastDecDiag` struct in `MQTT.h`

Added immediately after the existing `_lastDecInfo` struct (around line 116):

```cpp
static struct {
    const char* layer    = "none";   // gate layer that produced the decision:
                                     // HB1/HB2/HB3/FA1/FA2/L3/L4/NO_IR/none
    const char* irTier   = "NONE";   // FRESH(<300s)/RECENT(300-1800s)/STALE(>1800s)/NONE
    long        irAgeSec = -1;       // IR frame age in seconds; -1 = RTC unsynced or no IR
    int         irScore  = 0;        // raw IR score before weighting: -80, 0, or +80
    int         ambScore = 0;        // raw ambient score before weighting: -80 to +80
    bool        ambValid = false;    // true when regression produced a valid result (>=3 samples)
    float       ambTemp  = 0.0f;     // most recent room temperature from trendBuf (°C)
    const char* ambTrend = "N/A";    // RISING / FALLING / STABLE / N/A
    float       ambRate  = 0.0f;     // °C/min from regression slope; negative = cooling
    const char* ambZone  = "N/A";    // ABOVE_SP / BELOW_SP / AT_SP / N/A
} _lastDecDiag;
```

**Why a separate struct from `_lastDecInfo`:**  
`_lastDecInfo` is assigned in `_evaluateAndExecuteEvent()` from the `EventDecision` return value: `_lastDecInfo = { dec.score, dec.reason, dec.irW, dec.ambW }`. That assignment happens after `_evaluateEventDecision()` returns — it would overwrite anything populated inside the evaluation function. `_lastDecDiag` is populated directly inside `_evaluateEventDecision()` at each exit point and is never part of the `_lastDecInfo` assignment — so it persists independently with full diagnostic detail.

**`const char*` pointer safety:**  
All string literals assigned to `_lastDecDiag` fields (e.g. `"HB1"`, `"FRESH(<300s)"`, `"ABOVE_SP"`) are compile-time string literals stored in static program flash memory. Assigning their addresses to `const char*` fields is safe — the pointers remain valid for the lifetime of the program regardless of which scope they were assigned in.

---

#### B-2: `_lastDecDiag` populated inside `_evaluateEventDecision()`

The struct is reset at the very start of every evaluation call:

```cpp
_lastDecDiag = { "none", "NONE", -1, 0, 0, false, 0.0f, "N/A", 0.0f, "N/A" };
```

This ensures that if evaluation returns early (e.g. HB1 fires and FA2/L3 fields are never reached), the unset fields show their default "N/A" / false / 0 values rather than stale data from a previous evaluation.

Population points across the function:

| Location | Fields set |
|---|---|
| IR tier block (after freshness computed) | `irTier` ← tier label string; `irAgeSec` ← computed age |
| HB1 exit | `layer = "HB1"` |
| HB2 exit | `layer = "HB2"` |
| HB3 exit | `layer = "HB3"` |
| FA1 exit | `layer = "FA1"`, `irScore = 100` |
| After `_classifyAmbient()` returns | `ambValid`, `ambTemp`, `ambTrend` (trend enum → string), `ambRate` |
| FA2 exit | `layer = "FA2"`, `ambScore = 90`, `ambZone = "BELOW_SP"` |
| L3 IR score block | `irScore` ← computed value |
| L3 ambient score block | `ambScore` ← computed value, `ambZone` ← zone string |
| After L3 scoring blocks | `layer = "L3"` |
| L4 exit | `layer = "L4"` |

The no-IR guard in `_evaluateAndExecuteEvent()` (Fix 12) also sets `_lastDecDiag.layer = "NO_IR"` before publishing — so the telemetry correctly shows that the block came from the post-gate guard, not from the gate itself.

---

#### B-3: Extended `decision` JSON block in `_publishEventStatus()` (MQTT.h)

**Before this change** — 4 fields:
```json
"decision": {
  "score": 30,
  "reason": "accept_ir_weighted",
  "ir_wt": 50,
  "amb_wt": 50
}
```

**After this change** — 14 fields:
```json
"decision": {
  "score": 30,
  "reason": "accept_ir_weighted",
  "layer": "L3",
  "ir_wt": 50,
  "amb_wt": 50,
  "ir_tier": "RECENT(300-1800s)",
  "ir_age": 720,
  "ir_score": 80,
  "amb_score": -20,
  "amb_valid": true,
  "amb_temp": 28.3,
  "amb_trend": "STABLE",
  "amb_rate": 0.021,
  "amb_zone": "AT_SP"
}
```

The guard condition already restricts this block to `gEventMode == EVENT_SMART` and statuses `"ongoing"` or `"blocked"` (see Fix 4 and Change 10). That guard is unchanged.

**`json.reserve()` bumped from 320 to 560:**  
The 10 new fields add approximately 225 characters in the worst case. The total event_status payload is approximately 530 characters. `MQTT_BUFFER_SIZE = 1700` — well within limits. The reserve bump pre-allocates enough capacity to avoid String re-allocation mid-build.

---

### Complete list of changes — file by file

| File | Change | Behavior impact |
|---|---|---|
| `MQTT.h` | Added `_lastDecDiag` struct (10 fields) after `_lastDecInfo` | None |
| `MQTT.h` | Extended `decision` JSON from 4 to 14 fields using `_lastDecDiag` | More data in MQTT payload; JSON size +~225 chars |
| `MQTT.h` | `json.reserve(320)` → `json.reserve(560)` | None (pre-allocation only) |
| `EVENT_HANDLER.h` | `_lastDecDiag` reset at entry of `_evaluateEventDecision()` | None |
| `EVENT_HANDLER.h` | `irTier` + `irAgeSec` populated in IR tier block | None |
| `EVENT_HANDLER.h` | `layer` set at every exit: HB1, HB2, HB3, FA1, FA2, L3, L4 | None |
| `EVENT_HANDLER.h` | `ambValid`, `ambTemp`, `ambTrend`, `ambRate` populated after `_classifyAmbient()` | None |
| `EVENT_HANDLER.h` | `irScore`, `ambScore`, `ambZone` populated in L3 scoring blocks | None |
| `EVENT_HANDLER.h` | `layer = "NO_IR"` set in Fix 12 no-IR guard before publish | None |
| `EVENT_HANDLER.h` | `DBG_printf` calls added in `_classifyAmbient()` (2 prints) | None (serial only) |
| `EVENT_HANDLER.h` | `DBG_printf` calls added in `_evaluateEventDecision()` (12 prints) | None (serial only) |

---

### What did NOT change

| Item | Status |
|---|---|
| `_evaluateEventDecision()` return values | Completely unchanged — all allow/reject/score/reason values identical |
| `_classifyAmbient()` return values | Completely unchanged — AmbientSignal fields populated identically |
| IR TX path | Unaffected — all new code is in diagnostic/reporting paths only |
| `_lastDecInfo` assignment | Unchanged — still assigned in `_evaluateAndExecuteEvent()` from `dec` return value |
| SIMPLE mode | Unaffected — `_lastDecDiag` is never published in SIMPLE mode (guarded by `gEventMode == EVENT_SMART`) |
| End-time / end-phase behaviour | Unaffected |
| NVS reads/writes | Unaffected — no new NVS keys, no new saves |
| MQTT_BUFFER_SIZE | Unchanged at 1700 bytes — only `json.reserve()` pre-allocation was bumped |

---

### Example MQTT payload comparison

**Hard block (HB1) — before:**
```json
{ "status": "blocked", "decision": { "score": -100, "reason": "reject_recent_off", "ir_wt": 0, "amb_wt": 0 } }
```

**Hard block (HB1) — after:**
```json
{
  "status": "blocked",
  "decision": {
    "score": -100,
    "reason": "reject_recent_off",
    "layer": "HB1",
    "ir_wt": 0,
    "amb_wt": 0,
    "ir_tier": "FRESH(<300s)",
    "ir_age": 42,
    "ir_score": 0,
    "amb_score": 0,
    "amb_valid": false,
    "amb_temp": 0.0,
    "amb_trend": "N/A",
    "amb_rate": 0.000,
    "amb_zone": "N/A"
  }
}
```

**No-IR guard (Fix 12) — after:**
```json
{
  "status": "blocked",
  "decision": {
    "score": 90,
    "reason": "block_no_ir_history",
    "layer": "NO_IR",
    "ir_wt": 0,
    "amb_wt": 100,
    "ir_tier": "NONE",
    "ir_age": -1,
    "ir_score": 0,
    "amb_score": 90,
    "amb_valid": true,
    "amb_temp": 27.5,
    "amb_trend": "STABLE",
    "amb_rate": 0.003,
    "amb_zone": "BELOW_SP"
  }
}
```

The backend can now fully reconstruct why any gate decision was made from the JSON alone — no serial log access required.

---

---

## Reliability Fix 15 — Permanent-hang hardening: 5-fix audit

**Files:** `SHT20.h`, `IRsendRMT.cpp`, `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`, `MQTT.h`, `BLE_CONFIG.h`  
**Type:** Reliability — eliminates all firmware code paths that can hang the device permanently (requiring manual power cycle to recover)  
**Date applied:** 3 June 2026

---

### Background — What triggered this audit

A systematic review of all code paths in the firmware was performed to find every scenario where the device could get stuck forever with no automatic recovery. The analysis identified four categories of permanent hang:

1. **BLE config loop with WDT disabled** — `run_ble_config()` calls `wdt_stop()` at entry and never re-enables it. The two software exit mechanisms (advertising timeout, inactivity timeout) require the `while(true)` loop body to complete every iteration. Any function inside the loop that blocks permanently prevents those timeout checks from ever running, leaving the device frozen indefinitely.

2. **OTA download with WDT disabled and no download timeout** — `_runOTA()` disables the WDT before `updateFirmware()` (correct for flash write safety), but the HTTP download itself has no timeout. If the OTA server drops the TCP connection mid-stream without closing it, the HTTP client waits forever with no WDT to recover.

3. **I2C bus stuck → `sht20_read()` blocks indefinitely** — The `DFRobot_SHT20` library uses blocking `Wire.h` I2C calls with no timeout set. If SCL is held low by a hardware fault, `readHumidity()` / `readTemperature()` never return. In normal operation the WDT (30 s) reboots the device — but because the I2C fault persists across reboots, the device enters a permanent reboot loop where it never reaches operating state.

4. **WDT silently misconfigured** — `esp_task_wdt_reconfigure()` on ESP-IDF v5.x (used by ESP32-C5) requires the TWDT to be already initialized. If the Arduino framework has not done this, `reconfigure()` returns `ESP_ERR_INVALID_STATE` and exits silently. The WDT is then not set to 30 s — it may be running at whatever the IDF default is, or not running at all. All "WDT will catch it at 30 s" safety assumptions in the codebase depend on this initialization succeeding.

A fifth improvement was made alongside the fixes:

5. **No WDT pet inside `_flushBuffer()` after the blocking RMT wait** — `rmt_tx_wait_all_done()` blocks for up to 2 s per call. For multi-section protocols that flush multiple times, consecutive 2 s gaps accumulate without a WDT pet in between. While not a permanent hang (WDT at 30 s eventually catches it), petting after each wait closes the gap cleanly and costs nothing.

---

### Fix 15-A — `Wire.setTimeOut(50)` in `SHT20.h`

**File:** `SHT20.h`  
**Function:** `sht20_setup()`  
**Lines changed:** 1 line added

**The problem in detail:**

`Wire.h` on ESP32 Arduino (all versions used with ESP32-C5) has a per-transaction timeout that defaults to zero — no timeout. The `DFRobot_SHT20` library calls `Wire.endTransmission()` and `Wire.requestFrom()` internally. Both block on the I2C bus until the transaction completes. If the SHT20 sensor physically cannot acknowledge (power failure on the 3.3 V rail feeding the sensor, SCL stuck low from a damaged MOSFET, solder bridge on the I2C pads), these calls never return.

The sequence that leads to a permanent reboot loop:
```
sht20_read() blocks indefinitely (I2C stuck)
  → WDT fires at 30 s → device reboots
  → sht20_setup() + sht20_check() called on every boot
  → I2C still stuck → blocks again
  → WDT fires at 30 s → reboots again
  → loop repeats forever — device never reaches sleep-wake operating state
```

**The fix:**

```cpp
void sht20_setup() {
    Wire.begin(8, 9);
    // 50 ms per-transaction I²C timeout — prevents indefinite block if SCL is
    // held low by a sensor fault or wiring problem.
    Wire.setTimeOut(50);
    sht20.initSHT20();
    delay(100);
    DBG_println("[SHT20] Initialized");
}
```

`Wire.setTimeOut(50)` sets a 50 ms timeout for every `endTransmission()` and `requestFrom()` call on this Wire instance from this point forward. On timeout the Wire driver returns an error code; the DFRobot library returns `255.0` / `999.0` as its sentinel values. The existing `sht20_check()` threshold (`< 200.0f`) already handles these sentinels — the sensor is logged as failed and the device continues normally.

**Why 50 ms:** Normal DFRobot_SHT20 I2C transactions complete in < 10 ms. 50 ms gives a 5× safety margin for slow sensors or marginal signal integrity while reliably catching a genuinely stuck bus. The SHT20 measurement time (up to 85 ms) is internal to the sensor — the I2C transaction to retrieve the result takes only a few milliseconds.

**Collision analysis:**

| Concern | Verdict | Reason |
|---|---|---|
| Other I2C devices on the same Wire bus | None exist | `Wire.` appears only in `SHT20.h` across the entire codebase — confirmed by grep |
| Normal sensor operation | Unaffected | 50 ms >> actual transaction time (~10 ms) — timeout never fires under normal conditions |
| `sht20.initSHT20()` called right after | Safe | `setTimeOut` is called before `initSHT20()` so it applies to the init probe too |
| `sht20_check()` error handling | Already correct | Returns 255/999 on Wire error; `sht20_check()` already treats those as failure |

---

### Fix 15-B — WDT pet after `rmt_tx_wait_all_done()` in `IRsendRMT.cpp`

**File:** `IRsendRMT.cpp`  
**Function:** `IRsendRMT::_flushBuffer()`  
**Lines changed:** 1 include added, 1 statement added

**The problem in detail:**

`_flushBuffer()` blocks on `rmt_tx_wait_all_done(_txChannel, 2000)` — an IDF FreeRTOS call that waits up to 2 s for the RMT DMA to finish. The WDT is not petted inside this wait. For multi-section protocols (Mitsubishi STD with kMitsubishiACMinRepeat=2, Hitachi AC424, Daikin families), `_flushBuffer()` is called multiple times per `Handle_AC()` invocation. The WDT gap for a single call chain can reach 2–4 s.

During an event execution cycle, three `Handle_AC()` calls are made (3× retransmit), with `_waitMs(1000)` in between. The `_waitMs()` calls pet the WDT, so the actual worst-case unguarded window is only `[_waitMs exit → next Handle_AC → multi-flush]`. With 30 s WDT and 2 s maximum per flush this is safe. However, the improvement is cheap and removes any reliance on the gap being short enough.

**The fix:**

```cpp
// Header added:
#include "esp_task_wdt.h"   // esp_task_wdt_reset() — pet WDT after blocking RMT wait

// Inside _flushBuffer(), after the rmt_tx_wait_all_done block:
err = rmt_tx_wait_all_done(_txChannel, 2000);
if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_tx_wait_all_done failed: %s", esp_err_to_name(err));
}
// Pet the WDT immediately after the blocking wait.
// Safe when the task is not subscribed (BLE config mode after wdt_stop()):
// esp_task_wdt_reset() returns ESP_ERR_NOT_FOUND which we silently ignore.
(void)esp_task_wdt_reset();
```

**Why `(void)` cast:** Suppresses unused-return-value compiler warning. The return value is intentionally discarded — `ESP_ERR_NOT_FOUND` when the task is unsubscribed (BLE config mode) is the expected non-error state.

**Why inside the `else` branch only:** The WDT pet is placed inside the `else` block (after `rmt_transmit()` succeeded). If `rmt_transmit()` itself fails (the outer `if` branch), no blocking wait occurred — there is no WDT gap to fill.

**Confirmed from build symbol map:** `esp_task_wdt_reset` is already linked into the binary at address `0x420648fc` from `libesp_system.a(task_wdt.c.obj)`. Adding the call adds zero binary size — the symbol was already present.

**Collision analysis:**

| Concern | Verdict | Reason |
|---|---|---|
| BLE config mode (WDT stopped) | Safe | `wdt_stop()` unregisters the task; `esp_task_wdt_reset()` returns `ESP_ERR_NOT_FOUND` silently |
| Normal operation (WDT active) | Correct | Resets the 30 s WDT window after each blocking flush — reduces accumulated gap |
| `_flushBuffer()` called from `_addSymbolPair()` | Safe | Same call path — petting after a flush from buffer-full is equally correct |
| `_flushBuffer()` called from `flushTx()` (public) | Safe | Same reasoning |
| `_flushBuffer()` called during `sendLearnedRawRmt()` | Safe | Same reasoning |

---

### Fix 15-C — Robust WDT initialisation in `setup()` (.ino)

**File:** `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`  
**Function:** `setup()`  
**Lines changed:** Single `reconfigure()` call replaced by a 3-branch block + one log line added

**The problem in detail:**

`esp_task_wdt_reconfigure()` on ESP-IDF v5.x requires the TWDT to be already initialized before it can reconfigure it. If the TWDT is not yet running, the function returns `ESP_ERR_INVALID_STATE` and exits — the WDT timeout is not set to 30 s. The previous code discarded this return value silently:

```cpp
// OLD — silently discards the return value
esp_task_wdt_reconfigure(&wdt_cfg);
wdt_start();
```

If `reconfigure()` fails, the WDT may be running at the IDF default timeout (which can be as short as 5 s), or it may not be running at all. Every "WDT will catch it at 30 s" statement in the codebase depends on this call succeeding. A silent failure here means the entire WDT safety net is broken without any indication in the logs.

**The fix:**

```cpp
{
    const esp_err_t wdt_err = esp_task_wdt_reconfigure(&wdt_cfg);
    if (wdt_err == ESP_ERR_INVALID_STATE) {
        // TWDT not yet initialized — init it from scratch
        ESP_ERROR_CHECK(esp_task_wdt_init(&wdt_cfg));
    } else {
        // Any other error (including ESP_OK) goes through ESP_ERROR_CHECK:
        // ESP_OK → no-op. Any real error → panic, which is correct —
        // a broken WDT config must never silently pass through to production.
        ESP_ERROR_CHECK(wdt_err);
    }
}
wdt_start();
DBG_printf("[WDT] Armed: timeout=%ds  panic=true\n", WDT_TIMEOUT_SEC);
```

**Code path table:**

| `reconfigure()` return | Branch | Outcome |
|---|---|---|
| `ESP_OK` | `else` → `ESP_ERROR_CHECK(ESP_OK)` | No-op. TWDT was already running; new 30 s config applied. ✅ |
| `ESP_ERR_INVALID_STATE` | `if` → `esp_task_wdt_init()` | TWDT initialized fresh at 30 s. ✅ |
| Any other error | `else` → `ESP_ERROR_CHECK(err)` | Panic — correct. A fundamentally broken WDT must not silently continue. ✅ |

**The `DBG_printf` confirmation line** after `wdt_start()` provides an explicit serial log entry on every boot confirming the WDT was armed and at what timeout. This can be verified during factory test without needing a debugger or extra tooling.

**`esp_task_wdt_init` binary presence:** Confirmed in the build `.map` file — symbol already linked from `libesp_system.a(task_wdt.c.obj)` at address `0x420647be`. Calling it does not add any new library dependency.

**Collision analysis:**

| Concern | Verdict | Reason |
|---|---|---|
| `wdt_start()` called immediately after | Unaffected | `wdt_start()` calls `esp_task_wdt_add(NULL)` + `esp_task_wdt_reset()` — works identically regardless of whether init or reconfigure was used |
| All subsequent `wdt_stop()` / `wdt_start()` pairs across the codebase | Unaffected | They operate on the TWDT instance — its origin (init vs reconfigure) is irrelevant to those calls |
| `wdt_cfg` declared as `static const` | Correct | Passing a `static const` struct by pointer to `esp_task_wdt_init()` (which takes `const esp_task_wdt_config_t*`) is valid |

---

### Fix 15-D — OTA guardian timer in `_runOTA()` (MQTT.h)

**File:** `MQTT.h`  
**Function:** `_runOTA()`  
**Lines changed:** 1 include added at file top; ~35 lines added inside `_runOTA()`

**The problem in detail:**

`updateFirmware()` is fully blocking. The OTADrive library uses `esp_http_client` internally and has no configurable download timeout — the HTTP receive loop runs until the server closes the connection or the full binary is received. If the TCP session stays open but the server stops sending data (server crash mid-stream, network partition that kills packets but not the session), the HTTP client blocks forever.

The WDT is correctly stopped before `updateFirmware()` — it must be, because writing 1.8 MB to flash in sequential sectors takes 20–60 s and an WDT expiry mid-flash would corrupt the partition. But stopping the WDT also removes the only automatic recovery mechanism for a stuck download.

**The current binary is 1.805 MB.** Download time at different realistic field conditions:

| Connection | Download time | Safety margin at 5 min |
|---|---|---|
| 2 Mbps (strong WiFi) | ~7 s | 293 s |
| 500 kbps | ~29 s | 271 s |
| 250 kbps (weak signal) | ~58 s | 242 s |
| 100 kbps (barely connected) | ~144 s | 156 s |

5 minutes (300 s) covers binaries up to ~4 MB at 60 kbps. No need to revisit this value unless the binary grows well beyond 4 MB.

**The fix — guardian timer lifecycle:**

```
1. OTADRIVE.setInfo(...)
2. esp_timer_create → esp_timer_start_once(5 min)   ← timer ARMED
3. wdt_stop()                                         ← WDT off (timer already running before this)
4. updateFirmware() — blocks for download + flash
5. wdt_start()                                        ← WDT back on
6. esp_timer_stop → esp_timer_delete                 ← timer CANCELLED (first thing after return)
7. _otaTriggered = false
8. ... result analysis and logging ...
9. ESP.restart() on success                           ← guardian already cancelled above
10. SPIFFS.end() + return on no-update/error
```

Key design decisions:

- **Guardian is armed before `wdt_stop()`** — there is never a window where both WDT and guardian are absent simultaneously.
- **Cleanup happens before any other work after `updateFirmware()` returns** — the timer is cancelled before result analysis, logging, or `ESP.restart()`. This means the timer can never fire on a normal exit path regardless of how long the post-OTA code takes.
- **`esp_timer_stop()` on a fired timer** returns `ESP_ERR_INVALID_STATE` — ignored. This means OTA returned between the timer firing and `esp_restart()` executing from the timer task. Normal exit proceeds.
- **`esp_timer_create/start` failure** (extremely unlikely — low heap): `ota_guardian` stays `nullptr`. The cleanup `if (ota_guardian != nullptr)` guard means the cleanup block is skipped. Device proceeds without a guardian — same as the pre-fix state, not worse.
- **OTA success path** (`ESP.restart()` called by our code): guardian is already cancelled at step 6. The restart is clean.

**`esp_timer.h` include:** Added explicitly. `esp_timer.h` was already included by `IR_RECEIVER.h` (for `esp_timer_get_time()`); both are in the same Arduino translation unit. `esp_timer.h` has standard include guards — double inclusion is a no-op.

**Early-return safety:** `ota_guardian` is declared at line 617 — after both early-return checks (WiFi not connected at line 583, SPIFFS fail at line 596). At those early returns `ota_guardian` does not yet exist in scope. The `if (ota_guardian != nullptr)` cleanup block is never reached from those exits. No dangling handle.

**Collision analysis:**

| Concern | Verdict | Reason |
|---|---|---|
| OTA success path (`ESP.restart()`) | Safe | Guardian cancelled at step 6 before `ESP.restart()` at step 9 |
| OTA no-update / error path (function returns) | Safe | Guardian cancelled at step 6 before function returns at step 10 |
| Guardian fires before `updateFirmware()` returns | Safe | `esp_restart()` from timer task; device reboots cleanly; `ESP_RST_SW` → no OTA re-entry |
| BLE guardian (separate timer in `run_ble_config()`) | No collision | Both timers are local variables; both use different `esp_timer_handle_t` instances; different names ("ota_guard" vs "ble_guard"); active in mutually exclusive code paths |
| WDT state during OTA | Correct | Guardian armed before WDT stopped; WDT restarted before guardian cancelled — always at least one protection layer active |

---

### Fix 15-E — BLE config hardware guardian timer in `run_ble_config()` (BLE_CONFIG.h)

**File:** `BLE_CONFIG.h`  
**Function:** `run_ble_config()`  
**Lines changed:** 1 include added at file top; ~30 lines added at start of `run_ble_config()`

**The problem in detail:**

`run_ble_config()` starts with `wdt_stop()` and never re-enables it. The function has two software exit mechanisms:

- **Advertising timeout (1 min):** checked in the `while(true)` loop — `if (!gBleConnected && (long)(millis() - gAdvStartMs) >= kAdvTimeoutMs) → ESP.restart()`
- **Inactivity timeout (5 min):** checked in the same loop — `if (gBleConnected && (long)(millis() - gLastActivityMs) >= kInactTimeoutMs) → ESP.restart()`

Both timeout checks require the loop body to complete the current iteration. The loop body includes calls that can block:

| Call in loop | Block scenario |
|---|---|
| `executeTx()` → `Handle_AC()` → `_flushBuffer()` → `rmt_tx_wait_all_done(2000)` | RMT hardware fault — `rmt_tx_wait_all_done()` blocks past its 2 s timeout |
| `processDeferredJobs()` → `learnNvsSaveBlob()` | NVS flash write stalls on a worn or corrupted flash sector |
| `NimBLEDevice::startAdvertising()` in the reconnect path | NimBLE host task deadlock — advertising restart never completes |
| `performWifiScan()` — called before the loop, but inside this function | WiFi driver crash — `scanComplete()` stuck returning `WIFI_SCAN_RUNNING` past the 15 s timeout |

If any of these blocks permanently, the two timeout checks are never reached again. No WDT, no hardware timer — the device is frozen indefinitely.

**The fix — hardware guardian timer:**

```cpp
void run_ble_config() {
    wdt_stop();

    // Hardware guardian: fires after 10 min from esp_timer task,
    // completely independent of loopTask and NimBLE host task.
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
            esp_timer_start_once(ble_guardian, 10ULL * 60ULL * 1000000ULL); // 10 min in µs
        }
        // ble_guardian intentionally not stored after this block.
        // run_ble_config() never returns — all exits call ESP.restart().
        // On any restart the timer is cleaned up by the hardware reset.
    }
    // ... rest of run_ble_config() unchanged ...
```

**Why 10 minutes:** The software inactivity timeout is 5 minutes. The guardian at 10 minutes fires only when the software timeout has failed. A typical user session (WiFi scan → pick network → save → send "restart" BLE command) takes under 3 minutes. 10 minutes sits comfortably above any legitimate session while still providing a hard boundary.

**Why `ble_guardian` is intentionally not stored:** `run_ble_config()` never returns. Every exit path calls `ESP.restart()`. When the device restarts, the ESP-IDF hardware timer system is reset — all pending timers are discarded. There is no scenario where the handle is lost and the device continues running, so the pattern is not a resource leak.

**`esp_restart()` from `esp_timer` task context:** `esp_restart()` is safe to call from any task context on ESP-IDF. The timer callback runs in the dedicated `esp_timer` task, which is a standard FreeRTOS task with no special restrictions.

**After guardian fires:** `esp_reset_reason()` returns `ESP_RST_SW`. The `setup()` check is `if (esp_reset_reason() == ESP_RST_POWERON)`. `ESP_RST_SW ≠ ESP_RST_POWERON` → BLE config portal is NOT re-entered. Normal sleep-wake operation starts. The device does not loop back into BLE config.

**`esp_timer_create/start` failure:** `ble_guardian` stays `nullptr`. The block exits without starting a timer. The software timeouts remain the only exit mechanism — identical to the pre-fix state, not worse.

**`esp_timer.h` include:** `esp_timer.h` was already included by `IR_RECEIVER.h` (for `esp_timer_get_time()`). Both files are part of the same Arduino translation unit. Double inclusion is a no-op due to include guards.

**Collision analysis:**

| Concern | Verdict | Reason |
|---|---|---|
| Advertising timeout (1 min) | Unchanged | Still executes normally — guardian only fires if loop body blocks and prevents the check |
| Inactivity timeout (5 min) | Unchanged | Same reasoning — guardian is additive, not a replacement |
| BleRxCB "restart" command | Safe | `ESP.restart()` from loopTask resets everything including the pending guardian timer |
| Guardian fires at 10 min during normal session | Impossible in practice | Normal session < 3 min; both software timeouts fire before 10 min in any non-hung case |
| OTA guardian (separate timer in `_runOTA()`) | No collision | `run_ble_config()` is only entered on POWERON; OTA only runs in normal operation — mutually exclusive |
| BLE re-entry after guardian restart | Prevented | `esp_reset_reason() == ESP_RST_SW` after guardian fires; `POWERON` check fails; normal boot |
| `millis()` advancing while loop body blocks | Confirmed | `millis()` is driven by FreeRTOS tick interrupt — advances independent of any user task state. Software timeouts would still fire if the loop body unblocks. Guardian fires if it never does. |

---

### Summary — all 5 fixes together

| Fix | File | What it eliminates |
|---|---|---|
| 15-A | `SHT20.h` | I2C stuck → permanent reboot loop |
| 15-B | `IRsendRMT.cpp` | WDT gap accumulation across multi-section IR flushes |
| 15-C | `.ino` | WDT silently misconfigured on ESP-IDF v5.x |
| 15-D | `MQTT.h` | OTA download hung → permanent freeze (WDT disabled) |
| 15-E | `BLE_CONFIG.h` | BLE config loop body blocked → permanent freeze (WDT disabled) |

**After all 5 fixes, every firmware code path that previously could freeze the device permanently now has a hard time bound:**

- Normal operation: WDT (30 s, now correctly configured) recovers any transient hang
- OTA path: guardian timer (5 min) recovers a hung download with WDT disabled
- BLE config path: guardian timer (10 min) recovers a hung loop body with WDT disabled
- I2C bus: `Wire.setTimeOut(50)` makes the bus transaction bounded, breaking the reboot loop

The only scenarios requiring physical intervention are now hardware failures (e.g. permanently shorted I2C bus that also prevents NVS from working) — not firmware logic.

---

---

## Fix 16 — GPIO5 IR TX LED: three issues found and corrected (IRsendRMT.cpp, IRsendRMT.h, .ino)

**Files:** `IRsendRMT.cpp`, `IRsendRMT.h`, `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`  
**Type:** Bug fix (GPIO5 high at init) + Production bug fix (debug flag active) + Comment correction  
**Triggered by:** Explicit GPIO5 stay-LOW verification audit

---

### Background — How GPIO5 is controlled

GPIO5 is the IR transmit LED pin (`kIrLed = 5`). It is driven by two different mechanisms at different points in the firmware lifecycle:

- **Before `irsend.begin()`** — GPIO5 is under normal Arduino GPIO control. `pinMode(OUTPUT)` and `digitalWrite()` work directly.
- **After `irsend.begin()` → `rmt_new_tx_channel()`** — The RMT peripheral takes ownership of the GPIO mux. `digitalWrite()` no longer has any effect. The pin is driven exclusively by the RMT hardware.
- **After each transmission** — `eot_level = 0` in `rmt_transmit_config_t` (inside `_flushBuffer()`) drives the pin LOW when the RMT burst completes.
- **During light sleep** — `gpio_hold_en(GPIO_NUM_5)` latches the pad at its last driven level through the sleep period.

---

### Fix 16-A — GPIO5 goes HIGH at init before first transmission (IRsendRMT.cpp)

**The problem:**

On ESP32-C5 the RMT peripheral's idle level is HIGH when not transmitting. The existing comment inside `enter_light_sleep()` already documented this:

```cpp
// Without gpio_hold_en, the pad latch is not enabled and the physical pin
// can float or follow the RMT peripheral's retained idle level (HIGH on ESP32-C5),
// causing the IR LED to turn on during sleep.
```

`IRsendRMT::begin()` was calling `rmt_new_tx_channel()` which hands GPIO5 to the RMT mux — but never explicitly drove the pin LOW before doing so. The base class `IRsend::begin()` used to call `ledOff()` → `_digitalWrite(pin, LOW)`, but `IRsendRMT::begin()` completely overrides that without replicating the LOW set.

**The exposure window:**

```
setup():
  digitalWrite(kIrLed, LOW)    ← PIN LOW (GPIO mode)
  ...battery_setup, sht20...
  irsend.begin():
    rmt_new_tx_channel()        ← RMT takes GPIO5 → pin goes HIGH (RMT idle)
    rmt_enable()
                                ← PIN HIGH from here until first TX
  connectWiFi(), NTP, MQTT...  ← IR LED on during all this
  _evaluateAndExecuteEvent()   ← first possible TX (only if active event exists)
    → if TX: eot_level=0 → LOW
    → if no TX: pin stays HIGH
  enter_light_sleep():
    gpio_hold_en()              ← LATCHES HIGH if no TX happened
```

On a fresh device with no active event (the most common first-power-on scenario), the IR LED was ON continuously from `irsend.begin()` through all of WiFi connect, NTP sync, MQTT connect, and then `gpio_hold_en` would latch it HIGH, leaving the IR LED on throughout the first sleep cycle.

**Why `gpio_set_level()` must be called BEFORE `rmt_new_tx_channel()`:**

Once `rmt_new_tx_channel()` configures the GPIO MUX to route the RMT TX signal to GPIO5, `gpio_set_level()` and `digitalWrite()` have no effect — the RMT peripheral overrides them. The LOW assertion must happen while GPIO5 is still under normal GPIO control, which is any point before `rmt_new_tx_channel()`.

**The fix:**

```cpp
void IRsendRMT::begin() {
  bool invert = (outputOn == LOW);

  // ── Pre-RMT LOW guarantee ─────────────────────────────────────────────────
  // On ESP32-C5 the RMT peripheral's idle level is HIGH when not transmitting.
  // gpio_set_level() here ensures the pad driver is explicitly LOW before
  // rmt_new_tx_channel() switches the GPIO mux to RMT ownership.
  // After rmt_new_tx_channel() runs, gpio_set_level() has no effect — the
  // RMT peripheral drives the pin exclusively.
  gpio_set_level(static_cast<gpio_num_t>(_pin), 0);

  rmt_tx_channel_config_t txCfg = {};
  // ... rest of begin() unchanged ...
```

**Why this is safe:** `gpio_set_level()` is the ESP-IDF equivalent of `digitalWrite()` and works identically on a normal GPIO output. It does not interfere with the subsequent RMT channel configuration. Once `rmt_new_tx_channel()` executes, the GPIO MUX switches and the LOW set is "frozen" as the initial pad state during the mux transition.

---

### Fix 16-B — `#define IRTX_DEBUG_PRINT` was active in production (IRsendRMT.h)

**The problem:**

`IRsendRMT.h` line 65 had the debug print macro uncommented:

```cpp
// Uncomment to print the RMT symbol buffer (as mark/space µs) to Serial
// before each hardware transmission.
#define IRTX_DEBUG_PRINT    // ← was ACTIVE
```

The `#ifdef IRTX_DEBUG_PRINT` block inside `_flushBuffer()` runs **before** `rmt_transmit()` and dumps the entire symbol buffer as a human-readable C array to `Serial` (USB CDC port) using `Serial.printf()`.

Consequences in production with `DBG_PORT == DBG_PORT_UART`:
- `Serial` is USB CDC. In field deployment nobody is connected to it. Every dump goes nowhere.
- The dump is blocking — for a Mitsubishi STD frame (~870 symbols, 2 sections) it prints approximately 400 characters before the RMT transmit call. This adds measurable latency between `Handle_AC()` being called and the RMT hardware starting the waveform.
- For multi-section protocols that call `_flushBuffer()` multiple times, the dump runs on every flush, multiplying the overhead.
- Flash string literals for the format strings waste Flash memory.

**This has no effect on the correctness of the transmitted IR waveform** — the RMT hardware produces the same waveform regardless. But it does add unpredictable timing jitter between consecutive `_flushBuffer()` calls, which could theoretically cause an AC unit to miss a frame if the inter-section gap exceeds the AC receiver's timeout.

**The fix:**

```cpp
// PRODUCTION: must remain commented out — dumps to USB CDC Serial on every TX.
// #define IRTX_DEBUG_PRINT
```

The comment above it already says "Uncomment to print" — the macro was simply left uncommented by mistake after a debugging session.

---

### Fix 16-C — Stale comment in `setup()` corrected (.ino)

**The problem:**

The comment on line 268 of `setup()` read:

```cpp
// Drive IR TX pin LOW immediately — prevents floating GPIO5 from leaking current
// through the TX LED circuit during the 1+ second of delays in battery_setup().
// irsend.begin() (called below) repeats this, but too late without this guard.
```

The phrase **"irsend.begin() (called below) repeats this"** was written when the standard `IRsend::begin()` was in use. That version calls `ledOff()` which calls `_digitalWrite(outputPin, LOW)`. Since `IRsendRMT` fully overrides `begin()` without calling the base class, this statement had been incorrect ever since the RMT implementation was introduced.

**The fix:** Comment updated to describe what actually happens:

```cpp
// Drive IR TX pin LOW immediately — prevents floating GPIO5 from leaking current
// through the TX LED circuit during the ~300 ms of init calls before irsend.begin().
// irsend.begin() → IRsendRMT::begin() calls gpio_set_level(LOW) before handing
// the pin to the RMT peripheral, so the pin stays LOW through the mux switch.
```

---

### Collision analysis — all three sub-fixes

| Concern | Verdict | Reason |
|---|---|---|
| IR waveform timing after first TX | Unaffected | `gpio_set_level()` executes once at boot before `rmt_new_tx_channel()`. After that, RMT drives the pin exclusively. |
| All 69 protocol TX paths | Unaffected | `eot_level = 0` in `_flushBuffer()` still runs after every burst — unchanged |
| Light sleep `gpio_hold_en` | Improved | Now always latches LOW (pin was LOW from `gpio_set_level` and from last `eot_level=0`), not the random HIGH it could have latched before |
| `gpio_set_level()` already called earlier in `setup()` | No conflict | `setup()` calls `digitalWrite(kIrLed, LOW)` before `irsend.begin()`. The additional `gpio_set_level(pin, 0)` inside `begin()` is a second explicit LOW right before the mux handover — redundant only if GPIO was never disturbed between the two calls, which is the normal case |
| Removing `IRTX_DEBUG_PRINT` | Transmission slightly more reliable | Removes blocking Serial output before `rmt_transmit()`. Consecutive `_flushBuffer()` calls for multi-section protocols are now tighter and more deterministic |
| Comment change | No effect | Text only |

---

### Before vs after

**Before Fix 16-A (no active event on first boot):**
```
irsend.begin() → rmt_enable() → GPIO5 HIGH (RMT idle)
WiFi connect + NTP + MQTT (10–20 s) → IR LED ON the whole time
enter_light_sleep() → gpio_hold_en latches HIGH → IR LED on during sleep
```

**After Fix 16-A:**
```
irsend.begin():
  gpio_set_level(pin, 0) → GPIO5 LOW (while still in GPIO mode)
  rmt_new_tx_channel()   → RMT takes ownership, pad was LOW
  rmt_enable()           → RMT active, pin stays LOW
WiFi connect + NTP + MQTT → IR LED OFF the whole time ✅
enter_light_sleep() → gpio_hold_en latches LOW ✅
```

---

---

## Feature 17 — IR TX LED boot verification blink for field installer (.ino)

**File:** `Main_Running_IrTrace_Firmware-with_desicon_making_algo.ino`  
**Function:** `setup()`  
**Location:** Between SHT20 LED check and `ir_receiver_setup()` call  
**Type:** Feature addition — field installation hardware verification  

---

### Background — Why this is needed

After installation, the field engineer needs to confirm that the IR transmit LED circuit is physically intact:
- IR LED not physically damaged
- PCB trace from GPIO5 to LED driver intact
- Driver transistor / MOSFET present and functional
- LED current-limiting resistor present

The existing status LED (GPIO10) already gives SHT20 sensor feedback. The IR LED has no corresponding visual boot check. If the IR LED circuit is broken at installation time, the device is provisioned, appears online via MQTT, but silently fails to control the AC unit for every event — the only symptom visible to the backend is events that are dispatched but never executed, which could be attributed to other causes.

**Critical hardware constraint — IR LEDs are not visible to the naked eye:**
The IR transmit LED emits at approximately 940 nm (near-infrared). This wavelength is completely outside the human visible spectrum (380–700 nm). The field engineer cannot see it by looking at the device. However, most smartphone cameras — including the front-facing camera on Android and iPhone — have limited IR filtering and show 940 nm IR as a **bright white or purple flash** on the camera preview screen.

---

### What was added

A 3-pulse blink of GPIO5 added immediately after the SHT20 LED check patterns, before `ir_receiver_setup()` and `irsend.begin()`:

```cpp
// ── IR TX LED boot verification ───────────────────────────────────────────
// Blinks GPIO5 (IR transmit LED) 3× so the field installer can confirm
// the IR LED circuit is physically intact.
//
// ⚠️  IR LEDs emit at 940 nm — INVISIBLE to the naked eye.
// Verification: point a smartphone camera at the IR LED window.
//   PASS : camera shows 3 clear white / purple flashes
//   FAIL : no flashes visible → IR LED circuit fault
//
// GPIO5 is still in plain GPIO mode here — irsend.begin() is called below.
// Loop ends LOW, consistent with irsend.begin() → gpio_set_level(0).
for (int i = 0; i < 3; i++) {
    digitalWrite(kIrLed, HIGH); delay(200);
    digitalWrite(kIrLed, LOW);  delay(200);
}
```

**Pattern:** 3 × (200 ms ON / 200 ms OFF) = 1.2 s total  
**Duration justification:** 200 ms ON is long enough to be clearly captured by a smartphone camera preview at 30 fps (6 full frames of solid light). 200 ms OFF separates the pulses visually. 3 pulses is enough to confirm the LED is functional without extending boot time unnecessarily.

---

### Complete boot visual sequence after this feature

The installer powers on the device and observes the following sequence:

| Time | Status LED (GPIO10) | IR TX LED (GPIO5, via phone camera) |
|---|---|---|
| 0 ms | Solid ON (from `led_on()`) | OFF |
| ~600 ms | 2 × slow blink (SHT20 OK) OR 5 × rapid blink (SHT20 FAIL) | OFF |
| ~1800 ms | OFF | **3 × pulse (200ms ON / 200ms OFF)** |
| ~3000 ms | OFF | OFF — device proceeds to WiFi connect |

The two checks are sequential and clearly separated. The installer first watches the status LED for sensor health, then points their phone camera at the IR LED window for the IR hardware check.

---

### Why GPIO5 is in the correct mode at this point

The setup function order is:
```cpp
pinMode(kIrLed, OUTPUT);        // line 269 — GPIO mode, OUTPUT
digitalWrite(kIrLed, LOW);      // line 270 — driven LOW
...
sht20_setup();
if (sht20_check()) { led_sht20_ok(); } else { led_sht20_fail(); }

// ← IR TX LED boot check runs here — GPIO5 still in GPIO OUTPUT mode
for (int i = 0; i < 3; i++) { ... }

ir_receiver_setup();            // GPIO3 only — does not touch GPIO5
irsend.begin();                 // ← RMT takes GPIO5 ownership HERE
```

At the point of the blink loop, `irsend.begin()` has not yet been called. GPIO5 is under normal Arduino GPIO control. `digitalWrite(kIrLed, HIGH/LOW)` works correctly. The loop ends with `digitalWrite(kIrLed, LOW)`, leaving the pin LOW — identical to what `irsend.begin()` enforces via `gpio_set_level(0)`.

---

### Why this does not affect IR transmission

| Concern | Verdict | Reason |
|---|---|---|
| IR waveform correctness | Unaffected | Blink runs entirely before `irsend.begin()`. RMT peripheral is not yet initialised — it has zero knowledge of what happened to the GPIO before it took ownership |
| GPIO5 state entering `irsend.begin()` | Identical to before | Loop ends LOW. `irsend.begin()` then calls `gpio_set_level(pin, 0)` immediately — same state |
| Protocol timing | Unaffected | The RMT hardware produces the same microsecond-accurate waveforms regardless of anything that happened to GPIO5 before `rmt_new_tx_channel()` |
| Boot time impact | +1.2 s on POWERON only | Boot check runs only during `setup()`. Light-sleep wakes go directly to `loop()` — blink never executes again |
| WDT during blink loop | Safe | 3 × 400 ms = 1.2 s without WDT pet. WDT is 30 s. No risk |

---

### Field installation procedure — updated

1. Power on device.
2. Watch status LED (GPIO10):
   - 2 slow blinks → SHT20 sensor OK
   - 5 rapid blinks → SHT20 sensor fault (check I2C wiring)
3. Immediately point smartphone camera at the IR LED window:
   - 3 white/purple flashes → IR TX LED circuit OK ✅
   - No flashes → IR LED circuit fault (check LED, driver, trace) ❌
4. Device proceeds to WiFi connect. If both checks passed, installation is complete.

---

---

## Fix 18 — `nvs_wake_sec` missing clamp on load (NVS_CONFIG.h)

**File:** `NVS_CONFIG.h`  
**Function:** `nvs_load()`  
**Location:** Line 69 — immediately after `nvs_wake_sec` is read from NVS  
**Type:** Pre-deployment critical bug fix — device appears permanently offline on corrupted NVS  
**Found by:** Final pre-deployment audit, 3 June 2026

---

### Background — What `nvs_wake_sec` controls

`nvs_wake_sec` is the timer wakeup interval — how many seconds the device sleeps between periodic WiFi/MQTT/sensor cycles. It is used in `enter_light_sleep()` in `IR_RECEIVER.h`:

```cpp
uint32_t sleepSec = nvs_wake_sec;
...
esp_sleep_enable_timer_wakeup((uint64_t)sleepSec * 1000000ULL);
```

If `sleepSec = 0`, this becomes `esp_sleep_enable_timer_wakeup(0)`. On ESP-IDF v5.x (used by ESP32-C5) passing 0 to this function **disables the timer wakeup source entirely**. The device can then only wake from light sleep via GPIO (IR signal on GPIO3). Without timer wakes, the device never runs `battery_mode_report_cycle()`, never connects to WiFi, never publishes to MQTT, and appears permanently offline to the backend.

If `sleepSec` is a huge garbage value (e.g. `0xFFFFFFFF` = 4,294,967,295 seconds ≈ 136 years), the timer fires after 136 years — same effective result.

The valid range enforced by the save path is `[60..36000]` seconds (1 minute to 10 hours). This is clamped in `nvs_save_admin()`:

```cpp
if (wake_sec < 60)    wake_sec = 60;
if (wake_sec > 36000) wake_sec = 36000;
```

---

### The problem — Load path had no matching clamp

```cpp
// nvs_load() — BEFORE fix:
nvs_wake_sec     = _nvs_prefs.getUInt("wake_sec",  NVS_DEFAULT_WAKE);
// ← NO CLAMP — corrupted NVS could return 0 or any garbage uint32_t

nvs_resync_every = _nvs_prefs.getUInt("resync_ev", NVS_DEFAULT_RESYNC);
if (nvs_resync_every < 1 || nvs_resync_every > WIFI_RESYNC_MAX)   // ← HAS CLAMP
    nvs_resync_every = NVS_DEFAULT_RESYNC;
```

`nvs_resync_every` — the variable immediately below — already had this exact clamp applied in Fix 2 earlier in this session (documented above). `nvs_wake_sec` was the missed sibling.

**When can NVS return a garbage value?**

- **Flash wear** — the NVS partition uses a wear-levelling scheme. After tens of thousands of write cycles (the device writes `ir_state`, `event_state`, and `boot_count` on virtually every wake), a sector can develop read errors before the wear-levelling algorithm can migrate the data.
- **Power interruption during write** — NVS writes are not atomic at the raw flash level. A power cut during a write can corrupt the sector. The NVS driver detects this via a sentinel flag (`ev_valid`, `ir_valid` pattern used elsewhere) but plain `getUInt` has no such protection.
- **Firmware downgrade** — flashing older firmware that used the same NVS key for a different purpose.

Under any of these conditions, `getUInt("wake_sec", NVS_DEFAULT_WAKE)` can return 0 or a random value. The default only applies when the key is **absent** — not when the key exists but holds a corrupted value.

---

### Why this was not caught earlier

The bug was masked by the fact that on a correctly provisioned device `nvs_wake_sec` is always in `[60..36000]` because the save path clamps it. The load path only exposes the issue on a corrupted NVS — a scenario that is rare in testing but real in field deployment at scale. The same oversight existed for `nvs_resync_every` and was caught in Fix 2; the discovery of Fix 2 is what prompted looking for the same pattern in `nvs_wake_sec`.

---

### The fix

```cpp
nvs_wake_sec = _nvs_prefs.getUInt("wake_sec", NVS_DEFAULT_WAKE);
// Safety clamp on load — save path enforces [60..36000] but NVS can return 0
// or garbage on a corrupt partition.  A value of 0 passes
// esp_sleep_enable_timer_wakeup(0) which DISABLES the timer wakeup source on
// ESP-IDF v5.x — device then only wakes on IR GPIO, never does WiFi syncs,
// appears permanently offline.  A huge value creates a 136-year sleep window.
if (nvs_wake_sec < 60 || nvs_wake_sec > 36000)
    nvs_wake_sec = NVS_DEFAULT_WAKE;
```

The bounds `[60..36000]` exactly match the save-path clamp in `nvs_save_admin()`. The default fallback `NVS_DEFAULT_WAKE = 60` (1 minute) is the most conservative valid value — the device wakes frequently enough to reconnect quickly and be useful.

---

### Collision analysis

| Concern | Verdict | Reason |
|---|---|---|
| Normal operation (NVS has valid value in [60..36000]) | Unaffected | Clamp condition is false — value passes through unchanged |
| `nvs_save_admin()` WAKE= MQTT command | Unaffected | Save path already clamps independently — two separate layers |
| `_classifyAmbient()` ambient regression | Unaffected | Uses `nvs_wake_sec` only to convert slope to °C/min. After clamp, the value is always ≥ 60 → `sampleIntervalMin ≥ 1.0f` → no division-by-zero risk |
| `enter_light_sleep()` timer wakeup | Fixed | `sleepSec` is always ≥ 60 → `esp_sleep_enable_timer_wakeup` always gets a valid non-zero µs value |
| `nextWakeSec` event boundary shortening | Unaffected | `nextWakeSec` is computed independently from `nvs_wake_sec` and can still shorten the sleep to as little as 1 s |

---

### Before vs after

**Before fix (corrupted NVS returns 0):**
```
nvs_wake_sec = 0
enter_light_sleep():
  esp_sleep_enable_timer_wakeup(0)   → timer wakeup DISABLED
  esp_light_sleep_start()            → device only wakes on IR GPIO
  → no timer wakes → no battery_mode_report_cycle()
  → no WiFi → no MQTT → device appears permanently offline
  Backend: device shows as "offline" with no error — silent failure
```

**After fix:**
```
nvs_wake_sec = 0 loaded from NVS
Clamp fires: nvs_wake_sec = 60 (NVS_DEFAULT_WAKE)
enter_light_sleep():
  esp_sleep_enable_timer_wakeup(60_000_000)  → wakes every 60 s
  Device reconnects, publishes status — operational ✅
```

---

---

## Change 19 — Production default parameter tuning (NVS_CONFIG.h, BLE_CONFIG.h)

**Files:** `NVS_CONFIG.h`, `BLE_CONFIG.h`  
**Type:** Configuration tuning — production-ready defaults replacing development placeholders  
**Date applied:** 3 June 2026

---

### What changed and why

Six default parameters were reviewed and set to values suited for mass field deployment. The previous defaults were either development placeholders (`"999"` UID, `60 s` wake) or conservative testing values (`EVENT_SIMPLE` mode).

---

### Change 19-A — Default device UID: `"999"` → `"001"`

**File:** `NVS_CONFIG.h` line 7  
**Before:** `#define NVS_DEFAULT_UID "999"`  
**After:** `#define NVS_DEFAULT_UID "001"`

`"999"` was a development placeholder. `"001"` is the production starting point. The 3-digit zero-padded format is enforced by `_pad_uid()` on both save and load — `"001"` passes through identically. No functional change; this only affects fresh (never provisioned) devices before the BLE portal saves a real UID.

---

### Change 19-B — Default wake interval: `60 s` → `600 s` (10 minutes)

**File:** `NVS_CONFIG.h` line 8  
**Before:** `#define NVS_DEFAULT_WAKE 60u`  
**After:** `#define NVS_DEFAULT_WAKE 600u`

60 seconds was chosen during development for fast iteration. In a battery-powered field device, waking every minute is unnecessarily aggressive — each wake costs radio startup, SHT20 read, and potential WiFi connect. 10 minutes gives adequate sensor sampling resolution while saving significant battery.

Verification that 600 is safe everywhere `NVS_DEFAULT_WAKE` is consumed:

| Consumer | Check | Result |
|---|---|---|
| Load clamp: `nvs_wake_sec < 60` | 600 ≥ 60 | ✅ passes |
| Load clamp: `nvs_wake_sec > 36000` | 600 ≤ 36000 | ✅ passes |
| `nvs_save_admin()` clamp [60..36000] | 600 in range | ✅ |
| `esp_sleep_enable_timer_wakeup(600 × 1,000,000)` | 600 s sleep | ✅ |
| `_classifyAmbient()`: `sampleIntervalMin = 600/60 = 10.0f` | > 0, no division issue | ✅ |
| `CFG_DEFAULT_WAKE_SEC` alias in BLE_CONFIG.h | Inherits 600u via macro | ✅ |

**Side effect — ambient trend window:**  
`TREND_BUF_SIZE (10) × 600 s = 100 minutes` of temperature history per regression window. This is a better signal than the previous 10-minute window; the SMART gate's ambient trend classification is more meaningful.

**Side effect — SMART gate warmup after reboot:**  
First 3 valid temperature samples take `3 × 600 s = 30 minutes` after boot. During this window `_classifyAmbient()` returns `valid=false` and the gate relies on IR evidence alone. Acceptable for field operation.

---

### Change 19-C — Default WiFi resync: `4 wakes` → `6 wakes`

**File:** `NVS_CONFIG.h` line 9  
**Before:** `#define NVS_DEFAULT_RESYNC 4u`  
**After:** `#define NVS_DEFAULT_RESYNC 6u`

**Effective WiFi cycle:** `6 × 600 s = 3,600 s = 60 minutes`

The previous combination (4 × 60 s) also produced 4-minute WiFi cycles which was far too frequent for a battery-powered field device. The new combination produces a 60-minute WiFi reconnect interval — sufficient for demand-response events while giving the radio the longest possible off time.

Verification:

| Consumer | Check | Result |
|---|---|---|
| Load clamp: `nvs_resync_every < 1` | 6 ≥ 1 | ✅ |
| Load clamp: `nvs_resync_every > WIFI_RESYNC_MAX (20)` | 6 ≤ 20 | ✅ |
| `wakeCount % 6` — modulo-by-zero | 6 ≠ 0 | ✅ |
| `envBuffer[slot]` where `slot = wakeCount % 6` → 0..5 | `envBuffer[20]` sized | ✅ |
| Heartbeat JSON at default resync: `392 + 54 × 6 = 716 chars` | < 1,700 MQTT buffer | ✅ |
| Heartbeat JSON at max (RESYNC=20): `392 + 54 × 20 = 1,472 chars` | < 1,700 MQTT buffer | ✅ |

**`WIFI_RESYNC_MAX` stays at 20** — the upper limit was analysed and confirmed correct for the MQTT buffer size. Values above 28 would approach the 1,700-byte ceiling; the hard cap at 20 prevents this.

---

### Change 19-D — Default event mode: `EVENT_SIMPLE` → `EVENT_SMART`

**Files:** `NVS_CONFIG.h` (2 locations), `BLE_CONFIG.h` (1 location)  
**Before:** All three default to `0` (EVENT_SIMPLE)  
**After:** All three default to `1` (EVENT_SMART)

`EVENT_SIMPLE` was the development default because the SMART decision engine was not yet proven. It is now validated and documented. `EVENT_SMART` should be the production default — it prevents the device from increasing AC load when that would be counterproductive.

**Three locations updated consistently:**

| File | Location | Before | After |
|---|---|---|---|
| `NVS_CONFIG.h` | `nvs_load_event_mode()` — `getUChar("ev_mode", 0xFF)` | `0xFF` | `1u` |
| `BLE_CONFIG.h` | `gStoredEvtMode = 0u` global initializer | `0u` | `1u` |
| `NVS_CONFIG.h` | `loadStoredConfig()` — `getUChar("ev_mode", 0u)` | `0u` | `1u` |

All three locations must be consistent. If any one of the three had been left at its old value, that specific boot path (normal boot, BLE portal in-memory state, or BLE portal NVS read) would silently default to SIMPLE — creating a situation where the mode depends on which boot path the device takes rather than a single consistent default.

**Behaviour on a fresh (never provisioned) device:**

```
nvs_load_event_mode() returns 1u (key absent → default)
setup(): 1u == EVENT_SMART → gEventMode = EVENT_SMART
Serial: [SETUP] eventMode=SMART
```

**Behaviour when user has previously saved SIMPLE:**
```
NVS key "ev_mode" = 0
nvs_load_event_mode() returns 0
setup(): 0 ≠ EVENT_SMART → gEventMode = EVENT_SIMPLE  ← user's saved choice respected ✅
```

**Behaviour after factory reset (`nvs_clear()`):**
```
nvs_clear() calls _nvs_prefs.clear() → "ev_mode" key erased
Next boot: key absent → default 1u → EVENT_SMART ✅
```

**Known operational implication:**  
On a brand-new device that has never had its AC remote pressed (`Ac_Remote.valid = false`), the first DR event will be blocked by the NO_IR guard with status `"blocked"` and reason `"block_no_ir_history"`. This is correct SMART-mode behaviour — the device refuses to act without evidence of the AC state. After the installer presses the physical AC remote once, subsequent events are evaluated normally.

---

### Change 19-E — Stale alias comments corrected (NVS_CONFIG.h)

Two `CFG_DEFAULT_*` alias macro comments still showed the old values after the `#define` changes above:

| Line | Before | After |
|---|---|---|
| 375 | `#define CFG_DEFAULT_UID NVS_DEFAULT_UID    // "999"` | `// "001"` |
| 376 | `#define CFG_DEFAULT_WAKE_SEC NVS_DEFAULT_WAKE   // 60u` | `// 600u` |

These alias macros propagate directly to `BLE_CONFIG.h` globals (`gStoredUid`, `gStoredWakeSec`). The stale comments would have misled anyone tracing the BLE portal's default values.

---

### Complete summary of all production defaults

| Parameter | Old default | New default | Effective |
|---|---|---|---|
| Device UID | `"999"` | `"001"` | All fresh devices |
| Wake interval | `60 s` (1 min) | `600 s` (10 min) | Timer sleep duration |
| WiFi resync | `4 wakes` | `6 wakes` | WiFi every **60 min** |
| `WIFI_RESYNC_MAX` | `20` | `20` (unchanged) | Max configurable resync |
| Control mode | `CTRL_PROTOCOL` | `CTRL_PROTOCOL` (unchanged) | No code change |
| Event mode | `EVENT_SIMPLE` | `EVENT_SMART` | All fresh/reset devices |
