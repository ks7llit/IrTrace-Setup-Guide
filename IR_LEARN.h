#pragma once
// IR_LEARN.h — IR Learn Fallback for unsupported AC controllers
//
// Purpose: backup control path when the protocol library fails.
//   Case A — cannot decode the remote at all.
//   Case B — decoded, but no supported variant makes the AC respond.
//
// Constraints:
//   - TSOP38238 demodulates IR; true carrier frequency is not captured.
//     All replays use 38 kHz.  Store carrier policy, not a measured value.
//   - rawbuf[0] is time-since-last-signal (leading gap), NOT part of the frame.
//     Skip index 0; store rawbuf[1..rawlen-1] converted to µs.
//   - Two separate buffers: gLearnRamBuf (capture workflow, not yet saved)
//     and gLearnReplayBuf (loaded from saved slot for replay).
//     Replaying a different slot must NOT destroy an unsaved capture.
//   - learnSendAllStatus() cannot live here because bleSend() is defined
//     later in the .ino.  It is declared here and defined in the .ino.
//   - All NVS I/O goes through NVS_CONFIG.h helpers (irlearn partition).

#include <IRrecv.h>
#include "NVS_CONFIG.h"
#include "IR_DEFS.h"    // IR_TIMEOUT_MS, IR_MAX_EDGES — single source of truth shared with IR_RECEIVER.h and BLE_CONFIG.h

// ── Slot definitions ─────────────────────────────────────────
#define LEARN_SLOT_OFF      0
#define LEARN_SLOT_COOL_16  1
#define LEARN_SLOT_COOL_17  2
#define LEARN_SLOT_COOL_18  3
#define LEARN_SLOT_COOL_19  4
#define LEARN_SLOT_COOL_20  5
#define LEARN_SLOT_COOL_21  6
#define LEARN_SLOT_COOL_22  7
#define LEARN_SLOT_COOL_23  8
#define LEARN_SLOT_COOL_24  9
#define LEARN_SLOT_COOL_25  10
#define LEARN_SLOT_COOL_26  11
#define LEARN_SLOT_COOL_27  12
#define LEARN_SLOT_COOL_28  13
#define LEARN_SLOT_COOL_29  14
#define LEARN_SLOT_COOL_30  15
#define LEARN_NUM_SLOTS     16
#define LEARN_MAX_RAWLEN    1023  // matches kCaptureBufferSize-1 (rawbuf[0] skipped)

#define LEARN_NVS_VERSION   1
#define LEARN_CARRIER_KHZ   38   // default replay carrier — cannot measure from TSOP38238

// Threshold that mirrors the runtime hybrid edge ISR's end-of-frame timeout.
// Any duration stored by IRrecv that exceeds this value is treated as a
// frame-end boundary — NOT intra-frame data the ISR would have captured.
// learnStoreCapture() truncates the saved blob at this boundary so that
// savedLen always equals what the ISR captures at runtime, regardless of
// whether the protocol is single-burst or multi-section (e.g. DAIKIN312).
//
// Derived from IR_TIMEOUT_MS (IR_DEFS.h) — the same source that IR_RECEIVER.h
// uses for TIMEOUT_MS.  Changing IR_TIMEOUT_MS propagates to both automatically.
// Do NOT hardcode this value independently.
static const uint32_t kLearnFrameGapUs = (uint32_t)IR_TIMEOUT_MS * 1000UL;

static const char* const kLearnSlotNames[LEARN_NUM_SLOTS] = {
  "OFF",
  "COOL_16","COOL_17","COOL_18","COOL_19","COOL_20",
  "COOL_21","COOL_22","COOL_23","COOL_24","COOL_25",
  "COOL_26","COOL_27","COOL_28","COOL_29","COOL_30"
};

// NVS key per slot — short enough for Preferences (max 15 chars)
static const char* const kLearnNvsKeys[LEARN_NUM_SLOTS] = {
  "sl_off",
  "sl_c16","sl_c17","sl_c18","sl_c19","sl_c20",
  "sl_c21","sl_c22","sl_c23","sl_c24","sl_c25",
  "sl_c26","sl_c27","sl_c28","sl_c29","sl_c30"
};

// ── Control mode ─────────────────────────────────────────────
enum CtrlMode : uint8_t { CTRL_PROTOCOL = 0, CTRL_LEARNED = 1 };
CtrlMode gCtrlMode = CTRL_PROTOCOL;

// ── Event execution mode ──────────────────────────────────────
// EVENT_SIMPLE (0): fire IR unconditionally (legacy behaviour)
// EVENT_SMART  (1): run decision gate before IR TX
enum EventMode : uint8_t { EVENT_SIMPLE = 0, EVENT_SMART = 1 };
EventMode gEventMode = EVENT_SIMPLE;

// ── Slot state ───────────────────────────────────────────────
enum LearnSlotState : uint8_t {
  SLOT_EMPTY    = 0,
  SLOT_CAPTURED = 1,   // in RAM, not yet saved
  SLOT_SAVED    = 2,   // persisted to irlearn NVS
};

static LearnSlotState gSlotState[LEARN_NUM_SLOTS];
static uint8_t        gActiveLearnSlot   = 0xFF;   // slot currently in the learn workflow
static LearnSlotState gPreCaptureState   = SLOT_EMPTY; // state before capture started (for discard)
static bool           gLearnCaptureArmed = false;  // true only while waiting for first IR frame

// ── Capture buffer (RAM only — not yet saved) ─────────────────
// Stores mark/space durations in µs (rawbuf × kRawTick=2, index 0 skipped).
static uint16_t gLearnRamBuf[LEARN_MAX_RAWLEN];
static uint16_t gLearnRamLen = 0;

// ── Replay buffer (loaded from a saved slot) ──────────────────
// Separate from gLearnRamBuf so a pending capture is not clobbered.
static uint16_t gLearnReplayBuf[LEARN_MAX_RAWLEN];
static uint16_t gLearnReplayLen = 0;
static uint8_t  gLearnReplayCarrier = LEARN_CARRIER_KHZ;

// ── Slot RAM cache ────────────────────────────────────────────────────────────
// Populated once at boot by learnInit() — one NVS read per SLOT_SAVED slot.
// learnMatchSlot() reads from here instead of calling learnNvsLoadBlob() on
// every received IR frame, eliminating up to 16 × ~5 ms = 80 ms of blocking
// SPI flash I/O per user remote press during runtime IR recognition.
//
// learnSaveSlot() and learnDeleteSlot() keep the cache in sync with NVS so
// it remains valid for the entire device lifetime without re-reading flash.
//
// Memory cost: LEARN_NUM_SLOTS × LEARN_MAX_RAWLEN × 2 = 16 × 1023 × 2 = 32.7 KB (BSS).
// gLearnCacheLen[slot] == 0 means the slot has no valid cache entry (EMPTY or load failed).
static uint16_t gLearnCache[LEARN_NUM_SLOTS][LEARN_MAX_RAWLEN];
static uint16_t gLearnCacheLen[LEARN_NUM_SLOTS];  // 0 = no valid cache entry

// Forward declaration — body lives in .ino where bleSend() is visible.
void learnSendAllStatus();

// ── NVS blob layout ──────────────────────────────────────────
// Byte 0:   LEARN_NVS_VERSION
// Byte 1:   slot_id
// Byte 2:   carrier_khz (= 38)
// Byte 3:   reserved / 0
// Bytes 4-5: rawlen (little-endian uint16_t)
// Bytes 6+:  rawbuf as uint16_t array (little-endian, values in µs)
//
// Max blob: 6 + 1023×2 = 2052 bytes per slot.
// 16 slots max total: ~32 KB << 48 KB irlearn partition.

static bool learnEncodeBlob(uint8_t slotId,
                             const uint16_t* buf, uint16_t rawlen,
                             uint8_t* out, size_t* outLen) {
  const size_t blobLen = 6u + (size_t)rawlen * 2u;
  out[0] = LEARN_NVS_VERSION;
  out[1] = slotId;
  out[2] = LEARN_CARRIER_KHZ;
  out[3] = 0;
  out[4] = (uint8_t)(rawlen & 0xFF);
  out[5] = (uint8_t)(rawlen >> 8);
  memcpy(out + 6, buf, (size_t)rawlen * 2u);
  *outLen = blobLen;
  return true;
}

static bool learnDecodeBlob(const uint8_t* in, size_t inLen,
                              uint16_t* bufOut, uint16_t* rawlenOut,
                              uint8_t* carrierOut) {
  if (inLen < 6) return false;
  if (in[0] != LEARN_NVS_VERSION) return false;
  const uint16_t rawlen = (uint16_t)in[4] | ((uint16_t)in[5] << 8);
  if (rawlen == 0 || rawlen > LEARN_MAX_RAWLEN) return false;
  if (inLen < 6u + (size_t)rawlen * 2u) return false;
  *rawlenOut  = rawlen;
  *carrierOut = in[2];
  memcpy(bufOut, in + 6, (size_t)rawlen * 2u);
  return true;
}

// ── Internal cache helper ─────────────────────────────────────────────────────
// Reads one NVS blob and decodes it directly into gLearnCache[slot].
// Called from learnInit() at boot and from learnSaveSlot() when a new slot is
// persisted.  Never called at runtime during IR recognition.
//
// Static local blob keeps 2052 bytes off the call stack; re-entrancy is not a
// concern — only called from setup() or the BLE write handler, never concurrently.
static bool learnCacheSlot(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return false;
  static uint8_t blob[6u + LEARN_MAX_RAWLEN * 2u];
  const size_t n = learnNvsLoadBlob(kLearnNvsKeys[slot], blob, sizeof(blob));
  if (n < 6u || blob[1] != slot) { gLearnCacheLen[slot] = 0u; return false; }
  uint16_t rawlen  = 0u;
  uint8_t  carrier = LEARN_CARRIER_KHZ;
  if (!learnDecodeBlob(blob, n, gLearnCache[slot], &rawlen, &carrier)) {
    gLearnCacheLen[slot] = 0u;
    return false;
  }
  gLearnCacheLen[slot] = rawlen;
  return true;
}

// ── Public API ────────────────────────────────────────────────

static bool learnValidateSavedBlob(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return false;

  static uint8_t blob[6u + LEARN_MAX_RAWLEN * 2u];
  const size_t n = learnNvsLoadBlob(kLearnNvsKeys[slot], blob, sizeof(blob));
  if (n < 6 || blob[1] != slot) return false;

  uint16_t rawlen = 0;
  uint8_t carrier = LEARN_CARRIER_KHZ;
  return learnDecodeBlob(blob, n, gLearnReplayBuf, &rawlen, &carrier);
}

// Call once in setup() — scan irlearn NVS, mark valid slots as SLOT_SAVED, and
// populate gLearnCache[] so learnMatchSlot() never reads NVS during runtime.
static void learnInit() {
  memset(gLearnCacheLen, 0, sizeof(gLearnCacheLen));
  for (uint8_t i = 0; i < LEARN_NUM_SLOTS; i++) {
    if (learnNvsKeyExists(kLearnNvsKeys[i]) && learnCacheSlot(i)) {
      gSlotState[i] = SLOT_SAVED;
      DBG_printf("[LEARN] Cached slot %d (%s)  %u edges\n",
                 i, kLearnSlotNames[i], gLearnCacheLen[i]);
    } else {
      gSlotState[i]    = SLOT_EMPTY;
      gLearnCacheLen[i] = 0u;
    }
  }
  gLearnReplayLen = 0;
  DBG_println(F("[LEARN] Slot states and RAM cache loaded from NVS"));
}

static bool learnAllSlotsSaved() {
  for (uint8_t i = 0; i < LEARN_NUM_SLOTS; i++) {
    if (gSlotState[i] != SLOT_SAVED) return false;
  }
  return true;
}

// Return the slot index for a given TX job (power string + temp).
// Returns 0xFF if no matching slot.
static uint8_t learnSlotForJob(const String& power, int temp) {
  if (power == "OFF") return LEARN_SLOT_OFF;
  // "ON" or "" (temp only) → map temperature to COOL slot
  const int clamp = (temp < 16) ? 16 : (temp > 30) ? 30 : temp;
  return (uint8_t)(LEARN_SLOT_COOL_16 + (clamp - 16));
}

// Start a capture workflow for a given slot.
// Saves current state so discard can restore it.
static void learnBeginCapture(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return;
  gActiveLearnSlot = slot;
  gPreCaptureState = gSlotState[slot];
  gLearnRamLen     = 0;
  gLearnCaptureArmed = true;
  DBG_printf("[LEARN] Begin capture → slot %d (%s)\n", slot, kLearnSlotNames[slot]);
}

// Store a decoded result into gLearnRamBuf.
// rawbuf values are in half-µs ticks (kRawTick=2); multiply to get µs.
// rawbuf[0] is the leading gap — skip it.
static bool learnStoreCapture(const decode_results* r) {
  if (gActiveLearnSlot >= LEARN_NUM_SLOTS) return false;
  if (!gLearnCaptureArmed) return false;
  if (r->rawlen < 2) return false;  // nothing useful beyond the leading gap

  const uint16_t copyLen = (r->rawlen - 1u < LEARN_MAX_RAWLEN)
                           ? (uint16_t)(r->rawlen - 1u)
                           : LEARN_MAX_RAWLEN;

  for (uint16_t i = 0; i < copyLen; i++) {
    // rawbuf[i+1]: half-µs ticks → µs.  Clamp to uint16_t max before storing
    // so we never truncate via wrap-around (65535×2=131070 wraps to 65534).
    const uint32_t us = (uint32_t)r->rawbuf[i + 1u] * kRawTick;
    gLearnRamBuf[i] = (us > 65535u) ? 65535u : (uint16_t)us;
  }
  gLearnRamLen = copyLen;

  // ── Truncate at first gap > IR_TIMEOUT_MS (60 ms = kLearnFrameGapUs) ────────
  // IRrecv (used in BLE config mode) may continue recording through the silent
  // gap between two identical IR bursts and capture both bursts in one blob.
  // The runtime hybrid edge ISR ends a frame after TIMEOUT_MS (= IR_TIMEOUT_MS =
  // 60 ms) of silence and never records the gap or anything after it.
  //
  // We scan gLearnRamBuf for the first duration that exceeds kLearnFrameGapUs
  // (= IR_TIMEOUT_MS × 1000 µs = 60 000 µs) and keep only the data BEFORE that
  // entry — exactly what the ISR would have stopped at.
  //
  //   • Single burst (no gap found)    → no truncation, full frame kept.
  //   • Double / triple burst          → truncated to first burst.
  //   • Intra-frame gap > 60 ms        → truncated at the gap, consistent with ISR.
  //   • HITACHI_AC424 leader space     → 49 290 µs < 60 000 µs → NOT truncated ✓
  //
  // NOTE: The header MARK for any supported AC remote is < 10 000 µs (well below
  // 60 000 µs), so gLearnRamBuf[0] will NEVER trigger truncation here.
  for (uint16_t i = 0; i < gLearnRamLen; i++) {
    if ((uint32_t)gLearnRamBuf[i] > kLearnFrameGapUs) {
      DBG_printf("[LEARN] Gap truncation: %u→%u edges  gap@[%u]=%uµs > %ums threshold\n",
                 gLearnRamLen, i, i, (uint32_t)gLearnRamBuf[i],
                 (unsigned)IR_TIMEOUT_MS);
      gLearnRamLen = i;
      break;
    }
  }

  // ── Runtime ISR buffer symmetry clamp ────────────────────────────────────────
  // The fundamental invariant: savedLen must never exceed what the runtime ISR
  // can capture (IR_MAX_EDGES - 1 real edges; edge_buf[0] is the anchor sentinel).
  //
  // kLearnMaxRtEdges is derived from IR_MAX_EDGES (IR_DEFS.h), the same source
  // that IR_RECEIVER.h uses for MAX_EDGES.  No static_assert is needed — both
  // sides derive from the same constant and are always in sync.
  //
  // With IR_MAX_EDGES = 900 and IR_TIMEOUT_MS = 60 ms this clamp never fires for
  // any supported protocol.  Worst case: HITACHI_AC424 = 851 edges < 899.
  // It is a defensive guard for future protocol additions.
  static const uint16_t kLearnMaxRtEdges = (uint16_t)(IR_MAX_EDGES - 1u);
  if (gLearnRamLen > kLearnMaxRtEdges) {
    DBG_printf("[LEARN] RT-clamp: %u→%u edges (ISR buffer limit)\n",
               gLearnRamLen, kLearnMaxRtEdges);
    gLearnRamLen = kLearnMaxRtEdges;
  }

  // Defensive: after truncation we must have at minimum hdrMARK + hdrSPACE.
  // Fewer than 2 edges is not a decodable frame — abort capture cleanly.
  if (gLearnRamLen < 2) {
    DBG_println(F("[LEARN] Capture invalid after gap truncation — too few edges"));
    gLearnRamLen       = 0;
    gLearnCaptureArmed = false;
    return false;
  }

  gLearnCaptureArmed = false;

  gSlotState[gActiveLearnSlot] = SLOT_CAPTURED;
  DBG_printf("[LEARN] Captured %u edges for slot %d (%s) — ready to SAVE or DISCARD\n",
                gLearnRamLen, gActiveLearnSlot, kLearnSlotNames[gActiveLearnSlot]);
  return true;
}

// Load gLearnRamBuf into gLearnReplayBuf for test replay.
// Does NOT touch saved NVS data.
static bool learnPrepareTestReplay() {
  if (gActiveLearnSlot >= LEARN_NUM_SLOTS) return false;
  if (gSlotState[gActiveLearnSlot] != SLOT_CAPTURED) return false;
  if (gLearnRamLen == 0) return false;

  memcpy(gLearnReplayBuf, gLearnRamBuf, gLearnRamLen * sizeof(uint16_t));
  gLearnReplayLen     = gLearnRamLen;
  gLearnReplayCarrier = LEARN_CARRIER_KHZ;
  return true;
}

// Save the active capture (gLearnRamBuf) to irlearn NVS.
// Only call after a successful capture — state must be SLOT_CAPTURED.
static bool learnSaveSlot() {
  if (gActiveLearnSlot >= LEARN_NUM_SLOTS) return false;
  if (gSlotState[gActiveLearnSlot] != SLOT_CAPTURED) return false;
  if (gLearnRamLen == 0) return false;

  // Static: keeps 2052-byte blob off the NimBLE host task stack (4 KB limit).
  // Safe because LRN:SAVE is serialized — BLE callbacks never run concurrently.
  static uint8_t blob[6u + LEARN_MAX_RAWLEN * 2u];
  size_t blobLen = 0;
  learnEncodeBlob(gActiveLearnSlot, gLearnRamBuf, gLearnRamLen, blob, &blobLen);

  if (!learnNvsSaveBlob(kLearnNvsKeys[gActiveLearnSlot], blob, blobLen)) {
    DBG_printf("[LEARN] NVS save failed for slot %d\n", gActiveLearnSlot);
    return false;
  }
  gSlotState[gActiveLearnSlot] = SLOT_SAVED;
  gPreCaptureState             = SLOT_SAVED;  // update so discard no longer reverts
  gLearnCaptureArmed           = false;
  // Keep RAM cache in sync so learnMatchSlot() picks up the new slot immediately
  // without waiting for the next boot.  The source is gLearnRamBuf — already
  // validated and RT-clamped by learnStoreCapture() — so no re-decode is needed.
  memcpy(gLearnCache[gActiveLearnSlot], gLearnRamBuf,
         (size_t)gLearnRamLen * sizeof(uint16_t));
  gLearnCacheLen[gActiveLearnSlot] = gLearnRamLen;
  DBG_printf("[LEARN] Saved slot %d (%s)  %u µs-pairs\n",
                gActiveLearnSlot, kLearnSlotNames[gActiveLearnSlot], gLearnRamLen);
  return true;
}

// Discard the unsaved capture — restore pre-capture state.
// Does NOT erase a previously saved slot.
static void learnDiscardCapture() {
  if (gActiveLearnSlot >= LEARN_NUM_SLOTS) return;
  gSlotState[gActiveLearnSlot] = gPreCaptureState;
  gLearnRamLen     = 0;
  gActiveLearnSlot = 0xFF;
  gLearnCaptureArmed = false;
  DBG_println(F("[LEARN] Capture discarded"));
}

// Delete a saved slot from NVS and reset its state to EMPTY.
static bool learnDeleteSlot(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return false;
  const bool existed = learnNvsKeyExists(kLearnNvsKeys[slot]);
  if (existed && !learnNvsEraseKey(kLearnNvsKeys[slot])) return false;
  gSlotState[slot]    = SLOT_EMPTY;
  gLearnCacheLen[slot] = 0u;  // invalidate cache — learnMatchSlot() will skip this slot
  if (gActiveLearnSlot == slot) {
    gActiveLearnSlot = 0xFF;
    gLearnRamLen     = 0;
    gLearnCaptureArmed = false;
  }
  DBG_printf("[LEARN] Deleted slot %d (%s)\n", slot, kLearnSlotNames[slot]);
  return true;
}

// Delete every saved learned slot and reset any in-progress capture/replay RAM.
static bool learnDeleteAllSlots() {
  bool ok = true;
  for (uint8_t i = 0; i < LEARN_NUM_SLOTS; i++) {
    const bool existed = learnNvsKeyExists(kLearnNvsKeys[i]);
    if (existed && !learnNvsEraseKey(kLearnNvsKeys[i])) {
      ok = false;
    } else {
      gSlotState[i]    = SLOT_EMPTY;
      gLearnCacheLen[i] = 0u;  // clear cache entry
    }
  }
  gActiveLearnSlot = 0xFF;
  gPreCaptureState = SLOT_EMPTY;
  gLearnRamLen     = 0;
  gLearnReplayLen  = 0;
  gLearnCaptureArmed = false;
  DBG_println(F("[LEARN] Deleted all learned slots"));
  return ok;
}

// Load a saved slot into gLearnReplayBuf for playback from executeTx().
// Returns false if the slot is not saved or the NVS blob is corrupt.
static bool learnPrepareReplay(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return false;
  if (gSlotState[slot] != SLOT_SAVED) return false;

  // Static: keeps 2052-byte blob off the loop() stack and avoids VLA.
  // learnPrepareReplay() is only called from executeTx() (no re-entrancy).
  static uint8_t blob[6u + LEARN_MAX_RAWLEN * 2u];
  const size_t n = learnNvsLoadBlob(kLearnNvsKeys[slot], blob, sizeof(blob));
  if (n < 6) return false;
  if (blob[1] != slot) return false;

  uint16_t rawlen = 0;
  uint8_t  carrier = LEARN_CARRIER_KHZ;
  if (!learnDecodeBlob(blob, n, gLearnReplayBuf, &rawlen, &carrier)) {
    DBG_printf("[LEARN] Blob decode failed for slot %d\n", slot);
    return false;
  }
  gLearnReplayLen     = rawlen;
  gLearnReplayCarrier = carrier;
  return true;
}

// State string for BLE reporting
static const char* learnSlotStateStr(uint8_t slot) {
  if (slot >= LEARN_NUM_SLOTS) return "INVALID";
  switch (gSlotState[slot]) {
    case SLOT_EMPTY:    return "EMPTY";
    case SLOT_CAPTURED: return "CAPTURED";
    case SLOT_SAVED:    return "SAVED";
    default:            return "UNKNOWN";
  }
}
