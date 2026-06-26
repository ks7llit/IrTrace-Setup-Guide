#pragma once
// IR_DEFS.h — Shared IR timing and buffer constants
// ─────────────────────────────────────────────────────────────────────────────
// SINGLE SOURCE OF TRUTH for two constants that must be kept in sync
// across three files:
//
//   IR_RECEIVER.h  →  #define TIMEOUT_MS   IR_TIMEOUT_MS
//                     #define MAX_EDGES    IR_MAX_EDGES
//
//   IR_LEARN.h     →  kLearnFrameGapUs = (uint32_t)IR_TIMEOUT_MS * 1000UL
//                     kLearnMaxRtEdges = (uint16_t)(IR_MAX_EDGES - 1u)
//
//   BLE_CONFIG.h   →  kBleTimeout      = IR_TIMEOUT_MS   (uint8_t)
//
// Changing either constant here propagates automatically to all three files.
// Do NOT redefine these constants independently in any of those files.
//
// INCLUDE ORDER NOTE:
//   IR_LEARN.h is compiled before IR_RECEIVER.h in the .ino include chain.
//   IR_DEFS.h breaks that dependency: both files include it independently.
//   #pragma once ensures it is compiled exactly once per translation unit.
// ─────────────────────────────────────────────────────────────────────────────


// ── End-of-frame silence timeout (milliseconds) ───────────────────────────────
//
// The hardware timer fires IR_TIMEOUT_MS after the last GPIO edge to signal
// end-of-frame to the ISR.  It ALSO sets the truncation threshold used by
// learnStoreCapture() so that saved blobs are always symmetric with what the
// runtime ISR captures.
//
// This value MUST exceed the largest intra-frame silence gap across all AC
// remote protocols you intend to support in learned mode.
//
// Known worst-case intra-frame gaps (audited from IRremoteESP8266 v2.9.0):
//   DAIKIN / DAIKIN2   inter-section gaps  ≈ 25 ms and 35 ms
//   HITACHI_AC424      leader space        = 49,290 µs  (49.3 ms)  ← worst case
//
// 60 ms provides 10.7 ms of margin above HITACHI_AC424.
//
// Protocols with intra-frame gaps above 60 ms are not supported by learned
// mode — they are split into separate captures by both the BLE-mode IRrecv
// (kBleTimeout) and the runtime ISR (TIMEOUT_MS), which is acceptable for
// the target deployment (common residential AC brands).
//
// Do NOT lower below 50 ms without re-verifying HITACHI_AC424.
// Do NOT lower below 36 ms without re-verifying DAIKIN / DAIKIN2.
#define IR_TIMEOUT_MS  60


// ── ISR edge capture buffer size ──────────────────────────────────────────────
//
// MAX_EDGES and kLearnMaxRtEdges are both derived from IR_MAX_EDGES so that
// the learn-save and runtime-capture buffers are always symmetric.
//
// With IR_TIMEOUT_MS = 60 ms (above HITACHI_AC424's 49.29 ms leader space),
// the ISR captures the FULL frame for all supported protocols.  Worst-case
// edge counts (Mode A — header MARK missed during sleep-wake):
//
//   Samsung AC 168-bit              ~338 edges
//   HITACHI_AC264  264-bit          ~531 edges
//   DAIKIN312      3-section        ~643 edges
//   HITACHI_AC344  344-bit           691 edges   (2×344 + 3)
//   HITACHI_AC424  424-bit           851 edges   (2×424 + 3)  ← worst case
//
// 900 gives 49 edges of headroom above HITACHI_AC424.
//
// LEARN_MAX_RAWLEN in IR_LEARN.h must remain ≥ IR_MAX_EDGES so that the
// BLE-mode library capture buffer is never the tighter constraint.
#define IR_MAX_EDGES   900
