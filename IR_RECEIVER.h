// this sketch is ir RX part which wakes up the controller when IR Frame recived and then decodes it,

/*
 * IR_HYBRID_SLEEP_DECODE.ino
 * ─────────────────────────────────────────────────────────────────────────────
 * WHAT THIS SKETCH DOES:
 *   Combines Sketch 1's proven light-sleep + GPIO-stabilize + edge-ISR capture
 *   with the IRremoteESP8266 library's multi-protocol decoder — giving you both
 *   low-power operation AND automatic AC protocol decoding.
 *
 * WHY A HYBRID IS NEEDED:
 *   The IRremoteESP8266 library (Sketch 2) installs its own GPIO ISR via
 *   enableIRIn(). On ESP32, waking from light sleep causes the GPIO peripheral
 *   to reinitialize, generating ~dozens of spurious 6-7µs glitch edges that
 *   fill the library's buffer with garbage before any real IR arrives.
 *   Sketch 1 solves this with: detach ISR → level-wakeup → 500µs stabilize →
 *   re-attach ISR. We keep that mechanism and feed its captured buffer to the
 *   library's decoder after each frame.
 *
 * HOW THE DECODER BRIDGE WORKS (key design decisions):
 *   1. IRrecv::decode() has an internal guard: if (params.rcvstate != kStopState)
 *      return false. The 'params' struct is a file-scope global inside
 *      namespace _IRrecv in IRrecv.cpp — NOT a class member. We forward-declare
 *      it with 'extern' so the linker can resolve it without touching the library.
 *
 *   2. We copy our converted edge_buf[] into _IRrecv::params.rawbuf[] directly,
 *      set rcvstate = kStopState, then call decode(). This takes the "direct
 *      path" in IRrecv.cpp (no save buffer), so decode() uses our data.
 *
 *   3. We do NOT call pause() before decode() because on ESP32, pause() calls
 *      gpio_intr_disable(IR_RECV_PIN) — which would kill our own capture ISR.
 *
 *   4. We do NOT call enableIRIn() at all — the library's timer and GPIO ISR
 *      are never started. The library is used purely as a decoder.
 *
 * BUFFER CONVERSION (edge_buf µs → library rawbuf half-µs ticks):
 *   edge_buf[0]   = 1 (anchor sentinel — NOT a duration, SKIP)
 *   edge_buf[1..n] = SPACE, MARK, SPACE ... in µs (measured by gpio_edge_isr)
 *
 *   rawbuf[0]    = 0                              (dummy; kStartOffset=1 skips it)
 *   rawbuf[1]    = kTeknopointHdrMark / kRawTick  (injected constant — see note)
 *   rawbuf[2]    = edge_buf[1] / kRawTick         (header SPACE ~3400µs)
 *   rawbuf[k+1]  = edge_buf[k] / kRawTick         for k = 1..(edge_count-1)
 *   rawlen       = edge_count + 1
 *
 *   NOTE: The header MARK is injected as a constant because the CPU was asleep
 *   when it started. The ISR only re-attached after the MARK ended (post-stabilize),
 *   so we never measured it. We inject the library's expected value (3600µs / 2).
 *
 *   NOTE: kRawTick = 2 — the library stores rawbuf in half-microsecond ticks.
 *   Divide all µs values by 2 when converting.
 *
 * TIMING MISMATCH WARNING:
 *   The library's kTeknopointHdrMark=3600µs / kTeknopointHdrSpace=1600µs differ
 *   from what Sketch 1's latency report measured (~1690µs / ~3400µs). If the
 *   decode returns UNKNOWN, the raw edge dump fallback is always printed. Try
 *   irrecv_manual.setTolerance(50) if UNKNOWN persists — or verify that your
 *   remote's protocol matches the library's "TEKNOPOINT" definition.
 *
 * HARDWARE:
 *   Board   : ESP32-C5
 *   IR RX   : GPIO 4 (TSOP38238 or similar — idles HIGH, IR burst → LOW)
 *   Serial  : HardwareSerial(1), TX=GPIO11, RX=GPIO12, 115200 baud
 *             (USB Serial is NOT used)
 *
 * LIBRARY:
 *   IRremoteESP8266 v2.9.0
 * ─────────────────────────────────────────────────────────────────────────────
 */

// (TEKNOPOINT compile-time guard removed — not used in production variants)

// ─────────────────────────────────────────────
// Includes — Sketch 1 system headers
// ─────────────────────────────────────────────
#include <Arduino.h>
#include <time.h>
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "rom/ets_sys.h"
#include <assert.h>

// ── Shared IR timing constants (must precede all IR headers) ─────────────────
// IR_DEFS.h defines IR_TIMEOUT_MS, from which TIMEOUT_MS and kLearnFrameGapUs
// are both derived.  Including it here enforces the sync rule at compile time.
#include "IR_DEFS.h"

// ── IRremoteESP8266 library headers ──────────────────────────────────────────
// These are used ONLY for decoding after capture — enableIRIn() is never called.
#include <IRrecv.h>
#include <IRremoteESP8266.h>
#include <IRac.h>
#include <IRtext.h>
#include <IRutils.h>
#include <ir_Tcl.h>


// ── Bridge to the library's internal capture state ───────────────────────────
// IRrecv stores its capture params as a file-scope global in namespace _IRrecv
// (IRrecv.cpp line 172: "atomic_irparams_t params;"). It is NOT a class member,
// so subclassing alone does not give access. The extern declaration below tells
// the linker to resolve the symbol from IRrecv.cpp — no library modification
// is needed. We use this to inject our converted buffer and set rcvstate before
// calling decode().
namespace _IRrecv {
    extern atomic_irparams_t params;
}
// (Teknopoint-specific threshold constants removed — now covered by kVariantRx[] table)

// ─────────────────────────────────────────────
// Application FSM states (separate from ISR capture state machine)
// ─────────────────────────────────────────────
typedef enum {
    APP_GO_SLEEP,   // window expired — resume capture and enter light sleep
    APP_AWAKE       // within 5-sec window — keep decoding arriving frames
} app_state_t;

static app_state_t app_state   = APP_GO_SLEEP;  // start by sleeping
static uint32_t    awake_since = 0;             // millis() when last frame decoded
#define AWAKE_WINDOW_MS  1000                 // stay awake 1 s after last IR frame


// ─────────────────────────────────────────────
// Hardware Configuration
// ─────────────────────────────────────────────
#define IR_RECV_PIN         GPIO_NUM_3
#define TIMEOUT_MS          IR_TIMEOUT_MS  // ms of silence → end of IR frame.
                                           // Derived from IR_DEFS.h (= 60 ms).  Do NOT redefine independently.
                                           // See IR_DEFS.h for the full justification and worst-case gap table.
#define MAX_EDGES           IR_MAX_EDGES   // ISR edge capture buffer size.
                                           // Derived from IR_DEFS.h (= 900).  Do NOT redefine independently.
                                           // Both MAX_EDGES and IR_LEARN.h::kLearnMaxRtEdges are derived from
                                           // IR_MAX_EDGES — they are always in sync without a static_assert guard.

#define TIMER_FREQ_HZ       1000000UL      // hardware timer at 1 MHz (1µs/tick)
#define GPIO_STABILIZE_US   500            // busy-wait after wake before ISR re-attach
// Periodic MQTT report interval — set at runtime from nvs_wake_sec (loaded by NVS_CONFIG.h).
// Macro kept only as a fallback; enter_light_sleep() uses nvs_wake_sec directly.


// ── Library buffer sizing ─────────────────────────────────────────────────────
// rawbuf layout: [0]=dummy + [1]=injected MARK + [2..edge_count]=real durations
// Maximum entries needed = MAX_EDGES + 1.  Allocate MAX_EDGES + 2 for one slot
// of margin.  Value tracks MAX_EDGES (= IR_MAX_EDGES from IR_DEFS.h) automatically.
#define IR_LIB_BUF_SIZE  (MAX_EDGES + 2)

// ── Decode tolerance ─────────────────────────────────────────────────────────
// Percentage applied to every mark/space comparison in the library decoders.
// Raise if frames from a valid remote are consistently missed (UNKNOWN result).
// Lower to reduce false positives when operating in electrically noisy environments.
// IRremoteESP8266 built-in default is 25. Valid range: 1–50.
#define IR_DECODE_TOLERANCE  35U

// ── Per-variant receive parameters ────────────────────────────────────────────
// All timing values in microseconds (µs).
// hdrMarkUs     : header MARK injected in Mode A (sleep-wake) — missed while CPU slept.
// protocol      : expected decode_type_t from library; UNKNOWN = accept any / skip filter.
// tolerancePct  : passed to irrecv_manual.setTolerance() before each decode (1–50).
// spaceThreshUs : space duration threshold — below = 0-bit, at/above = 1-bit (manual rescue).
//                 Computed as (kXxxZeroSpace + kXxxOneSpace) / 2 from library source.
// totalBits     : expected frame bit count for Stage 2 manual rescue; 0 = skip Stage 2.
//                 Set to 0 for variable-length, stub/raw-send, or clock-encoded protocols.
struct VariantRxParams {
    uint16_t      hdrMarkUs;
    decode_type_t protocol;
    uint8_t       tolerancePct;
    uint16_t      spaceThreshUs;
    uint16_t      totalBits;
};

// Per-variant RX parameter table
// Indexed by acVariant (0-84). Entries MUST be in the same order as the
// AC_xxx #defines in IR_TRANSMITTER.h so that kVariantRx[acVariant] always
// refers to the same protocol on both the TX and RX sides.
//
// The 9 RX-only stub entries that were previously here (DAIKIN200, DAIKIN312,
// HITACHI_AC2, HITACHI_AC3, CARRIER32/40/84/128, SANYO152) have been removed
// because they had no matching TX #define and caused an index offset that made
// every protocol from DAIKIN216 (index 12) onwards decode against the wrong
// RX parameters.  Stub protocols cannot be transmitted, so removing them from
// this shared index space costs nothing.
//
// Layout:
//   [ 0- 68] Main protocols  — one entry per AC_xxx #define in IR_TRANSMITTER.h
//   [69- 72] Reserved        — UNKNOWN / totalBits=0 (pass-through, no rescue)
//   [73- 84] Regional aliases — values copied from their base entry above
//
// Constants sourced from IRremoteESP8266 v2.9.0 library (.h and .cpp files).
// spaceThresh = (zeroSpace + oneSpace) / 2 from library source.
static const VariantRxParams kVariantRx[85] = {
    // ── Mitsubishi (0-4) ────────────────────────────────────────────────────
    // src: ir_Mitsubishi.cpp  hdr/zero/one us
    /* [ 0] AC_MITSU_STD        144-bit */ { 3400, MITSUBISHI_AC,        35,  860,  144 },
    /* [ 1] AC_MITSU_112        112-bit */ { 3450, MITSUBISHI112,        35,  820,  112 },
    /* [ 2] AC_MITSU_136        136-bit */ { 3324, MITSUBISHI136,        35,  745,  136 },
    /* [ 3] AC_MITSU_HEAVY_152  152-bit */ { 3100, MITSUBISHI_HEAVY_152, 35,  640,  152 },
    /* [ 4] AC_MITSU_HEAVY_88    88-bit */ { 3200, MITSUBISHI_HEAVY_88,  35,  690,   88 },
    // ── Daikin (5-12) ───────────────────────────────────────────────────────
    // src: ir_Daikin.h/cpp
    /* [ 5] AC_DAIKIN_STD       280-bit */ { 3650, DAIKIN,               35,  854,  280 },
    /* [ 6] AC_DAIKIN2          312-bit */ { 3500, DAIKIN2,              35,  845,  312 },
    /* [ 7] AC_DAIKIN64          64-bit */ { 4600, DAIKIN64,             35,  668,   64 },
    /* [ 8] AC_DAIKIN128        128-bit */ { 4600, DAIKIN128,            35,  668,  128 },
    /* [ 9] AC_DAIKIN152        152-bit */ { 3492, DAIKIN152,            35,  979,  152 },
    /* [10] AC_DAIKIN160        160-bit */ { 5000, DAIKIN160,            35, 1243,  160 },
    /* [11] AC_DAIKIN176        176-bit */ { 5070, DAIKIN176,            35, 1245,  176 },
    /* [12] AC_DAIKIN216        216-bit */ { 3440, DAIKIN216,            35,  875,  216 },
    // ── Fujitsu (13) ────────────────────────────────────────────────────────
    // src: ir_Fujitsu.cpp  zero=390 one=1182, variable length, skip Stage 2
    /* [13] AC_FUJITSU     56-128-bit   */ { 3324, FUJITSU_AC,           35,  786,    0 },
    // ── Panasonic (14-15) ───────────────────────────────────────────────────
    // src: ir_Panasonic.cpp  hdr=3456 zero=432 one=1296
    /* [14] AC_PANASONIC        216-bit */ { 3456, PANASONIC_AC,         35,  864,  216 },
    /* [15] AC_PANASONIC32       32-bit */ { 3456, PANASONIC_AC32,       35, 1700,   32 },
    // ── Samsung (16) ────────────────────────────────────────────────────────
    // src: ir_Samsung.cpp  variable 112/168-bit, skip Stage 2
    /* [16] AC_SAMSUNG     112/168-bit  */ { 8950, SAMSUNG_AC,           35,  934,    0 },
    // ── LG (17) ─────────────────────────────────────────────────────────────
    // src: ir_LG.cpp  hdr=8500 zero=550 one=1600
    /* [17] AC_LG            28/32-bit  */ { 8500, LG,                   35, 1075,   28 },
    // ── Hitachi (18-23) ─────────────────────────────────────────────────────
    // src: ir_Hitachi.cpp  hdr=3300 zero=500 one=1250 (AC424: zero=372 one=1208)
    /* [18] AC_HITACHI_STD      224-bit */ { 3300, HITACHI_AC,           35,  875,  224 },
    /* [19] AC_HITACHI_AC1      104-bit */ { 3300, HITACHI_AC1,          35,  875,  104 },
    /* [20] AC_HITACHI_AC264    264-bit */ { 3300, HITACHI_AC264,        35,  875,  264 },
    /* [21] AC_HITACHI_AC296    296-bit */ { 3300, HITACHI_AC296,        35,  875,  296 },
    /* [22] AC_HITACHI_AC344    344-bit */ { 3300, HITACHI_AC344,        35,  875,  344 },
    /* [23] AC_HITACHI_AC424    424-bit */ { 3300, HITACHI_AC424,        35,  790,  424 },
    // ── Toshiba (24) ────────────────────────────────────────────────────────
    // src: ir_Toshiba.cpp  hdr=4400 zero=490 one=1600
    /* [24] AC_TOSHIBA           72-bit */ { 4400, TOSHIBA_AC,           35, 1045,   72 },
    // ── Haier (25-28) ───────────────────────────────────────────────────────
    // src: ir_Haier.cpp  hdr approx 3400 zero=650 one=1650
    /* [25] AC_HAIER_STD         72-bit */ { 3400, HAIER_AC,             35, 1150,   72 },
    /* [26] AC_HAIER_YRW02      112-bit */ { 3400, HAIER_AC_YRW02,       35, 1150,  112 },
    /* [27] AC_HAIER_160        160-bit */ { 3400, HAIER_AC160,          35, 1150,  160 },
    /* [28] AC_HAIER_176        176-bit */ { 3400, HAIER_AC176,          35, 1150,  176 },
    // ── Kelvinator (29) ─────────────────────────────────────────────────────
    // src: ir_Kelvinator.cpp  hdr=9010 zero=510 one=1530
    /* [29] AC_KELVINATOR       128-bit */ { 9010, KELVINATOR,           35, 1020,  128 },
    // ── Gree (30) ───────────────────────────────────────────────────────────
    // src: ir_Gree.cpp  hdr=9000 zero=540 one=1600
    /* [30] AC_GREE              64-bit */ { 9000, GREE,                 35, 1070,   64 },
    // ── Midea (31-32) ───────────────────────────────────────────────────────
    // src: ir_Midea.cpp  hdr=4480 zero=560 one=1680
    /* [31] AC_MIDEA             48-bit */ { 4480, MIDEA,                35, 1120,   48 },
    /* [32] AC_MIDEA24           24-bit */ { 4480, MIDEA24,              35, 1120,   24 },
    // ── Coolix (33-34) ──────────────────────────────────────────────────────
    // src: ir_Coolix.cpp  hdr=4692 zero=552 one=1656
    // Stage 2 disabled (totalBits=0): COOLIX has no checksum, any 24 bits pass
    // decodeToState(), causing false positives on foreign protocol frames.
    // Sleep-wake decode relies on the Mode A/B fix (edge[2]<900us) in Stage 1.
    /* [33] AC_COOLIX            24-bit */ { 4692, COOLIX,               35, 1100,    0 },
    /* [34] AC_COOLIX48          48-bit */ { 4692, COOLIX48,             35, 1100,    0 },
    // ── Carrier (35) ────────────────────────────────────────────────────────
    // src: ir_Carrier.cpp  hdr=8532 zero=532 one=1320
    /* [35] AC_CARRIER64         64-bit */ { 8532, CARRIER_AC64,         35,  926,   64 },
    // ── Sharp (36) ──────────────────────────────────────────────────────────
    // src: ir_Sharp.h  hdr=3800 zero=500 one=1400
    /* [36] AC_SHARP            104-bit */ { 3800, SHARP_AC,             35,  950,  104 },
    // ── Whirlpool (37) ──────────────────────────────────────────────────────
    // src: ir_Whirlpool.cpp  hdr=8950 zero=533 one=1649
    /* [37] AC_WHIRLPOOL        168-bit */ { 8950, WHIRLPOOL_AC,         35, 1091,  168 },
    // ── Electra / AUX (38) ──────────────────────────────────────────────────
    // src: ir_Electra.cpp  hdr=9166 zero=547 one=1647
    /* [38] AC_ELECTRA          104-bit */ { 9166, ELECTRA_AC,           35, 1097,  104 },
    // ── Vestel (39) ─────────────────────────────────────────────────────────
    // src: ir_Vestel.h  hdr=3110 zero=480 one=1535
    /* [39] AC_VESTEL            56-bit */ { 3110, VESTEL_AC,            35, 1008,   56 },
    // ── TCL (40-41) ─────────────────────────────────────────────────────────
    // src: ir_Tcl.h  hdr=3000 zero=325 one=1050
    /* [40] AC_TCL112           112-bit */ { 3000, TCL112AC,             35,  688,  112 },
    /* [41] AC_TCL96             96-bit */ { 3000, TCL112AC,             35,  688,   96 },
    // ── Teco (42) ───────────────────────────────────────────────────────────
    // src: ir_Teco.cpp  hdr=9000 zero=580 one=1650
    /* [42] AC_TECO              35-bit */ { 9000, TECO,                 35, 1115,   35 },
    // ── Goodweather (43) ────────────────────────────────────────────────────
    // src: ir_Goodweather.h  inverted encoding (long space = 0), skip Stage 2
    /* [43] AC_GOODWEATHER       48-bit */ { 6820, GOODWEATHER,          35,    0,    0 },
    // ── Neoclima (44) ───────────────────────────────────────────────────────
    // src: ir_Neoclima.cpp  hdr=6112 zero=571 one=1651
    /* [44] AC_NEOCLIMA          96-bit */ { 6112, NEOCLIMA,             35, 1111,   96 },
    // ── Amcor (45) ──────────────────────────────────────────────────────────
    // src: ir_Amcor.cpp  hdr=8200  space timings unconfirmed, skip Stage 2
    /* [45] AC_AMCOR             64-bit */ { 8200, AMCOR,                35,    0,    0 },
    // ── Airwell (46) ────────────────────────────────────────────────────────
    // src: ir_Airwell.cpp  clock-period encoded, not space-threshold decodable
    /* [46] AC_AIRWELL           34-bit */ {    0, AIRWELL,              35,    0,    0 },
    // ── Delonghi (47) ───────────────────────────────────────────────────────
    // src: ir_Delonghi.cpp  hdr=8984 zero=510 one=1558
    /* [47] AC_DELONGHI          64-bit */ { 8984, DELONGHI_AC,          35, 1034,   64 },
    // ── Sanyo (48-49) ───────────────────────────────────────────────────────
    // src: ir_Sanyo.cpp  STD: hdr=8500 zero=550 one=1600  AC88: hdr=5400 zero=750 one=1500
    /* [48] AC_SANYO_STD         72-bit */ { 8500, SANYO_AC,             35, 1075,   72 },
    /* [49] AC_SANYO88           88-bit */ { 5400, SANYO_AC88,           35, 1125,   88 },
    // ── Voltas (50) ─────────────────────────────────────────────────────────
    // src: ir_Voltas.cpp  hdr approx 3300 (Hitachi-like) zero=554 one=2553
    /* [50] AC_VOLTAS           120-bit */ { 3300, VOLTAS,               35, 1554,  120 },
    // ── Mirage (51) ─────────────────────────────────────────────────────────
    // src: ir_Mirage.cpp  hdr=8360 zero=545 one=1592
    /* [51] AC_MIRAGE           120-bit */ { 8360, MIRAGE,               35, 1069,  120 },
    // ── Corona (52) ─────────────────────────────────────────────────────────
    // src: ir_Corona.cpp  hdr=3500 zero=420 one=1270
    /* [52] AC_CORONA           168-bit */ { 3500, CORONA_AC,            35,  845,  168 },
    // ── Airton (53) ─────────────────────────────────────────────────────────
    // src: ir_Airton.cpp  hdr=6630 zero=430 one=1260
    /* [53] AC_AIRTON            56-bit */ { 6630, AIRTON,               35,  845,   56 },
    // ── EcoClim (54) ────────────────────────────────────────────────────────
    // src: ir_Ecoclim.cpp  hdr=5730 zero=637 one=1739
    /* [54] AC_ECOCLIM           56-bit */ { 5730, ECOCLIM,              35, 1188,   56 },
    // ── Kelon (55-56) ───────────────────────────────────────────────────────
    // src: ir_Kelon.cpp  hdr=9000 zero=600 one=1680
    /* [55] AC_KELON             48-bit */ { 9000, KELON,                35, 1140,   48 },
    /* [56] AC_KELON168         168-bit */ { 9000, KELON168,             35, 1140,  168 },
    // ── Rhoss (57) ──────────────────────────────────────────────────────────
    // src: ir_Rhoss.cpp  hdr=3042 zero=457 one=1545
    /* [57] AC_RHOSS             96-bit */ { 3042, RHOSS,                35, 1001,   96 },
    // ── Technibel (58) ──────────────────────────────────────────────────────
    // src: ir_Technibel.cpp  hdr=8836 zero=564 one=1696
    /* [58] AC_TECHNIBEL         56-bit */ { 8836, TECHNIBEL_AC,         35, 1130,   56 },
    // ── Transcold (59) ──────────────────────────────────────────────────────
    // src: ir_Transcold.cpp  hdr=5944 zero=1526 one=3556
    /* [59] AC_TRANSCOLD        136-bit */ { 5944, TRANSCOLD,            35, 2541,  136 },
    // ── Trotec (60-61) ──────────────────────────────────────────────────────
    // src: ir_Trotec.cpp  hdr=5952 zero=592 one=1560
    /* [60] AC_TROTEC_STD        56-bit */ { 5952, TROTEC,               35, 1076,   56 },
    /* [61] AC_TROTEC3550       120-bit */ { 5952, TROTEC_3550,          35, 1076,  120 },
    // ── Truma (62) ──────────────────────────────────────────────────────────
    // src: ir_Truma.cpp  variable length, skip Stage 2
    /* [62] AC_TRUMA        variable    */ { 1800, TRUMA,                35,    0,    0 },
    // ── Bosch (63) ──────────────────────────────────────────────────────────
    // src: ir_Bosch.h  hdr=4366 zero=571 one=1645
    /* [63] AC_BOSCH144         144-bit */ { 4366, BOSCH144,             35, 1108,  144 },
    // ── Argo (64-65) ────────────────────────────────────────────────────────
    // src: ir_Argo.cpp  hdr=6400 zero=900 one=2200
    /* [64] AC_ARGO_WREM2        96-bit */ { 6400, ARGO,                 35, 1550,   96 },
    /* [65] AC_ARGO_WREM3   variable    */ { 6400, ARGO,                 35,    0,    0 },
    // ── Eurom (66) ──────────────────────────────────────────────────────────
    // src: ir_Eurom.h  hdr=3257 zero=355 one=1162
    /* [66] AC_EUROM             96-bit */ { 3257, EUROM,                35,  759,   96 },
    // ── York (67) ───────────────────────────────────────────────────────────
    // src: ir_York.cpp  hdr=4887 zero=579 one=1778
    /* [67] AC_YORK              88-bit */ { 4887, YORK,                 35, 1179,   88 },
    // ── LG2 (68) ────────────────────────────────────────────────────────────
    // src: ir_LG.cpp  AKB75215403 remote — same header/pulse timing as LG
    /* [68] AC_LG2           28/32-bit  */ { 8500, LG2,                  35, 1075,   28 },
    // ── Reserved indices 69-72 ──────────────────────────────────────────────
    /* [69] reserved            */ {    0, UNKNOWN,              35,    0,    0 },
    /* [70] reserved            */ {    0, UNKNOWN,              35,    0,    0 },
    /* [71] reserved            */ {    0, UNKNOWN,              35,    0,    0 },
    /* [72] reserved            */ {    0, UNKNOWN,              35,    0,    0 },
    // ── Indian / Regional brand aliases (73-84) ──────────────────────────────
    // These map to existing base protocols; values copied from the base entry above.
    /* [73] AC_GODREJ_M1  -> COOLIX     24-bit */ { 4692, COOLIX,        35, 1100,   0 },
    /* [74] AC_LLOYD_M1   -> COOLIX     24-bit */ { 4692, COOLIX,        35, 1100,   0 },
    /* [75] AC_BLUESTAR_M1-> COOLIX     24-bit */ { 4692, COOLIX,        35, 1100,   0 },
    /* [76] AC_VIDEOCON_M1-> TCL112    112-bit */ { 3000, TCL112AC,      35,  688, 112 },
    /* [77] AC_ONIDA_M1   -> LG         28-bit */ { 8500, LG,            35, 1075,  28 },
    /* [78] AC_CRUISE_M1  -> DAIKIN    280-bit */ { 3650, DAIKIN,        35,  854, 280 },
    /* [79] AC_SANSUI_M1  -> COOLIX     24-bit */ { 4692, COOLIX,        35, 1100,   0 },
    /* [80] AC_HYUNDAI_M1 -> LG         28-bit */ { 8500, LG,            35, 1075,  28 },
    /* [81] AC_IFB_M1     -> PANASONIC 216-bit */ { 3456, PANASONIC_AC,  35,  864, 216 },
    /* [82] AC_PHILIPS_M1 -> DAIKIN    280-bit */ { 3650, DAIKIN,        35,  854, 280 },
    /* [83] AC_HITECH     -> SHARP     104-bit */ { 3800, SHARP_AC,      35,  950, 104 },
    /* [84] AC_SUZUKI     -> COOLIX     24-bit */ { 4692, COOLIX,        35, 1100,   0 },
};

// Bounds-safe accessor - acVariant loaded from NVS, treat out-of-range as variant 0.
static inline const VariantRxParams& variantRxParams() {
    return kVariantRx[(acVariant < 85u) ? acVariant : 0u];
}

// ─────────────────────────────────────────────
// State Machine
// ─────────────────────────────────────────────
typedef enum {
    STATE_IDLE,       // waiting for first edge after (re-)attach
    STATE_CAPTURING,  // actively recording edge durations
    STATE_DONE        // frame complete; ready to decode and print
} capture_state_t;

// ─────────────────────────────────────────────
// Shared Volatile Variables (written by ISRs, read by main loop)
// ─────────────────────────────────────────────
volatile uint32_t        edge_buf[MAX_EDGES];      // captured durations in µs
volatile uint16_t        edge_count          = 0;  // number of entries used
volatile uint32_t        last_edge_us        = 0;  // timestamp of last edge
volatile capture_state_t cap_state           = STATE_IDLE;

// ── Wake latency tracking ─────────────────────────────────────────────────────
// Recorded just before and just after esp_light_sleep_start() so we can
// calculate how much of the header MARK was missed while the CPU was asleep.
volatile int64_t         sleep_entry_time_us = 0;
volatile int64_t         wake_exit_time_us   = 0;

// ─────────────────────────────────────────────
// Timer & Mutex
// ─────────────────────────────────────────────
// timeout_timer fires TIMEOUT_MS after the last edge to signal end-of-frame.
// mux protects shared variables accessed by both ISRs and the main loop.
hw_timer_t  *timeout_timer = NULL;
portMUX_TYPE mux            = portMUX_INITIALIZER_UNLOCKED;

// ─────────────────────────────────────────────────────────────────────────────
// IRrecvManual — thin subclass of IRrecv used as a decoder-only object
// ─────────────────────────────────────────────────────────────────────────────
// WHY SUBCLASS?
//   To call the protected/private decode methods we need to inherit from IRrecv.
//   The constructor allocates params.rawbuf (IR_LIB_BUF_SIZE uint16_t entries)
//   which we will fill with our converted capture data before each decode call.
//
// WHAT THIS CLASS DOES NOT DO:
//   - Never calls enableIRIn()  → library's GPIO ISR is never installed
//   - Never calls pause()       → avoids gpio_intr_disable(IR_RECV_PIN)
//   - Never calls resume()      → avoids gpio_intr_enable() on an unregistered ISR
// ─────────────────────────────────────────────────────────────────────────────
class IRrecvManual : public IRrecv {
 public:
    // Constructor: IR_LIB_BUF_SIZE ensures params.rawbuf is large enough for
    // our converted data. save_buffer=false → no second allocation (params_save=NULL),
    // so decode() will always take the "direct path" using params.rawbuf.
    IRrecvManual(uint16_t bufsize, uint8_t timeout_ms)
        : IRrecv(IR_RECV_PIN, bufsize, timeout_ms, /*save_buffer=*/false) {}

    // decodeManual(): inject our raw capture into the library and attempt decode.
    // raw_us    : pointer to edge_buf[] (volatile uint32_t, values in µs)
    // edge_count: number of entries in edge_buf including the anchor at [0]
    // results   : output struct populated by the library's decode()
    // Returns   : true if a known protocol was matched, false otherwise
    bool decodeManual(volatile uint32_t* raw_us, uint16_t edge_count,
                      decode_results* results);
};

// ── Global instances ──────────────────────────────────────────────────────────
// Constructed at global scope so they persist across sleep/wake cycles.
// The IRrecv constructor allocates params.rawbuf once here.
IRrecvManual irrecv_manual(IR_LIB_BUF_SIZE, TIMEOUT_MS);
decode_results decode_res;

// ── IR receive state — now stored in Ac_Remote (defined in .ino before includes) ──
// Ac_Remote.valid / .power / .mode / .temp / .fan / .timestamp
// Written by decode_and_print() on every successful decode.
// Read by MQTT.h on timer wake to populate the ir_recv block in /status and /health.


// ─────────────────────────────────────────────
// Timeout ISR — fires TIMEOUT_MS after last edge
// ─────────────────────────────────────────────
// When no new edge arrives within TIMEOUT_MS, the IR frame is complete.
// Set STATE_DONE so the main loop picks it up for decoding.
static void IRAM_ATTR timeout_isr(void) {
    portENTER_CRITICAL_ISR(&mux);
    if (cap_state == STATE_CAPTURING && edge_count > 0) {
        cap_state = STATE_DONE;
    }
    timerStop(timeout_timer);
    portEXIT_CRITICAL_ISR(&mux);
}

// ─────────────────────────────────────────────
// GPIO Edge ISR — fires on every CHANGE of IR_RECV_PIN
// ─────────────────────────────────────────────
// Measures the duration between consecutive edges and stores them in edge_buf[].
// Uses esp_timer_get_time() (1µs resolution, 64-bit) cast to uint32_t for
// efficient delta calculation with wrap-around handling.
static void IRAM_ATTR gpio_edge_isr(void) {
    uint32_t now = (uint32_t)esp_timer_get_time();

    portENTER_CRITICAL_ISR(&mux);

    // If a complete frame is waiting to be decoded, ignore new edges until
    // resume_capture() is called from the main loop.
    if (cap_state == STATE_DONE) {
        portEXIT_CRITICAL_ISR(&mux);
        return;
    }

    if (cap_state == STATE_IDLE) {
        // ── First edge after ISR re-attach ────────────────────────────────────
        // This is a RISING edge (end of header MARK) because:
        //   - CPU woke when pin went LOW (MARK started)
        //   - After 500µs stabilize the ISR was re-attached
        //   - By then the MARK has ended; the RISING edge triggers first
        // We store '1' as an anchor to mark this position. The actual header
        // MARK duration is NOT captured (it happened before ISR was attached).
        // The library decoder receives an injected constant instead (see decodeManual).
        edge_count             = 0;
        edge_buf[edge_count++] = 1;   // anchor sentinel, not a real duration
        cap_state              = STATE_CAPTURING;
        last_edge_us           = now;

        // Start the end-of-frame timeout timer
        timerWrite(timeout_timer, 0);
        timerAlarm(timeout_timer, (uint64_t)TIMEOUT_MS * 1000UL, false, 0);
        timerStart(timeout_timer);

    } else {
        // ── Subsequent edges ──────────────────────────────────────────────────
        // Guard against buffer overflow — stop capturing and mark frame done.
        if (edge_count >= MAX_EDGES) {
            cap_state = STATE_DONE;
            timerStop(timeout_timer);
            portEXIT_CRITICAL_ISR(&mux);
            return;
        }

        // Calculate duration since last edge with uint32_t wrap-around safety.
        // esp_timer_get_time() is 64-bit but we cast to 32-bit; wrap occurs at
        // ~4295 seconds, well beyond any IR frame duration.
        uint32_t duration;
        if (now < last_edge_us)
            duration = (UINT32_MAX - last_edge_us + now);
        else
            duration = (now - last_edge_us);

        edge_buf[edge_count++] = duration;  // store in µs
        last_edge_us           = now;

        // Reset the end-of-frame timeout on every valid edge.
        // If no edge arrives within TIMEOUT_MS after this one, timeout_isr fires.
        timerWrite(timeout_timer, 0);
        timerAlarm(timeout_timer, (uint64_t)TIMEOUT_MS * 1000UL, false, 0);
        timerStart(timeout_timer);
    }

    portEXIT_CRITICAL_ISR(&mux);
}




// ─────────────────────────────────────────────
// enter_light_sleep()
// ─────────────────────────────────────────────
// The core of Sketch 1's power-saving technique.
// Carefully sequences detach → level-wakeup → sleep → stabilize → re-attach
// to prevent spurious edges from corrupting the capture buffer on wake.
void enter_light_sleep(void) {
    DBG_println("Entering light sleep...");
    DBG_flush();

    // ── Step 1: Detach edge interrupt BEFORE sleep ────────────────────────────
    // Without this, GPIO peripheral reinitialization on wake generates dozens of
    // 6-7µs spurious edges that fill edge_buf before any real IR signal arrives.
    detachInterrupt(digitalPinToInterrupt(IR_RECV_PIN));

    // ── Step 2: Configure GPIO level-wakeup (ESP-IDF, independent of Arduino ISR)
    // TSOP38238 idles HIGH; IR burst pulls it LOW → wake on LOW level.
    // Only IR pin wakes the device — portal button removed (buttonless design).
    gpio_wakeup_enable(IR_RECV_PIN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();

    // ── Step 2b: Arm periodic timer wakeup ───────────────────────────────────
    // Base interval from nvs_wake_sec. If an event boundary is closer, shorten
    // the sleep so the device wakes at the exact boundary time.
    uint32_t sleepSec = nvs_wake_sec;
    if (nextWakeSec > 0 && nextWakeSec < sleepSec) {
        DBG_printf("[SLEEP] Adjusted: %us → %us (event boundary)\n", sleepSec, nextWakeSec);
        sleepSec = nextWakeSec;
    }
    nextWakeSec = 0;   // consumed — reset for next cycle
    esp_sleep_enable_timer_wakeup((uint64_t)sleepSec * 1000000ULL);

    // ── Step 3: Record sleep entry time ──────────────────────────────────────
    sleep_entry_time_us = esp_timer_get_time();

    // ── Step 3b: LED off — saves power and shows device is asleep ────────────
#ifdef LED_PIN
    led_off();
#endif

    // ── Step 3c: Latch IR TX pin LOW through sleep ────────────────────────────
    // Without gpio_hold_en, the pad latch is not enabled and the physical pin
    // can float or follow the RMT peripheral's retained idle level (HIGH on
    // ESP32-C5), causing the IR LED to turn on during sleep.
    gpio_hold_en((gpio_num_t)kIrLed);

    // ── Step 4: CPU halts here until IR burst or timer fires ─────────────────
    esp_light_sleep_start();

    // ── Step 5: CPU is awake — record wake time immediately ──────────────────
    wake_exit_time_us = esp_timer_get_time();

    // ── Step 5b: Release IR TX pad hold — must happen before next Handle_AC()
    gpio_hold_dis((gpio_num_t)kIrLed);

    // ── Step 6: Busy-wait for GPIO peripheral to stabilize ────────────────────
    esp_rom_delay_us(GPIO_STABILIZE_US);

    // ── Step 7: Re-attach edge ISR ───────────────────────────────────────────
    attachInterrupt(digitalPinToInterrupt(IR_RECV_PIN), gpio_edge_isr, CHANGE);
}

// ─────────────────────────────────────────────
// print_latency_report() — preserved from Sketch 1
// ─────────────────────────────────────────────
// Calculates and prints the wake latency (how long the CPU was "blind" between
// sleep entry and ISR re-attach) and checks if the header pulse is still intact.
void print_latency_report(uint16_t captured) {
    int64_t sleep_duration_us = wake_exit_time_us - sleep_entry_time_us;
    int64_t total_missed_us   = (wake_exit_time_us + GPIO_STABILIZE_US)
                                - sleep_entry_time_us;

    DBG_println("════════ WAKE LATENCY REPORT ════════");
    DBG_printf("Sleep duration          : %lld µs (%.2f ms)\n",
                    sleep_duration_us, sleep_duration_us / 1000.0f);
    DBG_printf("GPIO stabilization wait : %d µs\n", GPIO_STABILIZE_US);
    DBG_printf("Total missed window     : %lld µs\n", total_missed_us);
    DBG_println("─────────────────────────────────────");

    // TEKNOPOINT protocol reference timings (library constants for reference)
    const int64_t HEADER_SPACE_US = 1600;  // actual kTeknopointHdrSpace
    const int64_t HEADER_MARK_US  = 3600;  // actual kTeknopointHdrMark
    const int64_t FULL_HEADER_US  = HEADER_SPACE_US + HEADER_MARK_US;

    if (total_missed_us < HEADER_SPACE_US) {
        DBG_printf("Header SPACE (%lldµs)   : INTACT\n", HEADER_SPACE_US);
        DBG_printf("Remaining header window : %lld µs\n",
                        HEADER_SPACE_US - total_missed_us);
    } else if (total_missed_us < FULL_HEADER_US) {
        DBG_println("Header SPACE            : MISSED");
        DBG_printf("Header MARK (%lldµs)    : PARTIAL\n", HEADER_MARK_US);
        DBG_printf("Remaining mark window   : %lld µs\n",
                        FULL_HEADER_US - total_missed_us);
    } else {
        DBG_println("Full header             : MISSED");
        DBG_println("Frame undecodable");
    }

    // Sanity-check: verify edge_buf[1] matches expected header SPACE
    if (captured > 1) {
        uint32_t first_space = edge_buf[1];
        DBG_printf("First captured SPACE    : %lu µs ", first_space);
        int32_t diff = (int32_t)HEADER_SPACE_US - (int32_t)first_space;
        if (diff < 0) diff = -diff;
        if (diff < 500)
            DBG_println("<- matches header");
        else
            DBG_println("<- unexpected value");
    }

    DBG_printf("Edges captured          : %d / expected ~228\n", captured);

    if (captured >= 220)
        DBG_println("Frame completeness      : FULL");
    else if (captured >= 100)
        DBG_println("Frame completeness      : PARTIAL");
    else
        DBG_println("Frame completeness      : TOO FEW TO DECODE");

    DBG_println("═════════════════════════════════════\n");
}

// ─────────────────────────────────────────────
// resume_capture() — reset state machine for next capture
// ─────────────────────────────────────────────
void resume_capture(void) {
    portENTER_CRITICAL(&mux);
    edge_count = 0;
    cap_state  = STATE_IDLE;
    timerWrite(timeout_timer, 0);
    timerStop(timeout_timer);
    portEXIT_CRITICAL(&mux);
}

// ─────────────────────────────────────────────
// print_edges_raw() — raw edge dump fallback
// ─────────────────────────────────────────────
// Called when the library decoder cannot identify the protocol.
// Accepts a pre-copied local buffer (not the volatile ISR buffer) for safety.
// Prints all captured MARK/SPACE durations in a table for manual analysis.
void print_edges_raw(uint32_t* buf, uint16_t count) {
    DBG_println("\n─────────────────────────────────");
    DBG_printf("Raw edge dump — %d edges\n", count);
    DBG_println("─────────────────────────────────");
    DBG_printf("%-6s  %-8s  %-12s\n", "Index", "Type", "Duration(us)");
    DBG_println("─────────────────────────────────");

    for (uint16_t i = 0; i < count; i++) {
        const char *type = (i % 2 == 0) ? "MARK " : "SPACE";
        if (i == 0)
            DBG_printf("%-6d  %-8s  %-12s\n", i, type, "(anchor)");
        else
            DBG_printf("%-6d  %-8s  %-12lu\n", i, type, (unsigned long)buf[i]);
    }
    DBG_println("─────────────────────────────────\n");
}

// ─────────────────────────────────────────────────────────────────────────────
// IRrecvManual::decodeManual()
// ─────────────────────────────────────────────────────────────────────────────
// Converts our edge_buf[] into the library's rawbuf format and triggers decode.
// This is the bridge between Sketch 1's capture mechanism and Sketch 2's decoder.
// ─────────────────────────────────────────────────────────────────────────────
bool IRrecvManual::decodeManual(volatile uint32_t* raw_us, uint16_t edge_count,
                                 decode_results* results) {

    // ── [1] Validate ─────────────────────────────────────────────────────────
    // edge_buf[0] is the anchor sentinel (value=1, not a real duration).
    // Real durations start at edge_buf[1]. We need a minimum number of real
    // edges to stand any chance of matching a protocol header + data bits.
    if (edge_count < 10) {
        DBG_println("[decode] Too few edges — skipping decode.");
        return false;
    }

    // ── [2] Detect capture mode: sleep-wake vs already-awake ─────────────────
    //
    // TWO CAPTURE MODES produce different edge_buf layouts:
    //
    // MODE A — sleep-wake capture (227 edges):
    //   The ISR was detached before sleep and re-attached 500µs into the header MARK.
    //   By the time the ISR attaches, the pin is still LOW (MARK ongoing). The first
    //   ISR trigger is the RISING edge at the END of the MARK.
    //     edge_buf[0] = 1 (anchor sentinel)
    //     edge_buf[1] = header SPACE duration  (~1600µs)   ← SPACE first
    //     edge_buf[2] = first bit MARK duration (~566µs)
    //
    // MODE B — awake capture (228 edges):
    //   The ISR remains attached between frames. The pin is HIGH (idle) between
    //   presses. The first ISR trigger is the FALLING edge at the START of the MARK.
    //     edge_buf[0] = 1 (anchor sentinel)
    //     edge_buf[1] = header MARK duration   (~3400µs)   ← MARK first (must skip)
    //     edge_buf[2] = header SPACE duration  (~1600µs)
    //     edge_buf[3] = first bit MARK duration (~566µs)
    //
    // Mode A/B threshold — variant-adaptive (replaces hardcoded 2000µs).
    //
    // Problem with fixed 2000µs: it was designed for Teknopoint/Mitsubishi whose
    // hdrSpace ≈ 1600µs < 2000.  For LG (hdrMark=8500µs, hdrSpace≈3954µs) the
    // hdrSpace exceeds 2000µs, so Mode A frames were misdetected as Mode B, causing
    // the hdrSpace to be injected as the MARK — too short → library always returned UNKNOWN.
    //
    // Fix: use 60% of the variant's expected hdrMarkUs as the threshold.
    //   Mode A: first edge is hdrSpace (≈ 30-55% of hdrMark) → below threshold → start_k=1
    //   Mode B: first edge is hdrMark  (≈ 100% of hdrMark)   → above threshold → start_k=2
    // Verified for LG, Mitsubishi, Daikin, Panasonic, NEC-based (Kelvinator, Gree, Samsung AC).
    // Falls back to 2000µs when hdrMarkUs==0 (unknown variant).
    const VariantRxParams& vp_mab = variantRxParams();
    const uint16_t mab_threshold = (vp_mab.hdrMarkUs > 0)
                                   ? (uint16_t)(vp_mab.hdrMarkUs * 6u / 10u)
                                   : 2000U;
    // Mode A (sleep-wake): edge_buf[1] is a SPACE — header MARK was missed.
    // Mode B (awake):      edge_buf[1] is the MARK — use it directly.
    uint16_t start_k = (raw_us[1] > mab_threshold) ? 2 : 1;

    // Secondary disambiguation — fixes protocols where hdrSpace ≈ hdrMark (e.g. COOLIX).
    // When edge[1] clears the threshold (looks like Mode B) but edge[2] is bit-MARK
    // sized (< 900µs), edge[1] is actually the header SPACE → override to Mode A.
    // 900µs sits safely between all bit MARKs (< 700µs) and all header SPACEs (> 1500µs).
    if (start_k == 2 && edge_count > 2 && raw_us[2] < 900u)
        start_k = 1;

    // ── Mode A/B diagnostic print — every decode attempt ─────────────────────
    DBG_printf("[ModeAB] edge[1]=%luµs  edge[2]=%luµs  threshold=%uµs  → Mode %s\n",
               (unsigned long)raw_us[1],
               (edge_count > 2) ? (unsigned long)raw_us[2] : 0UL,
               mab_threshold,
               (start_k == 2) ? "B (awake — MARK captured)"
                               : "A (sleep-wake — MARK missed)");
    if (start_k == 2) {
        DBG_printf("[ModeAB] Treating: MARK=%luµs  SPACE=%luµs\n",
                   (unsigned long)raw_us[1],
                   (edge_count > 2) ? (unsigned long)raw_us[2] : 0UL);
    } else {
        DBG_printf("[ModeAB] Treating: SPACE=%luµs (MARK missed — injecting %uµs)\n",
                   (unsigned long)raw_us[1], vp_mab.hdrMarkUs);
    }

    // ── [3] Compute rawlen ────────────────────────────────────────────────────
    // rawbuf layout: [0]=dummy + [1]=header MARK + [2..rawlen-1]=real durations
    // Real duration count = edge_count - start_k
    // MODE A: 2 + (227 - 1) = 228
    // MODE B: 2 + (228 - 2) = 228  — same rawlen in both cases
    uint16_t rawlen = (uint16_t)(2 + (edge_count - start_k));
    if (rawlen > IR_LIB_BUF_SIZE) rawlen = IR_LIB_BUF_SIZE;

    // ── [4] Convert data slots [2..rawlen-1] into rawbuf ─────────────────────
    // These slots hold the captured SPACE/MARK sequence and are identical for
    // every candidate header MARK value, so the loop runs once here.
    // Unit: kRawTick=2 → divide full-µs values by 2 to get half-µs ticks.
    _IRrecv::params.rawbuf[0] = 0;  // dummy; decode() starts from kStartOffset=1

    for (uint16_t k = start_k; k < edge_count; k++) {
        uint16_t dst = (uint16_t)(k - start_k + 2);
        if (dst >= IR_LIB_BUF_SIZE) break;
        uint32_t us = raw_us[k];
        // Clamp to max uint16_t representable value in half-µs ticks (131070µs).
        if (us > (uint32_t)UINT16_MAX * kRawTick)
            us = (uint32_t)UINT16_MAX * kRawTick;
        _IRrecv::params.rawbuf[dst] = (uint16_t)(us / kRawTick);
    }

    // ── [5] Inject header MARK and attempt decode ─────────────────────────────
    //
    // decode() guard: params.rcvstate must equal kStopState — we set it each attempt.
    // We set rcvstate directly (not via pause()) to avoid disabling gpio_edge_isr.
    //
    // MODE B (awake): the header MARK was captured in raw_us[1] — use it directly.
    //
    // MODE A (sleep-wake): the header MARK was missed while the CPU was asleep.
    //   We try each candidate value from the most common AC remote protocols, in
    //   order of global prevalence.  The first candidate that produces a successful
    //   library decode wins and is reported.
    if (start_k == 2) {
        // Mode B: measured MARK is available
        _IRrecv::params.rawbuf[1] = (uint16_t)(raw_us[1] / kRawTick);
        _IRrecv::params.rawlen    = rawlen;
        _IRrecv::params.overflow  = (edge_count >= MAX_EDGES);
        _IRrecv::params.rcvstate  = kStopState;
        return this->decode(results);
    } else {
        // Mode A: try the configured variant's header MARK first, then generic fallbacks.
        // Trying the variant's value first minimises wasted attempts and avoids cross-
        // protocol false matches before reaching the correct candidate.
        const VariantRxParams& vp = variantRxParams();

        static const uint16_t kFallbackCandidates[] = {
            9000, 8500, 4692, 4600, 4480, 4400, 4366, 3800, 3650, 3600,
            3500, 3456, 3440, 3400, 3324, 3300, 3257, 3110, 3042, 3000,
            6820, 6630, 6400, 6112, 5952, 5730, 5400, 5070, 5000, 4920,
            8984, 8950, 8836, 8532, 8360, 8200, 9166, 9010, 1800, 2500
        };

        // Helper lambda: inject markUs, attempt decode, log on success.
        auto tryCandidate = [&](uint16_t markUs) -> bool {
            _IRrecv::params.rawbuf[1] = markUs / kRawTick;
            _IRrecv::params.rawlen    = rawlen;
            _IRrecv::params.overflow  = (edge_count >= MAX_EDGES);
            _IRrecv::params.rcvstate  = kStopState;
            if (this->decode(results)) {
                DBG_printf("[decode] Mode A matched: HDR_MARK=%uµs  protocol=%s\n",
                           markUs, typeToString(results->decode_type).c_str());
                return true;
            }
            return false;
        };

        // 1. Variant's own value first (skip if zero — unknown header).
        if (vp.hdrMarkUs > 0 && tryCandidate(vp.hdrMarkUs)) return true;

        // 2. Generic fallbacks — skip any value already tried above.
        for (uint8_t ci = 0;
             ci < sizeof(kFallbackCandidates) / sizeof(kFallbackCandidates[0]);
             ci++) {
            if (kFallbackCandidates[ci] == vp.hdrMarkUs) continue;
            if (tryCandidate(kFallbackCandidates[ci])) return true;
        }
        return false;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// dump_decode_failure()
// ─────────────────────────────────────────────────────────────────────────────
// Called from the "both decoders failed" path in decode_and_print().
// Prints a structured diagnostic so you can identify which parameter is
// preventing a successful decode and what to adjust.
//
// Output sections:
//   [DIAG] Variant config  — what the table expects for this protocol
//   [DIAG] Mode A/B        — which mode was detected and why
//   [DIAG] Stage 1 result  — what library returned, why protocol filter fired
//   [DIAG] Stage 2 result  — which check inside manualDecodeVariant failed
//   [DIAG] Raw frame       — labeled MARK/SPACE pairs from edge_buf
// ─────────────────────────────────────────────────────────────────────────────
static void dump_decode_failure(const uint32_t* buf, uint16_t count,
                                const VariantRxParams& vp,
                                decode_type_t lib_result) {

    DBG_println("[DIAG] ═══════════════ Decode Failure Diagnostic ═══════════════");

    // ── Variant config ────────────────────────────────────────────────────────
    DBG_printf("[DIAG] Variant        : %d  expected protocol : %s\n",
               acVariant, typeToString(vp.protocol).c_str());
    DBG_printf("[DIAG] hdrMarkUs      : %u µs\n",   vp.hdrMarkUs);
    DBG_printf("[DIAG] spaceThreshUs  : %u µs   (0 = Stage 2 disabled)\n", vp.spaceThreshUs);
    DBG_printf("[DIAG] totalBits      : %u      (0 = Stage 2 disabled)\n", vp.totalBits);
    DBG_printf("[DIAG] tolerancePct   : %u %%\n",   vp.tolerancePct);

    // ── Mode A/B detection ────────────────────────────────────────────────────
    uint16_t mab_thresh = (vp.hdrMarkUs > 0) ? (uint16_t)(vp.hdrMarkUs * 6u / 10u) : 2000U;
    bool     is_mode_b  = (count >= 2 && buf[1] > mab_thresh);
    uint32_t first_edge = (count >= 2) ? buf[1] : 0;

    DBG_printf("[DIAG] Mode detected  : %s  (edge_buf[1]=%uµs  threshold=%uµs)\n",
               is_mode_b ? "B — awake, MARK captured directly"
                         : "A — sleep-wake, MARK was missed",
               first_edge, mab_thresh);

    if (is_mode_b) {
        // Mode B: the first edge is supposed to be the header MARK
        uint32_t markMin = (uint32_t)vp.hdrMarkUs * (100u - vp.tolerancePct) / 100u;
        uint32_t markMax = (uint32_t)vp.hdrMarkUs * (100u + vp.tolerancePct) / 100u;
        bool markOk = (first_edge >= markMin && first_edge <= markMax);
        DBG_printf("[DIAG] MARK check     : captured=%uµs  expected=[%u..%u]µs  → %s\n",
                   first_edge, (uint16_t)markMin, (uint16_t)markMax,
                   markOk ? "PASS" : "FAIL — MARK outside tolerance");
    } else {
        // Mode A: first edge is the header SPACE; MARK was injected as candidate
        DBG_printf("[DIAG] Header SPACE   : captured=%uµs  (MARK was injected as candidate)\n",
                   first_edge);
    }

    // ── Stage 1 analysis ─────────────────────────────────────────────────────
    DBG_printf("[DIAG] Stage 1 result : library returned %s\n",
               typeToString(lib_result).c_str());
    if (lib_result == UNKNOWN) {
        DBG_println("[DIAG]   → Library could not match any known protocol.");
        if (is_mode_b && first_edge > 0 && vp.hdrMarkUs > 0) {
            uint32_t markMin = (uint32_t)vp.hdrMarkUs * (100u - vp.tolerancePct) / 100u;
            uint32_t markMax = (uint32_t)vp.hdrMarkUs * (100u + vp.tolerancePct) / 100u;
            if (first_edge < markMin) {
                DBG_printf("[DIAG]   Likely cause : MARK too short (%uµs < min %uµs)\n",
                           first_edge, (uint16_t)markMin);
            } else if (first_edge > markMax) {
                DBG_printf("[DIAG]   Likely cause : MARK too long  (%uµs > max %uµs)\n",
                           first_edge, (uint16_t)markMax);
            }
        }
    } else if (lib_result != vp.protocol && vp.protocol != UNKNOWN) {
        DBG_printf("[DIAG]   Protocol filter: %s ≠ %s (mismatch → fell to Stage 2)\n",
                   typeToString(lib_result).c_str(),
                   typeToString(vp.protocol).c_str());
    }

    // ── Edge count vs expected ────────────────────────────────────────────────
    // Expected edges for a complete frame: header SPACE(1) + totalBits pairs(2×N) + stop(1)
    // = 2×totalBits + 2  (in Mode A; Mode B adds 1 more for the captured MARK)
    if (vp.totalBits > 0) {
        uint16_t expected_modeA = (uint16_t)(vp.totalBits * 2 + 2);
        uint16_t expected_modeB = expected_modeA + 1;
        uint16_t expected       = is_mode_b ? expected_modeB : expected_modeA;
        DBG_printf("[DIAG] Edge count     : captured=%u  expected=%u for %u-bit frame  → %s\n",
                   count, expected,
                   vp.totalBits,
                   (count >= expected - 2 && count <= expected + 2)
                       ? "OK (complete frame)"
                       : (count < expected - 2 ? "INCOMPLETE — partial capture" : "EXTRA — noise?"));
    } else {
        DBG_printf("[DIAG] Edge count     : captured=%u  (totalBits=0, no expected count)\n", count);
    }

    // ── Stage 2 analysis ─────────────────────────────────────────────────────
    if (vp.totalBits == 0) {
        DBG_println("[DIAG] Stage 2        : DISABLED — totalBits=0 for this variant");
        DBG_println("[DIAG]   Reason: variable-length / stub / clock-encoded / inverted-encoding");
    } else {
        uint16_t rawlen_avail = (uint16_t)(count + 1);
        uint16_t rawlen_need  = (uint16_t)(2 + vp.totalBits * 2 + 1);
        DBG_printf("[DIAG] Stage 2 rawlen : need=%u  available≈%u  → %s\n",
                   rawlen_need, rawlen_avail,
                   rawlen_avail >= rawlen_need ? "OK" : "FAIL — too few edges captured");

        if (rawlen_avail >= rawlen_need) {
            // Check which condition inside manualDecodeVariant failed.
            // rawbuf[1] still holds the last injected/measured MARK from decodeManual().
            uint16_t rawbuf1  = _IRrecv::params.rawbuf[1];
            uint16_t hdrTicks = vp.hdrMarkUs / kRawTick;
            uint16_t hdrMin   = (uint16_t)((uint32_t)hdrTicks * (100u - vp.tolerancePct) / 100u);
            uint16_t hdrMax   = (uint16_t)((uint32_t)hdrTicks * (100u + vp.tolerancePct) / 100u);
            bool     hdrOk    = (rawbuf1 >= hdrMin && rawbuf1 <= hdrMax);
            DBG_printf("[DIAG] Stage 2 hdrMk  : rawbuf[1]=%u ticks (%uµs)  expected=[%u..%u] ticks ([%u..%u]µs)  → %s\n",
                       rawbuf1, (uint32_t)rawbuf1 * kRawTick,
                       hdrMin,  hdrMax,
                       (uint32_t)hdrMin * kRawTick, (uint32_t)hdrMax * kRawTick,
                       hdrOk ? "PASS" : "FAIL — MARK outside tolerance bounds");

            if (hdrOk) {
                // Header passed — the failure is in bit extraction or validation.
                // Print the first 8 space values vs threshold so you can see if
                // spaceThreshUs is correctly placed between zero-space and one-space.
                uint16_t threshTicks = vp.spaceThreshUs / kRawTick;
                DBG_printf("[DIAG] Stage 2 thresh : %u ticks (%uµs) — space>thresh → 1-bit\n",
                           threshTicks, vp.spaceThreshUs);
                DBG_println("[DIAG] Stage 2 spaces : first 8 bit-spaces vs threshold");
                DBG_printf("[DIAG]   %-5s %-8s %-8s %s\n", "Bit", "SpaceTk", "SpaceUs", "Decoded");
                for (uint8_t bit = 0; bit < 8 && bit < vp.totalBits; bit++) {
                    uint16_t spaceIdx = (uint16_t)(4 + bit * 2);
                    if (spaceIdx >= _IRrecv::params.rawlen) break;
                    uint16_t sp  = _IRrecv::params.rawbuf[spaceIdx];
                    uint8_t  val = (sp > threshTicks) ? 1 : 0;
                    DBG_printf("[DIAG]   %-5u %-8u %-8u %u\n", bit, sp, (uint32_t)sp * kRawTick, val);
                }
                DBG_println("[DIAG]   decodeToState() returned false → check spaceThreshUs / totalBits in kVariantRx");
            }
        }
    }

    // ── Raw frame dump — ALL edges, labeled MARK/SPACE ────────────────────────
    // Capped at 65 edges to keep output readable; shows "N more" if frame is longer.
    // Mode A: [1]=SPC(hdr), [2]=MARK(b0), [3]=SPC(b0), [4]=MARK(b1), ...
    // Mode B: [1]=MARK(hdr),[2]=SPC(hdr), [3]=MARK(b0),[4]=SPC(b0), ...
    const uint16_t kDumpMax = 65;
    DBG_printf("[DIAG] Raw frame (%u edges)%s:\n",
               count, (count > kDumpMax) ? " [first 65 shown]" : "");
    DBG_printf("[DIAG]   %-5s %-11s %s\n", "Idx", "Type", "Duration (µs)");
    DBG_println("[DIAG]   ─────────────────────────────────");
    for (uint16_t i = 1; i < count && i <= kDumpMax; i++) {
        const char* label;
        if      (i == 1) label = is_mode_b ? "MARK(hdr)  " : "SPC(hdr)   ";
        else if (i == 2) label = is_mode_b ? "SPC(hdr)   " : "MARK(bit0) ";
        else {
            // After the header pair: alternating MARK/SPC starting at i=3
            bool is_mark = is_mode_b ? (i % 2 == 1) : (i % 2 == 0);
            uint16_t bit_n = (uint16_t)((i - (is_mode_b ? 3 : 2)) / 2);
            char lbuf[12];
            if (is_mark) snprintf(lbuf, sizeof(lbuf), "MARK(b%-3u) ", bit_n);
            else         snprintf(lbuf, sizeof(lbuf), "SPC (b%-3u) ", bit_n);
            label = lbuf;
            DBG_printf("[DIAG]   [%3u] %s  %lu\n", i, label, (unsigned long)buf[i]);
            continue;
        }
        DBG_printf("[DIAG]   [%3u] %s  %lu\n", i, label, (unsigned long)buf[i]);
    }
    if (count > kDumpMax)
        DBG_printf("[DIAG]   ... (%u more edges not shown)\n", count - kDumpMax);
    DBG_println("[DIAG] ════════════════════════════════════════════════════════");
}

// ─────────────────────────────────────────────────────────────────────────────
// Forward declaration — defined after decode_and_print()
// ─────────────────────────────────────────────────────────────────────────────
bool manualDecodeVariant(decode_results* r, const VariantRxParams& vp);

// ─────────────────────────────────────────────────────────────────────────────
// learnMatchSlot() — compare received raw frame against every saved learned slot.
//
// Called from the CTRL_LEARNED path in decode_and_print(). The 2-stage protocol
// decoder is intentionally bypassed in learned mode — the AC brand is unsupported
// (that is the entire reason learned mode exists). Running Stage 1/2 is wasteful
// and risks false-positive protocol matches corrupting Ac_Remote state.
//
// Mode A / Mode B alignment:
//   Slots are always captured in BLE config mode (device fully awake, standard
//   IRrecv library). cmpBuf[0] is therefore always the header MARK duration.
//   At runtime the device wakes from light sleep most of the time (Mode A): the
//   header MARK is missed and local_buf[1] is the header SPACE instead.
//   We detect Mode A/B per-slot using 60% of cmpBuf[0] as the discriminator,
//   then shift the saved-buffer comparison index by +1 in Mode A — the same
//   synthetic-MARK technique used by the protocol path's decodeManual().
//
// Parameters:
//   local_buf   — non-volatile copy of ISR edge_buf[] (µs); [0] = anchor sentinel
//   local_count — number of entries including the anchor
//
// Returns: matched slot index (0..LEARN_NUM_SLOTS-1), or 0xFF if no match.
// ─────────────────────────────────────────────────────────────────────────────
static uint8_t learnMatchSlot(const uint32_t* local_buf, uint16_t local_count) {

    // gLearnCache[slot] / gLearnCacheLen[slot] are populated at boot by learnInit().
    // No NVS reads occur here — all slot data is already in RAM.

    // Matching parameters
    static const uint8_t  kMatchTolPct = 40;   // ±40% per-edge percentage window
    static const uint16_t kMatchDelta  = 100;  // ±100 µs absolute floor (TSOP jitter)
    static const uint8_t  kMatchMinPct = 85;   // ≥85% of compared edges must match
    static const int8_t   kLenSlack    = 5;    // ±5 edges length tolerance

    if (local_count < 2) return 0xFF;
    const uint16_t rxLen = local_count - 1u;   // real edges; [0] is anchor sentinel

    // ── Best-match tracking ───────────────────────────────────────────────────
    // Loop through ALL saved slots and return the one with the HIGHEST match
    // percentage (not the first one that passes the threshold).
    //
    // WHY: Adjacent AC temperature slots (e.g. COOL_19 vs COOL_20) differ by
    // only 2-4 edges out of ~116. Both score ≥97% against the received frame.
    // First-match would always return the lowest-indexed slot. Best-match
    // returns the correct slot because the exact slot scores 100% while all
    // others score slightly less.
    uint8_t  bestSlot  = 0xFF;
    uint16_t bestCount = 0;    // highest matchCount seen across all slots
    uint16_t bestTotal = 0;    // totalEdges for the best slot (for final threshold)

    for (uint8_t slot = 0; slot < LEARN_NUM_SLOTS; slot++) {
        if (gSlotState[slot] != SLOT_SAVED) continue;

        // ── Read saved slot from RAM cache (populated at boot by learnInit()) ────
        // gLearnCacheLen[slot] == 0 means the cache entry is invalid; skip the slot
        // rather than falling back to NVS so that matching latency stays bounded.
        const uint16_t savedLen = gLearnCacheLen[slot];
        if (savedLen == 0u || savedLen > LEARN_MAX_RAWLEN) continue;
        // gLearnCache[slot][0] = header MARK (µs), [1] = header SPACE, [2..] = data

        // ── Try 5 alignments (cs = 0 … 4) ───────────────────────────────────────────
        //
        //  cs=0  Mode B — device was AWAKE, ISR captured the first MARK directly.
        //                 local[1] == stored[0].
        //
        //  cs=1  Mode A standard — 1 edge missed.
        //                 Header MARK > GPIO_STABILIZE_US (e.g. LG 8500µs, Samsung
        //                 4500µs, Mitsubishi 3400µs).  ISR re-attaches while the long
        //                 MARK is still ongoing; anchor fires at its RISING edge.
        //                 local[1] == stored[1] (header SPACE).
        //
        //  cs=2…4  Mode A short-preamble — N edges missed (N = 2, 3, or 4).
        //                 DAIKIN-family preamble bits are ~430 µs — shorter than
        //                 GPIO_STABILIZE_US (500 µs) plus CPU wake latency (~300 µs).
        //                 Total re-attach time ≈ 800–900 µs, which can span 1–2 full
        //                 preamble bit-pairs (each ~860 µs).  Empirically the device
        //                 misses 4 stored edges (MARK1+SPACE1+MARK2+SPACE2), so the
        //                 ISR starts at stored[4] and cs=4 is the winning alignment.
        //                 cs=2 and cs=3 cover intermediate wake-latency scenarios.
        //
        // WHY TRYING ALL IS SAFE:
        //   The CORRECT alignment always produces the highest per-slot score because
        //   it compares identical values throughout.  Wrong alignments shift the
        //   comparison by 1–4 positions, causing cascading mismatches especially at
        //   the large inter-section gap values (25 ms, 35 ms), and score significantly
        //   lower.  Best-match-across-all-slots then returns the slot with the highest
        //   score — the correct alignment wins automatically.
        //
        // Double-frame detection stays inside the loop: old blobs (savedLen ≈ 2×rxLen)
        // may still be in NVS until every slot is re-learned with current firmware.
        //
        // Cost: 5 comparison passes per slot — negligible on ESP32-C5.

        uint16_t slotBestCount = 0;
        uint16_t slotBestTotal = 0;

        for (uint8_t cs = 0; cs <= 4u; cs++) {
            if (savedLen <= (uint16_t)cs) continue;
            const uint16_t cmpLen = savedLen - (uint16_t)cs;

            // ── Length check with double-frame detection ──────────────────────
            const int16_t lenDiff  = (int16_t)rxLen - (int16_t)cmpLen;
            uint16_t      effCmpLen = cmpLen;

            if (lenDiff < -(int16_t)kLenSlack) {
                // rxLen << cmpLen — check for double-frame: cmpLen ≈ 2 × rxLen
                const int16_t halfDiff = (int16_t)rxLen - (int16_t)(cmpLen / 2u);
                if (halfDiff >= -(int16_t)kLenSlack && halfDiff <= (int16_t)kLenSlack)
                    effCmpLen = rxLen;   // compare first frame only
            }

            const int16_t effDiff = (int16_t)rxLen - (int16_t)effCmpLen;
            if (effDiff < -(int16_t)kLenSlack || effDiff > (int16_t)kLenSlack) continue;

            // ── Edge-by-edge tolerance comparison ────────────────────────────
            const uint16_t totalEdges = (rxLen < effCmpLen) ? rxLen : effCmpLen;
            uint16_t matchCount = 0;

            for (uint16_t i = 0; i < totalEdges; i++) {
                const uint32_t rx  = local_buf[i + 1u];          // +1: skip anchor
                const uint32_t sv  = gLearnCache[slot][i + (uint16_t)cs];   // cs offsets alignment
                const uint32_t tol = ((uint32_t)sv * kMatchTolPct / 100u > kMatchDelta)
                                      ? (uint32_t)sv * kMatchTolPct / 100u
                                      : (uint32_t)kMatchDelta;
                const uint32_t dif = (rx > sv) ? (rx - sv) : (sv - rx);
                if (dif <= tol) matchCount++;
            }

            if (matchCount > slotBestCount) {
                slotBestCount = matchCount;
                slotBestTotal = totalEdges;
            }
        }  // end cs loop (0 = Mode B, 1 = Mode A)

        // Track best match across all slots (do not return early)
        if (slotBestCount > bestCount) {
            bestCount = slotBestCount;
            bestTotal = slotBestTotal;
            bestSlot  = slot;
        }
    }

    // ── Final threshold gate ──────────────────────────────────────────────────
    // Accept the best-matching slot only if it meets the minimum match rate.
    if (bestSlot != 0xFF && bestTotal > 0) {
        const uint16_t required = (uint16_t)((uint32_t)bestTotal * kMatchMinPct / 100u);
        if (bestCount >= required) {
            DBG_printf("[LEARN RX] Best match: Slot %d (%s)  %u/%u edges (%.0f%%)\n",
                       bestSlot, kLearnSlotNames[bestSlot],
                       bestCount, bestTotal,
                       100.0f * (float)bestCount / (float)bestTotal);
            return bestSlot;
        }
        DBG_printf("[LEARN RX] No match — best was Slot %d (%s) at %u/%u (%.0f%% < %d%%)\n",
                   bestSlot, kLearnSlotNames[bestSlot],
                   bestCount, bestTotal,
                   100.0f * (float)bestCount / (float)bestTotal,
                   kMatchMinPct);
    }
    return 0xFF;
}

// ─────────────────────────────────────────────────────────────────────────────
// decode_and_print() — called from loop() after STATE_DONE
// ─────────────────────────────────────────────────────────────────────────────
// Two-stage decode strategy:
//   Stage 1 — Library decode via decodeManual() (injected buffer + IRrecv::decode)
//   Stage 2 — Manual threshold decoder if Stage 1 fails or returns RC6 ≤ 4 bits
//             (RC6 with bits≤4 is a known false positive on the TEKNOPOINT header)
// Final gate — TEKNOPOINT checksum: ensures only valid frames reach application logic
// ─────────────────────────────────────────────────────────────────────────────
void decode_and_print(void) {

    // ── Snapshot volatile ISR buffer under mutex ──────────────────────────────
    // Copy to a local non-volatile buffer before processing.
    // The mutex makes the copy atomic — no risk of the ISR modifying edge_buf
    // mid-copy even though cap_state == STATE_DONE prevents new ISR writes.
    //
    // static: keeps MAX_EDGES×4 = 3600 bytes off the task stack.
    // Safe because decode_and_print() is only called from loop() — never
    // re-entered, never called from an ISR or a parallel task.
    static uint32_t local_buf[MAX_EDGES];
    uint16_t local_count = 0;

    portENTER_CRITICAL(&mux);
    local_count = edge_count;
    for (uint16_t i = 0; i < local_count; i++)
        local_buf[i] = edge_buf[i];
    portEXIT_CRITICAL(&mux);

    DBG_printf("\n════ IR FRAME CAPTURED — %d edges ════\n", local_count);

    // ── Wake latency report ───────────────────────────────────────────────────
    print_latency_report(local_count);

    // ── Hard mode branch — CTRL_PROTOCOL uses the 2-stage library decoder;
    // CTRL_LEARNED bypasses it entirely and goes straight to slot matching.
    // The two paths share nothing: mixing them risks false-positive protocol
    // matches corrupting Ac_Remote state with wrong power/temp values.
    if (gCtrlMode == CTRL_PROTOCOL) {

    // ─────────────────────────────────────────────────────────────────────────
    // Stage 1: Library decode
    // Look up per-variant parameters first; apply tolerance before decoding.
    // decodeManual() injects local_buf into _IRrecv::params.rawbuf and calls
    // IRrecv::decode(). After this call — whether it succeeded or failed —
    // decode_res.rawbuf still points to our valid buffer, so Stage 2 can read it.
    // ─────────────────────────────────────────────────────────────────────────
    DBG_println("── Decode attempt ──");
    const VariantRxParams& vp = variantRxParams();
    irrecv_manual.setTolerance(vp.tolerancePct);   // per-decode, variant-specific

    bool          decoded      = irrecv_manual.decodeManual(local_buf, local_count, &decode_res);
    bool          manual_rescue = false;
    decode_type_t stage1_result = decoded ? decode_res.decode_type : UNKNOWN; // captured for diagnostics

    // ── Always-on decode diagnostic ───────────────────────────────────────────
    // Prints on every frame — success or failure — so you can compare them.
    {
        uint16_t mab_thr   = (vp.hdrMarkUs > 0) ? (uint16_t)(vp.hdrMarkUs * 6u / 10u) : 2000U;
        bool     is_mode_b = (local_count >= 2 && local_buf[1] > mab_thr);
        uint16_t expected  = (vp.totalBits > 0) ? (uint16_t)(vp.totalBits * 2u + 2u) : 0u;

        DBG_printf("[DIAG] Stage1=%-14s  edges=%u  expected=%u  Mode=%s\n",
                   typeToString(stage1_result).c_str(),
                   local_count, expected,
                   is_mode_b ? "B(awake)" : "A(sleep)");
        DBG_printf("[DIAG] edge[1]=%luµs  edge[2]=%luµs  threshold=%uµs\n",
                   (unsigned long)local_buf[1],
                   (local_count > 2) ? (unsigned long)local_buf[2] : 0UL,
                   mab_thr);

        if (vp.totalBits > 0 && vp.spaceThreshUs > 0) {
            uint16_t threshTk = vp.spaceThreshUs / kRawTick;
            DBG_print("[DIAG] Bit spaces (rawbuf): ");
            for (uint8_t b = 0; b < 8 && b < vp.totalBits; b++) {
                uint16_t spIdx = (uint16_t)(4u + b * 2u);
                if (spIdx >= _IRrecv::params.rawlen) break;
                uint16_t sp = _IRrecv::params.rawbuf[spIdx];
                DBG_printf("b%u=%uµs(%c) ", b, (uint32_t)sp * kRawTick,
                           (sp > threshTk) ? '1' : '0');
            }
            DBG_println("---");
        }
    }

    // ── Protocol filter ───────────────────────────────────────────────────────
    // If the library decoded a different protocol than the configured variant's
    // expected one, treat Stage 1 as failed and fall through to Stage 2.
    // UNKNOWN in the table means "accept any protocol" (stubs, variable-length).
    bool proto_mismatch = decoded
        && (vp.protocol != UNKNOWN)
        && (decode_res.decode_type != vp.protocol);
    if (proto_mismatch) {
        decoded = false;
        DBG_printf("[decode] Protocol mismatch: library=%s  expected=%s — trying Stage 2\n",
                   typeToString(decode_res.decode_type).c_str(),
                   typeToString(vp.protocol).c_str());
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Stage 2: Manual variant rescue
    // Triggered when:
    //   a) Library returned false — timing corruption pushed bits outside tolerance
    //   b) Library returned a protocol mismatch (wrong decode for this variant)
    //   c) Library returned RC6 with bits≤4 — known false positive on some headers
    //      (minimum real RC6 = 20 bits)
    //
    // manualDecodeVariant() reads decode_res.rawbuf (our injected buffer),
    // extracts totalBits using vp.spaceThreshUs, then validates via decodeToState()
    // (or byte-sum checksum for TEKNOPOINT which has no library AC class).
    //   - Pass → valid frame, decoded = true
    //   - Fail → genuine noise, frame discarded silently
    // totalBits == 0 means Stage 2 is disabled for this variant (variable-length,
    // stub, clock-encoded, or inverted-encoding protocols).
    // ─────────────────────────────────────────────────────────────────────────
    bool is_rc6_fp = decoded && (decode_res.decode_type == RC6 && decode_res.bits <= 4);
    if (!decoded || is_rc6_fp) {
        if (is_rc6_fp) decoded = false;  // RC6 result is invalid — reset before rescue
        if (vp.totalBits > 0 && manualDecodeVariant(&decode_res, vp)) {
            decoded       = true;
            manual_rescue = true;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Output
    // ─────────────────────────────────────────────────────────────────────────
    if (decoded) {

        if (manual_rescue)
            DBG_println("[Stage 2] Manual threshold decoder rescued this frame.");

        // ── Timestamp ─────────────────────────────────────────────────────────
        // WiFi is off during IR wake; uses time from last NTP sync.
        char _tsbuf[20];
        struct tm _ti;
        if (getLocalTime(&_ti, 0)) strftime(_tsbuf, sizeof(_tsbuf), "%Y-%m-%dT%H:%M:%S", &_ti);
        else                       strncpy(_tsbuf, "null", sizeof(_tsbuf));

        // ── Universal AC state extraction ─────────────────────────────────────
        // IRAcUtils::decodeToState() normalises power/mode/temp/fan into a
        // stdAc::state_t for any protocol the library has an AC class for.
        // Returns false when the protocol has no AC class (e.g. TEKNOPOINT set
        // by the Stage-2 manual rescue path) — fall back to IRTcl112Ac in that case.
        stdAc::state_t ac_state_u;
        bool extracted = IRAcUtils::decodeToState(&decode_res, &ac_state_u);

        if (extracted) {
            auto modeToStr = [](stdAc::opmode_t m) -> String {
                switch (m) {
                    case stdAc::opmode_t::kCool: return "cool";
                    case stdAc::opmode_t::kHeat: return "heat";
                    case stdAc::opmode_t::kDry:  return "dry";
                    case stdAc::opmode_t::kAuto: return "auto";
                    case stdAc::opmode_t::kFan:  return "fan";
                    default:                     return "cool";
                }
            };
            auto fanToStr = [](stdAc::fanspeed_t f) -> String {
                switch (f) {
                    case stdAc::fanspeed_t::kLow:    return "Low";
                    case stdAc::fanspeed_t::kMedium: return "Med";
                    case stdAc::fanspeed_t::kHigh:   return "High";
                    default:                         return "Auto";
                }
            };
            Ac_Remote.valid     = true;
            Ac_Remote.power     = ac_state_u.power ? "ON" : "OFF";
            Ac_Remote.mode      = modeToStr(ac_state_u.mode);
            Ac_Remote.temp      = (int)ac_state_u.degrees;
            Ac_Remote.fan       = fanToStr(ac_state_u.fanspeed);
            Ac_Remote.timestamp = String(_tsbuf);
            Ac_Remote.epochTime = time(nullptr);
            Ac_Remote.protocol  = typeToString(decode_res.decode_type);
            if (Ac_Remote.irCount < UINT32_MAX) Ac_Remote.irCount++;
            acPower = ac_state_u.power;
            acMode  = Ac_Remote.mode;
        } else {
            // Frame decoded but library has no AC class for this protocol —
            // cannot extract structured state.  Ac_Remote and irCount unchanged.
            DBG_printf("[IR] Decoded as %s but no AC class — skipping state extraction\n",
                       typeToString(decode_res.decode_type).c_str());
        }
        // ─────────────────────────────────────────────────────────────────────

        uint32_t now = millis();
        DBG_printf("Timestamp  : %06u.%03u\n", now / 1000, now % 1000);
        DBG_printf("Protocol   : %s\n", Ac_Remote.protocol.c_str());
        DBG_printf("Power      : %s\n", Ac_Remote.power.c_str());
        DBG_printf("Temp       : %d C\n", Ac_Remote.temp);

        if (decode_res.overflow)
            DBG_printf("[WARN] Buffer overflow — truncated at %d edges\n", IR_LIB_BUF_SIZE);

        // Full library output — protocol, code, AC state string, source code
        DBG_println("Library    : v" _IRREMOTEESP8266_VERSION_STR);
        DBG_print(resultToHumanReadableBasic(&decode_res));

        String ac_state = IRAcUtils::resultAcToString(&decode_res);
        if (ac_state.length())
            DBG_println("AC State   : " + ac_state);

        DBG_println(resultToSourceCode(&decode_res));

    } else {
        DBG_println("[SKIP] Frame discarded — both decoders failed.");
        dump_decode_failure(local_buf, local_count, vp, stage1_result);
    }

    } else {
        // ── CTRL_LEARNED: slot matching ───────────────────────────────────────
        // Protocol library decode intentionally skipped — see learnMatchSlot().

        char _tsbuf[20];
        struct tm _ti;
        if (getLocalTime(&_ti, 0)) strftime(_tsbuf, sizeof(_tsbuf), "%Y-%m-%dT%H:%M:%S", &_ti);
        else                       strncpy(_tsbuf, "null", sizeof(_tsbuf));

        const uint8_t matchedSlot = learnMatchSlot(local_buf, local_count);

        if (matchedSlot != 0xFF) {
            Ac_Remote.valid     = true;
            Ac_Remote.timestamp = String(_tsbuf);
            Ac_Remote.epochTime = time(nullptr);
            if (Ac_Remote.irCount < UINT32_MAX) Ac_Remote.irCount++;

            if (matchedSlot == LEARN_SLOT_OFF) {
                Ac_Remote.power    = "OFF";
                Ac_Remote.protocol = "LEARNED_OFF";
                acPower            = false;
                DBG_printf("[IR] Learned match: LEARNED_OFF  irCount=%lu\n",
                           (unsigned long)Ac_Remote.irCount);
            } else {
                const int temp     = 16 + (int)(matchedSlot - LEARN_SLOT_COOL_16);
                Ac_Remote.power    = "ON";
                Ac_Remote.temp     = temp;
                Ac_Remote.mode     = "cool";
                Ac_Remote.protocol = String("LEARNED_") + kLearnSlotNames[matchedSlot];
                acPower            = true;
                acMode             = "cool";
                DBG_printf("[IR] Learned match: %s  temp=%d  irCount=%lu\n",
                           Ac_Remote.protocol.c_str(), temp,
                           (unsigned long)Ac_Remote.irCount);
            }
        } else {
            // No slot matched — user pressed something we could not identify.
            // Still bump irCount so overwrite detection works during an active event.
            if (Ac_Remote.irCount < UINT32_MAX) Ac_Remote.irCount++;
            Ac_Remote.valid = true;
            DBG_printf("[IR] Learned: no slot match — irCount bumped to %lu\n",
                       (unsigned long)Ac_Remote.irCount);
        }
    }  // end CTRL_LEARNED

    DBG_println("═══════════════════════════════════════\n");
}


// ─────────────────────────────────────────────────────────────────────────────
// manualDecodeVariant()
// ─────────────────────────────────────────────────────────────────────────────
// Variant-parameterised manual threshold decoder — replaces manualDecodeTeknopoint().
// Called when Stage 1 library decode fails, returns wrong protocol, or returns an
// RC6 false positive.  Disabled (totalBits==0) for variable-length, stub, clock-
// encoded, and inverted-encoding protocols (see kVariantRx[] table).
//
// rawbuf layout (set by decodeManual before calling IRrecv::decode()):
//   [0]      = 0              (dummy; kStartOffset=1 skips it)
//   [1]      = injected MARK  (in half-µs ticks = hdrMarkUs / kRawTick)
//   [2]      = header SPACE   (in ticks)
//   [3]      = bit-0 MARK     (in ticks)
//   [4]      = bit-0 SPACE    (in ticks)  ← threshold applied here
//   [5]      = bit-1 MARK     ...
//   [6]      = bit-1 SPACE    ← threshold applied here
//   [3+2n]   = bit-n MARK
//   [4+2n]   = bit-n SPACE    ← threshold applied here
//
// Bit encoding convention (matches Teknopoint and most AC protocols):
//   space > threshTicks → 1-bit   (LSB first)
//   space ≤ threshTicks → 0-bit
//
// Validation:
//   TEKNOPOINT: no library AC class — byte-sum checksum (sum[0..12] == byte[13])
//   All others: IRAcUtils::decodeToState() — library validates structure internally
//
// Returns: true  → r->state[] / decode_type / bits populated with valid data
//          false → validation failed (genuine noise or inverted-encoding protocol)
// ─────────────────────────────────────────────────────────────────────────────
bool manualDecodeVariant(decode_results* r, const VariantRxParams& vp) {
    // Need: dummy[0] + header[1,2] + totalBits bit-pairs starting at [3]
    // Minimum rawlen = 2 + totalBits * 2 + 1 (rawlen is 1-based length)
    const uint16_t kRequired = (uint16_t)(2 + vp.totalBits * 2 + 1);
    if (r->rawlen < kRequired) return false;

    // Verify the injected header MARK is within tolerance of the variant's expected value.
    // rawbuf values are in half-µs ticks (kRawTick = 2).
    const uint16_t hdrTicks = vp.hdrMarkUs / kRawTick;
    const uint16_t hdrMin   = (uint16_t)((uint32_t)hdrTicks * (100u - vp.tolerancePct) / 100u);
    const uint16_t hdrMax   = (uint16_t)((uint32_t)hdrTicks * (100u + vp.tolerancePct) / 100u);
    if (r->rawbuf[1] < hdrMin || r->rawbuf[1] > hdrMax) return false;

    // Extract totalBits bits LSB-first into r->state[] using space threshold.
    // Space for bit n is at rawbuf index: 4 + (n * 2).
    const uint16_t threshTicks = vp.spaceThreshUs / kRawTick;
    memset(r->state, 0, kStateSizeMax);
    for (uint16_t bit = 0; bit < vp.totalBits; bit++) {
        const uint16_t spaceIdx = (uint16_t)(4 + bit * 2);
        if (spaceIdx >= r->rawlen) return false;
        if (r->rawbuf[spaceIdx] > threshTicks)
            r->state[bit / 8] |= (uint8_t)(1u << (bit % 8));
    }

    r->decode_type = vp.protocol;
    r->bits        = vp.totalBits;

    // Validate the extracted data via the library's AC state extraction.
    // If the library can parse a valid AC state from the extracted bytes, the frame is
    // accepted.  Wrong bit-ordering or corrupted data will cause this to return false.
    stdAc::state_t ac_state;
    return IRAcUtils::decodeToState(r, &ac_state);
}

// Forward declarations — implemented in files included after IR_RECEIVER.h
void battery_mode_report_cycle();   // MQTT.h
// portal_button_held() removed — device is buttonless (portal fires on POWERON)
void run_config_portal();           // CONFIG_PORTAL.h

// ─────────────────────────────────────────────
// ir_receiver_setup()
// ─────────────────────────────────────────────
void ir_receiver_setup(void) {
    // MySerial (UART1, GPIO11/12) is already begun in setup() before this call.

    // Sanity-check: verify the compiler packs bit fields as the library expects
    // and that endianness matches. This is a one-time check from IRutils.
    assert(irutils::lowLevelSanityCheck() == 0);

    DBG_println("IR Hybrid Sleep+Decode — ESP32-C5");
    DBG_printf("GPIO %d | Timeout %dms | Stabilize %dµs | LibBuf %d\n\n",
                    IR_RECV_PIN, TIMEOUT_MS, GPIO_STABILIZE_US, IR_LIB_BUF_SIZE);

    // ── Configure IRrecvManual decoder ─────────────────────────────────────────
    // Tolerance is now set per-decode inside decode_and_print() via variantRxParams()
    // so that each variant uses its own configured value from kVariantRx[].
    // IR_DECODE_TOLERANCE (35%) is kept as the default used in the kVariantRx[] table.
    // DO NOT call irrecv_manual.enableIRIn() — that would install the library's
    // GPIO ISR and conflict with our gpio_edge_isr.

    // ── Configure IR receive pin ───────────────────────────────────────────────
    // INPUT_PULLUP because TSOP38238 output is open-drain; pull-up keeps pin
    // HIGH (idle) and lets the TSOP pull it LOW during IR reception.
    pinMode(IR_RECV_PIN, INPUT_PULLUP);

    // ── Configure hardware timeout timer ──────────────────────────────────────
    // Runs at 1MHz (1µs/tick). The timeout ISR fires after TIMEOUT_MS with no edges,
    // signalling end-of-frame. Timer is stopped until the first edge arrives.
    timeout_timer = timerBegin(TIMER_FREQ_HZ);
    assert(timeout_timer != NULL);
    timerAttachInterrupt(timeout_timer, &timeout_isr);
    timerStop(timeout_timer);

    // ── Attach edge ISR for initial capture (before first sleep) ──────────────
    attachInterrupt(digitalPinToInterrupt(IR_RECV_PIN), gpio_edge_isr, CHANGE);

    DBG_println("Ready. Sleeping in 3 seconds — press remote button after that.");
    DBG_println("Serial: TX=GPIO11 RX=GPIO12 115200 baud\n");
    delay(300);

  
}

// ─────────────────────────────────────────────
// ir_receiver_loop()
// ─────────────────────────────────────────────

void ir_receiver_loop(void) {
    switch (app_state) {

        case APP_GO_SLEEP:
            // Unsubscribe from TWDT before halting the CPU.
            // The hardware WDT counter ticks even during light sleep — if the task
            // were still registered it would fire mid-sleep and cause a false panic.
            wdt_stop();
            // Reset capture ISR state and enter light sleep.
            // enter_light_sleep() blocks here until IR signal or periodic timer wakes the CPU.
            // No delay() — CPU is genuinely halted, burning minimal power.
            resume_capture();
            enter_light_sleep();
            // Re-register immediately on wake and reset the timer so the full
            // WDT_TIMEOUT_SEC window is available for the post-wake work.
            wdt_start();
            // ── CPU resumes here — check what caused the wake ──────────────
            {
                esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

                if (cause == ESP_SLEEP_WAKEUP_TIMER) {
                    // Periodic report: WiFi on → MQTT check → SHT20 read → publish → WiFi off
                    DBG_println("[BATTERY] Timer wake — running report cycle");
                    DBG_flush();
                    battery_mode_report_cycle();    // defined in MQTT.h
                    // Do NOT open IR awake window — go straight back to sleep
                    app_state = APP_GO_SLEEP;
                    break;
                }

                // Portal is now buttonless — fires automatically on ESP_RST_POWERON.
                // GPIO wake here means IR only; open the 5-second awake window.
                // GPIO (IR) wakeup → open the 5-second awake window.
                // The first frame may still be arriving (STATE_DONE not set yet)
                // — APP_AWAKE handles that.
                awake_since = millis();
                app_state   = APP_AWAKE;
                 esp_task_wdt_reset();   // ← add here
            }
            break;

        case APP_AWAKE:
            // ── New complete frame ready? ──────────────────────────────────
            if (cap_state == STATE_DONE) {
                decode_and_print();
                 esp_task_wdt_reset();   // ← add here

                // Re-arm the ISR immediately WITHOUT sleeping.
                // This allows the next remote button press to be captured
                // during the remaining awake window.
                resume_capture();
                 esp_task_wdt_reset();   // ← add here
                // Reset the 5-second window on every successfully received frame.
                // User can keep pressing buttons; sleep only after 5s of silence.
                awake_since = millis();
            }
 esp_task_wdt_reset();   // ← add here
            // ── 1-second silence window expired → go back to sleep ──────────
            if (millis() - awake_since >= AWAKE_WINDOW_MS) {
                DBG_println("No IR for 1 s — entering light sleep...");
                DBG_flush();
                // ── Persist IR RX state to NVS before sleeping ───────────────
                // Only write if a valid frame was decoded this wake cycle.
                // Skipped if no IR was decoded (spurious GPIO wake).
                if (Ac_Remote.valid) {
                    nvs_save_ir_state(Ac_Remote.temp, Ac_Remote.power,
                                      Ac_Remote.timestamp, Ac_Remote.irCount);
                }
                app_state = APP_GO_SLEEP;
            }
            break;
    }
}
