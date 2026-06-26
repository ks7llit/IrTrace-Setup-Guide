#include <Arduino.h>
#include "IRsendRMT.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_task_wdt.h"   // esp_task_wdt_reset() — pet WDT after blocking RMT wait
#include <algorithm>

static const char* TAG = "IRsendRMT";

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

IRsendRMT::IRsendRMT(uint16_t IRsendPin, bool inverted, bool use_modulation)
    : IRsend(IRsendPin, inverted, use_modulation),
      _pin(IRsendPin),
      _txChannel(nullptr),
      _copyEncoder(nullptr),
      _symCount(0),
      _currentFreqHz(38000),
      _pendingMarkUs(0),
      _hasPendingMark(false),
      _suppressAutoFlush(false) {}

IRsendRMT::~IRsendRMT() {
  if (_txChannel) {
    rmt_disable(_txChannel);
    rmt_del_channel(_txChannel);
    _txChannel = nullptr;
  }
  if (_copyEncoder) {
    rmt_del_encoder(_copyEncoder);
    _copyEncoder = nullptr;
  }
}

// ---------------------------------------------------------------------------
// begin() — initialise RMT TX channel (replaces pinMode + LEDC setup)
// ---------------------------------------------------------------------------

void IRsendRMT::begin() {
  // outputOn is HIGH for normal LEDs, LOW for inverted — inherited from IRsend.
  bool invert = (outputOn == LOW);

  // ── Pre-RMT LOW guarantee ─────────────────────────────────────────────────
  // On ESP32-C5 the RMT peripheral's idle level is HIGH when not transmitting.
  // rmt_new_tx_channel() below will transfer GPIO ownership from the GPIO
  // matrix to the RMT output mux.  gpio_set_level() while the pin is still
  // in GPIO mode ensures the pad driver is explicitly LOW before the mux
  // switches, so there is zero HIGH glitch at the IR LED during init.
  // eot_level=0 (in _flushBuffer) guarantees LOW after every transmission.
  gpio_set_level(static_cast<gpio_num_t>(_pin), 0);

  rmt_tx_channel_config_t txCfg = {};
  txCfg.gpio_num             = static_cast<gpio_num_t>(_pin);
  txCfg.clk_src              = RMT_CLK_SRC_DEFAULT;
  txCfg.resolution_hz        = kRmtResolutionHz;  // 1 MHz → 1 µs per tick
  txCfg.mem_block_symbols    = 64;                 // hardware FIFO depth
  txCfg.trans_queue_depth    = 4;
  txCfg.flags.invert_out     = invert ? 1u : 0u;
  txCfg.flags.with_dma       = 0;

  ESP_ERROR_CHECK(rmt_new_tx_channel(&txCfg, &_txChannel));

  rmt_copy_encoder_config_t encCfg = {};
  ESP_ERROR_CHECK(rmt_new_copy_encoder(&encCfg, &_copyEncoder));

  // Apply default 38 kHz carrier at 33 % duty.
  _reconfigCarrier(_currentFreqHz);

  ESP_ERROR_CHECK(rmt_enable(_txChannel));
}

// ---------------------------------------------------------------------------
// enableIROut() — switch carrier frequency for protocols that need != 38 kHz
// (e.g. Daikin2 / Panasonic → 36700 Hz, TrotecESP → 36000 Hz)
// ---------------------------------------------------------------------------

void IRsendRMT::enableIROut(uint32_t freq, uint8_t /*duty*/) {
  // Library sometimes passes kHz (< 1000) and sometimes full Hz.
  // Normalise to Hz to match what the base class comment says.
  if (freq < 1000) freq *= 1000;

  if (freq != _currentFreqHz) {
    _reconfigCarrier(freq);
  }

  // Buffer is NOT reset here.  _flushBuffer() already resets _symCount,
  // _hasPendingMark, and _pendingMarkUs after every RMT transmission, so the
  // buffer is always clean at the start of a new send*() call.
  //
  // Resetting here was harmful for multi-section protocols (e.g. Samsung AC):
  // sendGeneric() calls enableIROut() once per section, so a reset here wiped
  // section 1's accumulated symbols before section 2 was added to the buffer.
}

// ---------------------------------------------------------------------------
// mark() — buffer a carrier-on period; paired with the next space() call
// ---------------------------------------------------------------------------

uint16_t IRsendRMT::mark(uint16_t usec) {
  if (usec == 0) return 0;
  _pendingMarkUs  = usec;
  _hasPendingMark = true;
  return 1;
}

// ---------------------------------------------------------------------------
// space() — complete the mark/space pair, flush on inter-frame gaps
// ---------------------------------------------------------------------------

void IRsendRMT::space(uint32_t usec) {
  if (!_hasPendingMark && usec == 0) return;

  uint32_t markUs = _hasPendingMark ? _pendingMarkUs : 0;
  _hasPendingMark = false;
  _pendingMarkUs  = 0;

  _addSymbolPair(markUs, usec);

  // Inter-frame gap detected → flush everything to RMT hardware now.
  // Auto-flush is skipped when _suppressAutoFlush is true — used by V23
  // Hitachi AC424 to prevent its 49,290 µs leader space from flushing early.
  if (!_suppressAutoFlush && usec >= kRmtGapThresholdUs) {
    _flushBuffer();
  }
}

// ---------------------------------------------------------------------------
// _reconfigCarrier() — apply new carrier to the RMT channel
// ---------------------------------------------------------------------------

void IRsendRMT::_reconfigCarrier(uint32_t freqHz) {
  rmt_carrier_config_t carrier = {};
  carrier.frequency_hz = freqHz;
  carrier.duty_cycle   = kRmtCarrierDuty;  // 33 %

  ESP_ERROR_CHECK(rmt_apply_carrier(_txChannel, &carrier));
  _currentFreqHz = freqHz;
}

// ---------------------------------------------------------------------------
// _addSymbolPair() — append one mark+space entry to _symbols[].
// ---------------------------------------------------------------------------

void IRsendRMT::_addSymbolPair(uint32_t markUs, uint32_t spaceUs) {
  if (_symCount + 4 >= kRmtSymbolBufSize) {
    _flushBuffer();
  }

  // Pre-compensate the space for carrier-cycle rounding on the mark.
  // The RMT hardware extends each mark to the nearest whole carrier cycle,
  // consuming that extra time from duration1 (the following space). Adding
  // the overshoot to duration1 cancels the steal so the actual space output
  // matches the intended spaceUs.
  uint32_t overshoot = 0;
  if (markUs > 0 && spaceUs > 0 && _currentFreqHz > 0) {
    uint32_t period  = (kRmtResolutionHz + _currentFreqHz - 1) / _currentFreqHz;
    uint32_t rounded = ((markUs + period - 1) / period) * period;
    overshoot        = rounded - markUs;
  }

  // Guard: marks exceeding the 15-bit RMT limit are clamped. No known IR
  // protocol triggers this today (max observed: Hitachi AC424 leader = 29,784 µs)
  // but log a warning so any future violation is immediately visible.
  if (markUs > kRmtMaxTickDuration)
    ESP_LOGW(TAG, "_addSymbolPair: mark %uus exceeds 15-bit limit (%u), clamping",
             markUs, kRmtMaxTickDuration);

  uint32_t markTicks  = std::min(markUs,  static_cast<uint32_t>(kRmtMaxTickDuration));
  uint32_t spaceAdj   = spaceUs + overshoot;
  uint32_t spaceChunk = std::min(spaceAdj, static_cast<uint32_t>(kRmtMaxTickDuration));
  rmt_symbol_word_t sym = {};
  sym.level0    = 1;
  sym.duration0 = static_cast<uint16_t>(markTicks);
  sym.level1    = 0;
  sym.duration1 = static_cast<uint16_t>(spaceChunk);
  _symbols[_symCount++] = sym;

  uint32_t remaining = spaceAdj - spaceChunk;

  while (remaining > 0) {
    if (_symCount + 1 >= kRmtSymbolBufSize) {
      _flushBuffer();
    }
    uint32_t d0, d1;
    if (remaining <= static_cast<uint32_t>(kRmtMaxTickDuration)) {
      // Remainder fits in one 15-bit field.  Naively taking d0=remaining, d1=0
      // creates a continuation symbol with duration1=0.  On ESP32-C5 this causes
      // a hardware glitch in the RMT output when the silence falls between two
      // active signal sections (e.g. Daikin2: kDaikin2Gap=35204µs >
      // kRmtMaxTickDuration=32767µs).  The glitch inserts a spurious edge into
      // what should be continuous silence, corrupting the inter-section gap that
      // the receiver measures → UNKNOWN decode.
      //
      // Fix: split the remainder across BOTH d0 and d1 so duration1 is never 0.
      d0 = (remaining + 1) >> 1;          // ceil half — always ≥ 1
      remaining -= d0;
      d1 = remaining;                     // floor half (≥ 0; 0 only if remaining==1)
      remaining  = 0;
    } else {
      d0 = kRmtMaxTickDuration;
      remaining -= d0;
      d1 = std::min(remaining, static_cast<uint32_t>(kRmtMaxTickDuration));
      remaining -= d1;
    }

    rmt_symbol_word_t extra = {};
    extra.level0    = 0;
    extra.duration0 = static_cast<uint16_t>(d0);
    extra.level1    = 0;
    extra.duration1 = static_cast<uint16_t>(d1);
    _symbols[_symCount++] = extra;
  }
}

// ---------------------------------------------------------------------------
// _flushBuffer() — transmit accumulated symbols via RMT hardware
// ---------------------------------------------------------------------------

void IRsendRMT::_flushBuffer() {
  if (_symCount == 0) return;

#ifdef IRTX_DEBUG_PRINT
  // ── TX frame dump ────────────────────────────────────────────────────────
  // Printed as a C-style rawData[] array matching the IRremoteESP8266 format.
  // 8 values per line, 5-char wide fields, no trailing comma.
  // Split-space continuation symbols (level0=0) are accumulated back into one
  // space value so the flat entry count matches what the receiver will see.
  // Multi-section protocols (Samsung, Daikin…) produce one block per flush.

  // Pass 1 — count flat entries so we can write "uint16_t rawData[N]" first.
  uint16_t totalEntries = 0;
  {
    uint32_t ps = 0;
    for (size_t i = 0; i < _symCount; i++) {
      const rmt_symbol_word_t& s = _symbols[i];
      if (s.level0 == 1) {
        if (ps   > 0) { totalEntries++; ps = 0; }
        if (s.duration0 > 0) totalEntries++;
        ps = s.duration1;
      } else {
        ps += (uint32_t)s.duration0 + (uint32_t)s.duration1;
      }
    }
    if (ps > 0) totalEntries++;
  }

  // Pass 2 — print values, 8 per line.
  Serial.printf("\n[TX] freq=%uHz\n", _currentFreqHz);
  Serial.printf("uint16_t rawData[%u] = {", totalEntries);
  uint16_t idx     = 0;
  uint32_t pendSpc = 0;

  auto emitVal = [&](uint32_t v) {
    if (idx % 8 == 0) Serial.printf("\n  ");
    Serial.printf("%5u", v);
    if (idx + 1 < totalEntries) Serial.printf(",");
    idx++;
  };

  for (size_t i = 0; i < _symCount; i++) {
    const rmt_symbol_word_t& s = _symbols[i];
    if (s.level0 == 1) {
      if (pendSpc > 0) { emitVal(pendSpc); pendSpc = 0; }
      if (s.duration0 > 0) emitVal((uint32_t)s.duration0);
      pendSpc = s.duration1;
    } else {
      pendSpc += (uint32_t)s.duration0 + (uint32_t)s.duration1;
    }
  }
  if (pendSpc > 0) emitVal(pendSpc);
  Serial.printf("};\n");
  // ─────────────────────────────────────────────────────────────────────────
#endif

  // rmt_copy_encoder ends transmission after exactly (_symCount * sizeof symbol)
  // bytes — no zero-sentinel is needed or wanted. Zeroing duration1 of the
  // last symbol would destroy inter-frame gaps (e.g. MITSUBISHI_AC uses a
  // 15.5 ms gap that is part of the protocol timing).

  rmt_transmit_config_t txCfg = {};
  txCfg.loop_count    = 0;   // send once
  txCfg.flags.eot_level = 0; // pin LOW (silence) after transmission

  esp_err_t err = rmt_transmit(_txChannel, _copyEncoder,
                                _symbols, _symCount * sizeof(rmt_symbol_word_t),
                                &txCfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
  } else {
    // Block until RMT hardware finishes. 2 s timeout covers even the slowest
    // multi-repeat protocol (Hitachi424 with repeats).
    err = rmt_tx_wait_all_done(_txChannel, 2000);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "rmt_tx_wait_all_done failed: %s", esp_err_to_name(err));
    }
    // Pet the WDT immediately after the blocking wait.
    // This prevents the 2 s gap from accumulating across multiple consecutive
    // _flushBuffer() calls (multi-section protocols) into a total that risks
    // a false WDT timeout.
    // Safe when the task is not subscribed (BLE config mode after wdt_stop()):
    // esp_task_wdt_reset() returns ESP_ERR_NOT_FOUND which we silently ignore.
    (void)esp_task_wdt_reset();
  }

  _symCount        = 0;
  _hasPendingMark  = false;
  _pendingMarkUs   = 0;
}
