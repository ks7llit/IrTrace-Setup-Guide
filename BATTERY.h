#pragma once
#include <Arduino.h>

// ── Battery voltage divider on GPIO4 ─────────────────────────────────────────
// Hardware: 10MΩ (R1, high side) + 2MΩ (R2, low side) to GND
// Scale factor: (R1 + R2) / R2 = 6.0
#define BAT_ADC_PIN  4
#define BAT_R1       10000000.0f   // 10 MΩ
#define BAT_R2        2000000.0f   //  2 MΩ

// Calibration factor derived from multimeter measurement:
//   Multimeter actual : 3.495 V
//   ADC-derived       : 3.476 V  → factor = 3.495 / 3.476 = 1.0055
// Re-measure and update if resistors or board are changed.
#define BAT_CAL_FACTOR 1.0065f

// ADC_0db attenuation: full-scale ~1.1V
// ADC pin sees ~550–600mV (3.3–3.6V battery through 6x divider) so
// ADC_0db uses ~55% of the ADC range vs ~18% with ADC_11db — far better resolution.
#define BAT_ATTENUATION  ADC_0db

// Settle time (ms) before sampling — needed after light-sleep wake-up
// so the 100nF input cap on GPIO4 can recharge through the 10MΩ divider.
#define BAT_SETTLE_MS    50

// Dummy reads before real sampling — flushes ADC pipeline after settle.
#define BAT_DUMMY_READS  5
#define BAT_DUMMY_DLY_MS 5

// 64 samples with 2ms gap: high-impedance source needs inter-sample time
// for the input cap to recharge; gaps make samples genuinely independent.
#define BAT_SAMPLES      64
#define BAT_SAMPLE_DLY_MS 2

// ER14505 voltage range for percentage mapping (3.3V buck-regulated system)
#define BAT_VOLT_MAX  3.65f   // 100 %
#define BAT_VOLT_MIN  3.30f   //   0 %

// ── Internal: averaged ADC read ───────────────────────────────────────────────
static float _bat_adc_avg() {
    // Settle: let input cap charge through high-impedance divider
    delay(BAT_SETTLE_MS);

    // Dummy reads to flush ADC pipeline
    for (uint8_t i = 0; i < BAT_DUMMY_READS; i++) {
        analogReadMilliVolts(BAT_ADC_PIN);
        delay(BAT_DUMMY_DLY_MS);
    }

    uint32_t sum = 0;
    for (uint8_t i = 0; i < BAT_SAMPLES; i++) {
        sum += analogReadMilliVolts(BAT_ADC_PIN);
        delay(BAT_SAMPLE_DLY_MS);
    }
    return (float)sum / BAT_SAMPLES;
}

// ── battery_setup() ───────────────────────────────────────────────────────────
// Call once in setup(). Configures ADC resolution and per-pin attenuation.
// ADC_0db is used because the battery divider output is ~550–600mV —
// well within the 0–1.1V full-scale range, giving maximum resolution.
void battery_setup() {
    analogReadResolution(12);
    analogSetPinAttenuation(BAT_ADC_PIN, BAT_ATTENUATION);
}

// ── battery_read_voltage() ────────────────────────────────────────────────────
// Returns calibrated battery voltage in volts.
// Settle + dummy reads + 64 averaged samples are done on every call so
// the reading is reliable after both cold boot and light-sleep wake-up.
float battery_read_voltage() {
    float adc_mV = _bat_adc_avg();
    return adc_mV * ((BAT_R1 + BAT_R2) / BAT_R2) / 1000.0f * BAT_CAL_FACTOR;
}

// ── battery_get_percentage() ──────────────────────────────────────────────────
// Returns battery percentage 0–100 (clamped).
// Non-linear lookup table matches the real ER14505 discharge curve;
// linear interpolation is applied between each pair of breakpoints.
uint8_t battery_get_percentage(float voltage) {
    if (voltage >= BAT_VOLT_MAX) return 100;
    if (voltage <= BAT_VOLT_MIN) return 0;

    struct Point { float v; uint8_t pct; };
    static const Point table[] = {
        {3.65f, 100},
        {3.60f,  85},
        {3.55f,  70},
        {3.50f,  55},
        {3.45f,  40},
        {3.40f,  25},
        {3.35f,  10},
        {3.30f,   0},
    };
    const int n = sizeof(table) / sizeof(table[0]);

    for (int i = 0; i < n - 1; i++) {
        if (voltage <= table[i].v && voltage >= table[i + 1].v) {
            float ratio = (voltage - table[i + 1].v) / (table[i].v - table[i + 1].v);
            int pct = table[i + 1].pct + (int)roundf((table[i].pct - table[i + 1].pct) * ratio);
            if (pct > 100) pct = 100;
            if (pct < 0)   pct = 0;
            return (uint8_t)pct;
        }
    }
    return 0;
}
