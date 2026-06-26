
#include <Wire.h>
#include "DFRobot_SHT20.h"

// SHT20 on default I²C address (0x40)
DFRobot_SHT20 sht20(&Wire, SHT20_I2C_ADDR);

void sht20_setup() {
    Wire.begin(8, 9);
    // 50 ms per-transaction I²C timeout.
    // Prevents an indefinite block if SCL is held low by a sensor fault or
    // wiring problem.  DFRobot_SHT20 I²C transactions complete in < 10 ms
    // under normal conditions — 50 ms gives 5× margin while catching real faults.
    // On timeout the library returns 255.0 / 999.0; sht20_check() treats those
    // as errors and the caller falls back gracefully.
    Wire.setTimeOut(50);
    sht20.initSHT20();
    delay(100);
    DBG_println("[SHT20] Initialized");
}

// Fills *temp_c (°C) and *humidity (% RH).
// Returns immediately — readings take ~85 ms inside the library.
void sht20_read(float* temp_c, float* humidity) {
    *humidity = sht20.readHumidity();
    *temp_c   = sht20.readTemperature();
}

// Returns true if the sensor is responding and both readings are sane.
// The DFRobot SHT20 library returns 255.0 or 999.0 on I2C failure — both
// are caught by the >= 200.0f threshold, making the check library-version agnostic.
bool sht20_check() {
    float temp_c, humidity;
    sht20_read(&temp_c, &humidity);
    return (temp_c < 200.0f && humidity < 200.0f);
}
