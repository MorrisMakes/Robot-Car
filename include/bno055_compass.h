// Bosch BNO055 on its own I2C wires (Wire1), away from the multiplexer.
// Its calibration is remembered while the power is off.
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include "bno055.h"
#include "config.h"

class Bno055Compass : public rover::Compass, private rover::Bno055::Bus {
 public:
  rover::Bno055 chip{*this};

  void begin() {
    Wire1.begin(PIN_COMPASS_SDA, PIN_COMPASS_SCL, 100000);
    Wire1.setTimeOut(20);                 // a stuck compass must not hold up the motors
    uint8_t p[rover::Bno055::kProfileSize];
    store_.begin("compass", false);
    if (store_.getBytesLength("cal") == sizeof p && store_.getBytes("cal", p, sizeof p) == sizeof p) chip.useProfile(p);
  }

  bool read(rover::CompassReading& out, uint32_t nowMs) override {
    double magnetic;
    if (!chip.poll(magnetic, nowMs)) return false;
    out.headingDeg = magnetic + COMPASS_DECLINATION_DEG + COMPASS_MOUNT_DEG;
    out.timeMs = nowMs;
    lastHeading = out.headingDeg;
    return true;
  }

  // Once per start-up, when fully calibrated. Only call while the car stands still.
  void saveIfReady(uint32_t nowMs) {
    if (saved_ || !chip.worthSaving()) return;
    uint8_t p[rover::Bno055::kProfileSize];
    saved_ = true;
    if (chip.readProfile(p, nowMs, [](uint32_t ms) { delay(ms); }) && store_.putBytes("cal", p, sizeof p) == sizeof p)
      Serial.println("Compass calibration saved");
  }
  double lastHeading = 0;

 private:
  bool read(uint8_t address, uint8_t reg, uint8_t* data, int count) override {
    Wire1.beginTransmission(address);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    if ((int)Wire1.requestFrom(address, (size_t)count) != count) return false;
    for (int i = 0; i < count; i++) data[i] = Wire1.read();
    return true;
  }
  bool write(uint8_t address, uint8_t reg, const uint8_t* data, int count) override {
    Wire1.beginTransmission(address);
    Wire1.write(reg);
    Wire1.write(data, count);
    return Wire1.endTransmission() == 0;
  }
  Preferences store_;
  bool saved_ = false;
};
