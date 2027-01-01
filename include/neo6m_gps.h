// u-blox NEO-6M on a serial port.
#pragma once
#include <Arduino.h>
#include "config.h"
#include "neo6m.h"

class Neo6mGps : public rover::Gps {
 public:
  void begin() { Serial1.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX); }

  bool read(rover::GpsFix& out, uint32_t nowMs) override {
    bool fresh = false;
    while (Serial1.available()) {
      if (reader_.feed(Serial1.read(), out.position)) {
        out.timeMs = nowMs;
        fresh = true;
      }
      if (reader_.sawMessage) { messages_++; reader_.sawMessage = false; }
    }
    // Every 5 s: fewer than 4 messages a second means the GPS is on its start-up settings (1 a second).
    if (nowMs - lastCheck_ >= 5000) {
      lastCheck_ = nowMs;
      perSecond = messages_ / 5.0f;
      messages_ = 0;
      if (perSecond < 4) rover::sendNeo6mSettings([](const uint8_t* d, int n) { Serial1.write(d, n); });
    }
    return fresh;
  }
  float perSecond = 0;

 private:
  rover::RmcReader reader_;
  int messages_ = 0;
  uint32_t lastCheck_ = 0;
};
