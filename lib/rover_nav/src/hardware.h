// The three parts that get swapped: GPS, compass, motors.
// The simulator has fake ones. The car has real ones.
#pragma once
#include <stdint.h>
#include "geo.h"

namespace rover {

struct GpsFix {
  LatLon position;
  uint32_t timeMs = 0;     // when this position was measured, on the millis() clock
};

struct CompassReading {
  double headingDeg = 0;   // 0 = true north, 90 = east
  uint32_t timeMs = 0;
};

struct WheelPower {        // -1 = full reverse, 0 = stop, +1 = full forward
  double left = 0, right = 0;
};

class Gps {
 public:
  // Return true only when there is a NEW, valid position.
  virtual bool read(GpsFix& out, uint32_t nowMs) = 0;
};

class Compass {
 public:
  // Return true only when there is a NEW, valid heading.
  virtual bool read(CompassReading& out, uint32_t nowMs) = 0;
};

class Motors {
 public:
  virtual void set(WheelPower p) = 0;
};

}  // namespace rover
