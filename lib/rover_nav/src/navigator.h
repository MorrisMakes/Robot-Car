// Waypoint navigation for a tank-steered rover.
// The same steering code runs in the browser simulator and on the car.
#pragma once
#include "hardware.h"

namespace rover {

struct NavConfig {
  double trackWidthM = 0.13;        // left tyre middle to right tyre middle (measured)
  double maxSpeedMps = 1.0;         // wheel speed at full power (guess, measure it)
  double cruiseSpeedMps = 0.7;      // normal driving speed
  double arriveRadiusM = 2.5;       // waypoint counts as reached inside this distance
  double lookaheadM = 2.0;          // how far ahead on the planned line to aim
  double turnGain = 3.0;            // how hard to steer per radian of heading error
  double maxTurnRate = 4.0;         // radians per second
  double pivotStartDeg = 50;        // turn on the spot above this heading error
  double pivotEndDeg = 15;          // drive again below this heading error
  double gpsBlend = 0.25;           // 0..1, how much each GPS reading moves the estimate
  double maxGpsJumpM = 10;          // ignore a single reading that jumps further than this
  uint32_t gpsTimeoutMs = 2000;     // stop when the newest position is older than this
  uint32_t compassTimeoutMs = 1000; // same for the compass
  uint32_t recoverMs = 2000;        // GPS must be steady this long before driving again
};

enum class NavState : uint8_t { Idle, Driving, Turning, GpsLost, CompassLost, Done };

class Navigator {
 public:
  static constexpr int kMaxWaypoints = 64;
  NavConfig config;

  bool addWaypoint(LatLon p);
  bool removeLastWaypoint();        // only one that has not been reached
  void clearRoute();                // also stops
  void start();                     // from the first waypoint
  void stop();

  void onGps(const GpsFix& fix);
  void onCompass(const CompassReading& r);
  WheelPower update(uint32_t nowMs);  // call at a steady rate, e.g. every 20 ms

  // For going round an obstacle, when something else decides the wheel speeds.
  void wheelsDid(WheelPower p) { lastForward_ = (p.left + p.right) / 2 * config.maxSpeedMps; }
  void replanFromHere() { legSet_ = false; }   // straight to the next waypoint from where the car is now

  NavState state() const { return state_; }
  int waypointCount() const { return count_; }
  int targetIndex() const { return target_; }
  LatLon estimate() const { return frame_.toLatLon(pos_); }
  double distanceToTargetM() const { return distance_; }
  bool running() const { return active_; }

 private:
  WheelPower halt(NavState why);
  WheelPower steer(double headingError);

  LatLon waypoints_[kMaxWaypoints];
  int count_ = 0, target_ = 0;
  LocalFrame frame_;
  bool haveFix_ = false, haveCompass_ = false, active_ = false, legSet_ = false;
  Vec2 pos_, legStart_;
  double heading_ = 0, distance_ = 0, lastForward_ = 0;
  uint32_t lastFixMs_ = 0, goodSinceMs_ = 0, lastCompassMs_ = 0, lastUpdateMs_ = 0;
  int jumps_ = 0;
  bool pivoting_ = false;
  NavState state_ = NavState::Idle;
};

// Reads the sensors, runs the navigator, drives the motors. Same loop everywhere.
class RoverLoop {
 public:
  RoverLoop(Gps& g, Compass& c, Motors& m) : gps_(g), compass_(c), motors_(m) {}
  Navigator nav;
  // Pass sticks to drive by hand. Leave it out and the navigator drives.
  void tick(uint32_t nowMs, const WheelPower* sticks = nullptr) {
    GpsFix fix;
    CompassReading heading;
    if (gps_.read(fix, nowMs)) nav.onGps(fix);
    if (compass_.read(heading, nowMs)) nav.onCompass(heading);
    const WheelPower planned = nav.update(nowMs);
    motors_.set(sticks ? *sticks : planned);
  }
 private:
  Gps& gps_;
  Compass& compass_;
  Motors& motors_;
};

}  // namespace rover
