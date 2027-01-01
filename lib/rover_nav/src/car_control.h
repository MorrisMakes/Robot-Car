// Every decision about the wheels is made here. No Arduino code, so it is tested on a PC.
#pragma once
#include "navigator.h"
#include "obstacle_avoider.h"
#include "remote_gate.h"

namespace rover {

class CarControl {
 public:
  Navigator nav;
  RemoteGate remote;
  ObstacleAvoider avoid;
  int minDuty = 0;            // the lowest duty that turns the wheels, used on the route
  bool sensorSilent = false;  // why the car is standing still, for the serial monitor

  RemoteMode mode() const { return mode_; }

  Duty update(const Distances& d, uint32_t nowMs) {
    const RemoteMode before = mode_;
    mode_ = remote.mode(nowMs);
    if (mode_ != before) {
      avoid.reset();
      if (mode_ == RemoteMode::Auto) nav.start(); else nav.stop();
    }
    const WheelPower planned = nav.update(nowMs);
    sensorSilent = false;
    if (mode_ == RemoteMode::Manual) {
      const WheelPower s = remote.sticks();
      return {stick(s.left), stick(s.right)};
    }
    if (mode_ != RemoteMode::Auto) return {};

    if (!d.fresh) {           // never drive itself without seeing
      sensorSilent = true;
      return hold();
    }
    const int go = avoid.config.driveDuty;
    if (nav.waypointCount() == 0) return avoid.update(d, nowMs, {go, go});   // the original autonomous mode

    // No GPS, no compass or arrived: stand still, also halfway round an obstacle.
    if (nav.state() != NavState::Driving && nav.state() != NavState::Turning) return hold();
    const Duty out = avoid.update(d, nowMs, {duty(planned.left), duty(planned.right)});
    if (avoid.step() != ObstacleAvoider::Step::Clear) {
      nav.wheelsDid({out.left / 255.0, out.right / 255.0});
      nav.replanFromHere();
    }
    return out;
  }

 private:
  Duty hold() {
    avoid.reset();
    nav.wheelsDid({});
    return {};
  }
  static int stick(double v) {
    const int d = (int)(v * 255);
    return d > -10 && d < 10 ? 0 : d;
  }
  int duty(double power) const {
    const double size = clamp(fabs(power), 0, 1);
    if (size < 0.01) return 0;
    const int d = minDuty + (int)(size * (255 - minDuty));
    return power < 0 ? -d : d;
  }
  RemoteMode mode_ = RemoteMode::Stop;
};

}  // namespace rover
