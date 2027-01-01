// The obstacle avoidance from the original autonomous mode: back off, turn to the free side, go on.
#pragma once
#include <stdint.h>

namespace rover {

struct Duty { int left = 0, right = 0; };      // -255..255, positive = forward

struct Distances {
  int frontCm = 0, leftMm = 0, rightMm = 0;
  bool fresh = false;                          // false = at least one sensor is silent
};

struct AvoidConfig {
  int frontCm = 30, sideMm = 200;              // closer than this is an obstacle
  int driveDuty = 100, turnDuty = 150;
  uint32_t reverseMs = 900, turnMs = 300;
  uint32_t passMs = 1000;                      // drive on this long before aiming at the waypoint again
};

class ObstacleAvoider {
 public:
  enum class Step : uint8_t { Clear, Reverse, Turn, Pass };
  AvoidConfig config;

  void reset() { step_ = Step::Clear; }
  Step step() const { return step_; }

  // wanted = what the car would do with nothing in the way.
  Duty update(const Distances& d, uint32_t nowMs, Duty wanted) {
    const int go = config.driveDuty, turn = config.turnDuty;
    if (step_ == Step::Reverse) {
      if (nowMs - since_ < config.reverseMs) return {-go, -go};
      turnLeft_ = d.leftMm > d.rightMm;        // chosen once, so the car does not wiggle
      enter(Step::Turn, nowMs);
    }
    if (step_ == Step::Turn) {
      if (nowMs - since_ < config.turnMs) return spin(turnLeft_, turn);
      enter(Step::Pass, nowMs);
    }
    if (d.frontCm <= config.frontCm) {
      enter(Step::Reverse, nowMs);
      return {};
    }
    if (d.rightMm <= config.sideMm || d.leftMm <= config.sideMm) {
      enter(Step::Pass, nowMs);
      return spin(d.rightMm <= config.sideMm, turn);
    }
    if (step_ == Step::Pass) {
      if (nowMs - since_ < config.passMs) return {go, go};
      step_ = Step::Clear;
    }
    return wanted;
  }

 private:
  static Duty spin(bool left, int duty) { return left ? Duty{-duty, duty} : Duty{duty, -duty}; }
  void enter(Step s, uint32_t nowMs) { step_ = s; since_ = nowMs; }
  Step step_ = Step::Clear;
  uint32_t since_ = 0;
  bool turnLeft_ = false;
};

}  // namespace rover
