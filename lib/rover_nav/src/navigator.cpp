#include "navigator.h"

namespace rover {

bool Navigator::addWaypoint(LatLon p) {
  if (count_ >= kMaxWaypoints) return false;
  waypoints_[count_++] = p;
  return true;
}

bool Navigator::removeLastWaypoint() {
  if (count_ == 0 || (active_ && count_ - 1 <= target_)) return false;
  count_--;
  return true;
}

void Navigator::clearRoute() {
  stop();
  count_ = 0;
  target_ = 0;
}

void Navigator::start() {
  if (count_ == 0) return;
  target_ = 0;
  active_ = true;
  legSet_ = false;
  pivoting_ = false;
}

void Navigator::stop() {
  active_ = false;
  lastForward_ = 0;
  state_ = NavState::Idle;
}

void Navigator::onGps(const GpsFix& fix) {
  if (!haveFix_) frame_.setOrigin(fix.position);
  const Vec2 p = frame_.toLocal(fix.position);
  const bool afterGap = !haveFix_ || fix.timeMs - lastFixMs_ > config.gpsTimeoutMs;
  const bool jump = !afterGap && length(p - pos_) > config.maxGpsJumpM;
  if (jump && ++jumps_ < 5) return;   // one wild reading. Not used, and does not count as fresh.
  if (afterGap || jump) {
    pos_ = p;                         // start again from here
    goodSinceMs_ = fix.timeMs;
  } else {
    pos_ = pos_ + (p - pos_) * config.gpsBlend;
  }
  jumps_ = 0;
  haveFix_ = true;
  lastFixMs_ = fix.timeMs;
}

void Navigator::onCompass(const CompassReading& r) {
  heading_ = wrapAngle(r.headingDeg * kDeg);
  haveCompass_ = true;
  lastCompassMs_ = r.timeMs;
}

WheelPower Navigator::halt(NavState why) {
  state_ = why;
  lastForward_ = 0;
  pivoting_ = false;
  return {};
}

WheelPower Navigator::update(uint32_t nowMs) {
  const double dt = clamp((nowMs - lastUpdateMs_) / 1000.0, 0, 0.1);
  lastUpdateMs_ = nowMs;

  // Between GPS readings, carry the position forward with what the wheels were told to do.
  pos_ = pos_ + Vec2{sin(heading_), cos(heading_)} * (lastForward_ * dt);

  if (!active_) return halt(state_ == NavState::Done ? NavState::Done : NavState::Idle);

  // Safety first: no fresh position or heading means no driving.
  const bool gpsFresh = haveFix_ && nowMs - lastFixMs_ <= config.gpsTimeoutMs;
  if (!gpsFresh || nowMs - goodSinceMs_ < config.recoverMs) return halt(NavState::GpsLost);
  if (!haveCompass_ || nowMs - lastCompassMs_ > config.compassTimeoutMs) return halt(NavState::CompassLost);

  if (!legSet_) {                     // first leg starts where the rover stands
    legStart_ = pos_;
    legSet_ = true;
  }

  Vec2 goal = frame_.toLocal(waypoints_[target_]);
  distance_ = length(goal - pos_);
  while (distance_ < config.arriveRadiusM) {
    if (target_ + 1 >= count_) {
      active_ = false;
      return halt(NavState::Done);
    }
    legStart_ = goal;
    goal = frame_.toLocal(waypoints_[++target_]);
    distance_ = length(goal - pos_);
  }

  // Aim at a point a little ahead on the planned line, never past the waypoint.
  const Vec2 leg = goal - legStart_;
  const double legLength = length(leg);
  Vec2 aim = goal;
  if (legLength > 0.01) {
    const Vec2 along = leg * (1 / legLength);
    const double done = clamp(dot(pos_ - legStart_, along), 0, legLength);
    aim = legStart_ + along * clamp(done + config.lookaheadM, 0, legLength);
  }
  return steer(wrapAngle(bearingOf(aim - pos_) - heading_));
}

WheelPower Navigator::steer(double error) {
  const double size = fabs(error);
  if (size > config.pivotStartDeg * kDeg) pivoting_ = true;
  if (size < config.pivotEndDeg * kDeg) pivoting_ = false;

  const double turn = clamp(error * config.turnGain, -config.maxTurnRate, config.maxTurnRate);
  double forward = pivoting_ ? 0 : config.cruiseSpeedMps * cos(error);

  // Turning right means the left wheels go faster.
  const double side = turn * config.trackWidthM / 2;
  double left = (forward + side) / config.maxSpeedMps;
  double right = (forward - side) / config.maxSpeedMps;
  const double most = fmax(fabs(left), fabs(right));
  if (most > 1) {
    left /= most;
    right /= most;
    forward /= most;
  }
  lastForward_ = forward;
  state_ = pivoting_ ? NavState::Turning : NavState::Driving;
  return {left, right};
}

}  // namespace rover
