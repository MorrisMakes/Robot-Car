// Position and angle maths. No hardware, no Arduino.
#pragma once
#include <math.h>

namespace rover {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kEarthRadiusM = 6371000.0;

struct LatLon { double lat = 0, lon = 0; };          // degrees
struct Vec2 { double east = 0, north = 0; };         // metres

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.east + b.east, a.north + b.north}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.east - b.east, a.north - b.north}; }
inline Vec2 operator*(Vec2 a, double k) { return {a.east * k, a.north * k}; }
inline double dot(Vec2 a, Vec2 b) { return a.east * b.east + a.north * b.north; }
inline double length(Vec2 a) { return sqrt(dot(a, a)); }

inline double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

// Any angle (radians) to the range -180..180 degrees, still in radians.
inline double wrapAngle(double a) {
  a = fmod(a + kPi, 2 * kPi);
  return a < 0 ? a + kPi : a - kPi;
}

// Compass bearing of a vector: 0 = north, clockwise, radians.
inline double bearingOf(Vec2 v) { return atan2(v.east, v.north); }

// Flat map around one origin. Good for the few hundred metres a small rover covers.
class LocalFrame {
 public:
  void setOrigin(LatLon o) { origin_ = o; cosLat_ = cos(o.lat * kDeg); }
  Vec2 toLocal(LatLon p) const {
    return {(p.lon - origin_.lon) * kDeg * kEarthRadiusM * cosLat_,
            (p.lat - origin_.lat) * kDeg * kEarthRadiusM};
  }
  LatLon toLatLon(Vec2 v) const {
    return {origin_.lat + v.north / kEarthRadiusM / kDeg,
            origin_.lon + v.east / (kEarthRadiusM * cosLat_) / kDeg};
  }
 private:
  LatLon origin_;
  double cosLat_ = 1;
};

}  // namespace rover
