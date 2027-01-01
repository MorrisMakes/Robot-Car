// The driving decisions, tested on a PC. Run: pio test -e native
#include <stdio.h>
#include <unity.h>
#include "bno055.h"
#include "car_control.h"
#include "neo6m.h"
using namespace rover;

void setUp() {}
void tearDown() {}

// A pretend car in a pretend garden, with perfect GPS and compass.
struct Bench {
  CarControl car;
  LocalFrame map;
  uint32_t t = 1000;
  Vec2 at;
  double heading = 0;                       // radians, 0 = north
  Distances d{400, 2000, 2000, true};
  RemotePacket remote{0, 0, false, false, {}};
  bool radio = true, gps = true, compass = true, moves = false, hit = false;
  Vec2 rock; double rockRadius = 0;
  Duty out;

  Bench() { map.setOrigin({56, 10}); car.minDuty = 80; car.nav.config.cruiseSpeedMps = 0.3; }
  void waypoint(double east, double north) { car.nav.addWaypoint(map.toLatLon({east, north})); }

  // Metres to the rock along one sensor's line, 4 m if nothing is there.
  double look(double angle) const {
    if (rockRadius == 0) return 4;
    const Vec2 dir{sin(heading + angle), cos(heading + angle)}, to = rock - at;
    const double along = dot(to, dir), off2 = dot(to, to) - along * along, r2 = rockRadius * rockRadius;
    return along < 0 || off2 > r2 ? 4 : along - sqrt(r2 - off2);
  }
  // Below duty 60 the pretend wheels stand still.
  static double speed(int duty) { const int s = abs(duty); return s < 60 ? 0 : (duty < 0 ? -1 : 1) * (s - 60) / 195.0; }

  Duty run(int ms) {
    for (int i = 0; i < ms / 20; i++) {
      t += 20;
      if (radio && i % 2 == 0) car.remote.onPacket(remote, t);
      if (gps && i % 10 == 0) car.nav.onGps({map.toLatLon(at), t});
      if (compass) car.nav.onCompass({heading / kDeg, t});
      if (rockRadius > 0) {
        d.frontCm = look(0) * 100;
        d.leftMm = look(-45 * kDeg) * 1000;
        d.rightMm = look(45 * kDeg) * 1000;
      }
      out = car.update(d, t);
      if (moves) {
        const double l = speed(out.left), r = speed(out.right);
        heading += (l - r) / 0.13 * 0.02;
        at = at + Vec2{sin(heading), cos(heading)} * ((l + r) / 2 * 0.02);
        hit |= rockRadius > 0 && length(rock - at) < rockRadius + 0.10;
      }
    }
    return out;
  }
  Duty press() { remote.modeButton = !remote.modeButton; return run(100); }
};
static bool still(Duty d) { return d.left == 0 && d.right == 0; }
static bool forward(Duty d) { return d.left > 0 && d.right > 0; }

static void hand_control() {
  Bench b;
  b.remote.left = 127; b.remote.right = -127;
  Duty d = b.run(100);
  TEST_ASSERT_EQUAL(255, d.left); TEST_ASSERT_EQUAL(-255, d.right);
  b.remote.left = b.remote.right = 4;
  TEST_ASSERT_TRUE(still(b.run(100)));      // small stick noise
  b.remote.left = b.remote.right = 100;
  b.d.fresh = false;
  TEST_ASSERT_TRUE(forward(b.run(100)));    // hand control does not need the sensors
  b.radio = false;
  TEST_ASSERT_TRUE(still(b.run(1200)));
}

// Old bug 1: the car kept driving itself with the remote lost.
static void remote_lost_while_self_driving() {
  for (int route = 0; route < 2; route++) {
    Bench b;
    if (route) b.waypoint(0, 50);
    b.run(3000); b.press();
    TEST_ASSERT_TRUE(forward(b.run(500)));
    b.radio = false; TEST_ASSERT_TRUE(still(b.run(1200)));
    b.radio = true;  TEST_ASSERT_TRUE(still(b.run(3000)));   // does not drive off when it returns
    b.press(); b.press();
    TEST_ASSERT_TRUE(forward(b.run(500)));
  }
}

// Old bug 2: leaving autonomous mode took two presses.
static void one_press_in_one_press_out() {
  Bench b; b.run(100);
  b.press(); TEST_ASSERT_TRUE(b.car.mode() == RemoteMode::Auto);
  b.press(); TEST_ASSERT_TRUE(b.car.mode() == RemoteMode::Manual);
  TEST_ASSERT_TRUE(still(b.out));
}

static void mode_already_on_at_start() {
  Bench b; b.remote.modeButton = true;
  TEST_ASSERT_TRUE(still(b.run(3000)));
}

static void arm_mode_stops_the_wheels() {
  Bench b; b.waypoint(0, 50); b.run(3000); b.press();
  TEST_ASSERT_TRUE(forward(b.run(500)));
  b.remote.armButton = true;
  TEST_ASSERT_TRUE(still(b.run(100)) && b.car.mode() == RemoteMode::Arm);
  b.remote.armButton = false;
  TEST_ASSERT_TRUE(still(b.run(3000)));     // leaving the arm does not restart the route
}

static void no_route_drives_like_before() {
  Bench b; b.gps = b.compass = false; b.run(100); b.press();
  TEST_ASSERT_EQUAL(100, b.out.left); TEST_ASSERT_EQUAL(100, b.out.right);
  b.d.frontCm = 25; b.run(40); b.d.frontCm = 60; b.d.leftMm = 500; b.d.rightMm = 300;
  TEST_ASSERT_TRUE(b.run(800).left == -100 && b.out.right == -100);      // backs off
  b.run(200); TEST_ASSERT_TRUE(b.out.left == -150 && b.out.right == 150); // turns to the freer left
  TEST_ASSERT_TRUE(forward(b.run(400)));
  b.d.rightMm = 150; TEST_ASSERT_TRUE(b.run(40).left == -150);            // close on the right: turn left
  b.d.rightMm = 300; b.d.leftMm = 150; TEST_ASSERT_TRUE(b.run(40).left == 150);
}

static void silent_sensors_stop_the_route() {
  Bench b; b.waypoint(0, 50); b.run(3000); b.press();
  TEST_ASSERT_TRUE(forward(b.run(500)));
  b.compass = false; TEST_ASSERT_TRUE(still(b.run(1200)));
  TEST_ASSERT_TRUE(b.car.nav.state() == NavState::CompassLost);
  b.compass = true; TEST_ASSERT_TRUE(forward(b.run(500)));
  b.gps = false; TEST_ASSERT_TRUE(still(b.run(2200)));
  b.gps = true; TEST_ASSERT_TRUE(forward(b.run(3000)));
  b.d.fresh = false; TEST_ASSERT_TRUE(still(b.run(40)) && b.car.sensorSilent);
  b.d.fresh = true; TEST_ASSERT_TRUE(forward(b.run(500)));
  b.d.frontCm = 20; b.run(200);             // backing off when the compass goes silent
  TEST_ASSERT_TRUE(b.out.left < 0);
  b.compass = false; b.run(1100);
  TEST_ASSERT_TRUE(still(b.out));
}

static void drives_a_square() {
  Bench b; b.moves = true;
  b.waypoint(0, 10); b.waypoint(10, 10); b.waypoint(10, 0); b.waypoint(0, 0);
  b.run(3000); b.press(); b.run(300000);
  TEST_ASSERT_TRUE(b.car.nav.state() == NavState::Done);
  TEST_ASSERT_TRUE(length(b.at) < 2.6 && still(b.out));
}

static void gets_round_a_rock() {
  int arrived = 0, hits = 0;
  for (int i = 0; i < 21; i++) {            // rock from 50 cm left to 50 cm right of the line
    Bench b; b.moves = true; b.rock = {(i - 10) * 0.05, 5}; b.rockRadius = 0.3;
    b.waypoint(0, 12);
    b.run(3000); b.press(); b.run(180000);
    arrived += b.car.nav.state() == NavState::Done;
    hits += b.hit;
  }
  char text[60]; snprintf(text, sizeof text, "arrived %d of 21, touched the rock %d", arrived, hits);
  TEST_MESSAGE(text);
  TEST_ASSERT_EQUAL_MESSAGE(21, arrived, text);
  TEST_ASSERT_EQUAL_MESSAGE(0, hits, text);
}

// Sends one GPS message, with a correct checksum unless broken is set.
static bool say(RmcReader& r, const char* body, LatLon& p, bool broken = false) {
  int sum = broken; for (const char* c = body; *c; c++) sum ^= *c;
  char tail[8]; snprintf(tail, sizeof tail, "*%02X\r\n", sum & 255);
  bool got = r.feed('$', p);
  for (const char* c = body; *c; c++) got |= r.feed(*c, p);
  for (const char* c = tail; *c; c++) got |= r.feed(*c, p);
  return got;
}
static void gps_messages() {
  RmcReader r; LatLon p;
  TEST_ASSERT_TRUE(say(r, "GPRMC,101500.00,A,5607.2000,N,01012.6000,E,0.1,,311226,,,A", p));
  TEST_ASSERT_TRUE(fabs(p.lat - 56.12) < 1e-9 && fabs(p.lon - 10.21) < 1e-9);
  TEST_ASSERT_FALSE(say(r, "GPRMC,101500.00,A,5607.2000,N,01012.6000,E,0.1,,311226,,,A", p));       // frozen
  TEST_ASSERT_FALSE(say(r, "GPRMC,101500.20,A,5607.2000,N,01012.6000,E,0.1,,311226,,,A", p, true)); // damaged
  TEST_ASSERT_FALSE(say(r, "GPRMC,101500.40,V,,,,,,,311226,,,N", p));                               // no satellites
}

// Pretend BNO055 at the address the chip uses by default on most boards.
struct FakeChip : Bno055::Bus {
  uint8_t reg[128] = {}; bool plugged = true;
  FakeChip() { reg[0] = 0xA0; }
  bool read(uint8_t a, uint8_t r, uint8_t* d, int n) override { if (!plugged || a != 0x28) return false; memcpy(d, reg + r, n); return true; }
  bool write(uint8_t a, uint8_t r, const uint8_t* d, int n) override {
    if (!plugged || a != 0x28) return false;
    if (r == 0x3F) { memset(reg, 0, sizeof reg); reg[0] = 0xA0; } else memcpy(reg + r, d, n);
    return true;
  }
};
static void compass_chip() {
  FakeChip f; Bno055 c(f); uint32_t t = 0; double h = -1;
  auto headings = [&](int ms) { int n = 0; for (int i = 0; i < ms / 20; i++) n += c.poll(h, t += 20); return n; };
  TEST_ASSERT_EQUAL(0, headings(3000));     // not calibrated: refused
  TEST_ASSERT_TRUE(c.found());
  f.reg[0x35] = 0xFF; f.reg[0x1A] = (int)(90 * 16) & 255; f.reg[0x1B] = (int)(90 * 16) >> 8;
  TEST_ASSERT_TRUE(headings(1000) > 20); TEST_ASSERT_TRUE(h == 90);
  f.plugged = false; TEST_ASSERT_EQUAL(0, headings(1000));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(hand_control);
  RUN_TEST(remote_lost_while_self_driving);
  RUN_TEST(one_press_in_one_press_out);
  RUN_TEST(mode_already_on_at_start);
  RUN_TEST(arm_mode_stops_the_wheels);
  RUN_TEST(no_route_drives_like_before);
  RUN_TEST(silent_sensors_stop_the_route);
  RUN_TEST(drives_a_square);
  RUN_TEST(gets_round_a_rock);
  RUN_TEST(gps_messages);
  RUN_TEST(compass_chip);
  return UNITY_END();
}
