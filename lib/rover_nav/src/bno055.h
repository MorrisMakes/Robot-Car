// Bosch BNO055 compass. No Arduino code, so it is tested on the PC with a pretend chip.
// Never waits: call poll() often and it takes one short step at a time.
#pragma once
#include <string.h>
#include "hardware.h"

namespace rover {

class Bno055 {
 public:
  class Bus {
   public:
    virtual bool read(uint8_t address, uint8_t reg, uint8_t* data, int count) = 0;
    virtual bool write(uint8_t address, uint8_t reg, const uint8_t* data, int count) = 0;
  };
  static constexpr int kProfileSize = 22;

  explicit Bno055(Bus& bus) : bus_(bus) {}

  // Optional: calibration saved earlier.
  void useProfile(const uint8_t* p) { memcpy(profile_, p, kProfileSize); haveProfile_ = true; }

  // True when there is a new heading that can be trusted. Degrees from MAGNETIC north, clockwise.
  bool poll(double& headingDeg, uint32_t nowMs) {
    if ((int32_t)(nowMs - next_) < 0) return false;
    switch (step_) {
      case Step::Find: {
        next_ = nowMs + 1000;
        uint8_t id = 0;
        address_ = address_ == 0x28 ? 0x29 : 0x28;
        if (!bus_.read(address_, 0x00, &id, 1) || id != 0xA0) return false;
        put(0x3F, 0x20);                      // restart the chip
        next_ = nowMs + 700;                  // data sheet: 650 ms
        step_ = Step::Setup;
        return false;
      }
      case Step::Setup: {
        uint8_t id = 0;
        bool ok = bus_.read(address_, 0x00, &id, 1) && id == 0xA0;
        ok = ok && put(0x07, 0) && put(0x3E, 0) && put(0x3B, 0);   // page 0, normal power, degrees
        if (ok && haveProfile_) ok = bus_.write(address_, 0x55, profile_, kProfileSize);
        ok = ok && put(0x3D, kNdof);
        step_ = ok ? Step::Run : Step::Find;
        next_ = nowMs + (ok ? 50 : 1000);
        errors_ = 0;
        return false;
      }
      case Step::Run: break;
    }
    next_ = nowMs + 40;
    uint8_t mode = 0, cal = 0, h[2];
    if (!bus_.read(address_, 0x3D, &mode, 1) || !bus_.read(address_, 0x35, &cal, 1) ||
        !bus_.read(address_, 0x1A, h, 2)) {
      if (++errors_ >= 10) restart(nowMs);
      return false;
    }
    errors_ = 0;
    if ((mode & 0x0F) != kNdof) { restart(nowMs); return false; }   // the chip lost power and forgot its settings
    calibration_ = cal;
    const int raw = h[0] | h[1] << 8;
    if (!calibrated() || raw > 5760) return false;
    headingDeg = raw / 16.0;
    return true;
  }

  bool found() const { return step_ == Step::Run; }
  int systemLevel() const { return calibration_ >> 6; }         // 0..3
  int magnetLevel() const { return calibration_ & 3; }          // 0..3
  // Level 0 means the chip has not found north, so its heading means nothing.
  bool calibrated() const { return found() && systemLevel() >= 1 && magnetLevel() >= 1; }
  bool worthSaving() const { return found() && systemLevel() == 3 && magnetLevel() == 3; }

  // Copies the calibration out. The chip pauses, so only do this while the car stands still.
  bool readProfile(uint8_t* out, uint32_t nowMs, void (*waitMs)(uint32_t)) {
    if (!put(0x3D, 0)) return false;
    waitMs(25);                                // data sheet: 19 ms
    const bool ok = bus_.read(address_, 0x55, out, kProfileSize);
    if (!put(0x3D, kNdof)) restart(nowMs);
    next_ = nowMs + 75;
    return ok;
  }

 private:
  static constexpr uint8_t kNdof = 0x0C;       // all three sensors, heading from north
  enum class Step : uint8_t { Find, Setup, Run };
  bool put(uint8_t reg, uint8_t value) { return bus_.write(address_, reg, &value, 1); }
  void restart(uint32_t nowMs) {
    step_ = Step::Find; calibration_ = 0; next_ = nowMs + 100;
    address_ = address_ == 0x28 ? 0x29 : 0x28;  // Find swaps it back, so the same address is tried first
  }
  Bus& bus_;
  Step step_ = Step::Find;
  uint8_t address_ = 0x29, calibration_ = 0, profile_[kProfileSize];
  bool haveProfile_ = false;
  int errors_ = 0;
  uint32_t next_ = 0;
};

}  // namespace rover
