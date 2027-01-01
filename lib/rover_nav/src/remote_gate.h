// Decides what the hand controller is asking for: stop, drive by hand, drive itself, or move the arm.
#pragma once
#include "hardware.h"

namespace rover {

enum class RemoteMode : uint8_t { Stop, Manual, Auto, Arm };

// Same bytes that Robot-Car-Remote-Control sends over ESP-NOW.
struct RemotePacket {
  int8_t left, right;     // sticks, -127..127, positive = forward
  bool modeButton;        // flips on/off with each press
  bool armButton;         // flips on/off with each press
  int8_t servos[4];
};
static_assert(sizeof(RemotePacket) == 8, "must match the controller");

class RemoteGate {
 public:
  uint32_t timeoutMs = 1000;

  void onPacket(const RemotePacket& p, uint32_t nowMs) {
    last_ = p;
    lastMs_ = nowMs;
    linked_ = true;
    if (!p.modeButton) autoAllowed_ = true;
  }

  // The radio must be alive the whole time, also while the car drives itself.
  // After start-up or a lost radio, the mode must be seen OFF before the car can drive itself.
  RemoteMode mode(uint32_t nowMs) {
    if (linked_ && nowMs - lastMs_ > timeoutMs) linked_ = false;
    if (!linked_) {
      autoAllowed_ = false;
      return RemoteMode::Stop;
    }
    if (last_.armButton) {
      autoAllowed_ = false;        // leaving arm mode must not make the car drive off
      return RemoteMode::Arm;
    }
    if (last_.modeButton) return autoAllowed_ ? RemoteMode::Auto : RemoteMode::Stop;
    return RemoteMode::Manual;
  }

  const RemotePacket& packet() const { return last_; }
  WheelPower sticks() const {
    return {clamp(last_.left / 127.0, -1, 1), clamp(last_.right / 127.0, -1, 1)};
  }

 private:
  RemotePacket last_{};
  uint32_t lastMs_ = 0;
  bool linked_ = false, autoAllowed_ = false;
};

}  // namespace rover
