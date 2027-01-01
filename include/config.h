// Everything you may need to change for the car.
#pragma once
#include <stdint.h>

// SAFETY: 0 = the wheels never turn, not even by hand control. The arm still works.
// Set it to 1 after the checks in README.md, with the wheels off the ground the first time.
#define MOTORS_ENABLED 0

// New wires. Everything else on the car keeps its pins.
constexpr uint8_t PIN_GPS_RX = 27;           // to TX on the NEO-6M
constexpr uint8_t PIN_GPS_TX = 23;           // to RX on the NEO-6M. Needed for 5 positions a second
constexpr uint8_t PIN_COMPASS_SDA = 13;      // BNO055, on its own I2C wires
constexpr uint8_t PIN_COMPASS_SCL = 14;

// Magnetic north is east of true north in Denmark (World Magnetic Model 2025, for January 2027):
// Esbjerg 4.0, Aarhus 4.6, Odense 4.6, Copenhagen 5.3, Bornholm 5.9
constexpr double COMPASS_DECLINATION_DEG = 4.6;
constexpr double COMPASS_MOUNT_DEG = 0;      // point the car true north, then set this so the heading reads 0

constexpr double TRACK_WIDTH_M = 0.13;       // left tyre middle to right tyre middle, measured
constexpr double MAX_SPEED_MPS = 1.0;        // GUESS: metres driven in 1 second at full power
constexpr double CRUISE_SPEED_MPS = 0.3;     // GUESS: slow, so the distance sensors can react in time
constexpr int MOTOR_MIN_DUTY = 80;           // GUESS, 0..255: just enough for the wheels to turn

constexpr uint32_t LOOP_MS = 20;             // same step as the simulator
constexpr uint32_t SENSOR_TIMEOUT_MS = 500;  // a distance sensor silent this long stops self-driving
