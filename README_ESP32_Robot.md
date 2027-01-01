# ESP32 Autonomous Robot Car

A self-built autonomous robot car with a 4-DOF robotic arm, controlled wirelessly via a custom ESP32 remote controller. The car can drive itself using three distance sensors to detect and avoid obstacles, or be driven manually via the remote. Built and programmed from scratch as a personal electronics and embedded systems project.

---

## What It Does

The robot car has two main operating modes, switchable in real time from the remote controller.

### Manual Drive Mode

Joystick inputs are transmitted wirelessly from a handheld controller to the car using the ESP-NOW protocol. The car receives left and right motor speed commands and drives accordingly, with smooth speed ramping to avoid jerky movement.

### Autonomous Navigation Mode

With waypoints in `include/route.h`, this mode drives a GPS route and avoids obstacles on the way. See [README.md](README.md). Without waypoints it works as described here.

The car navigates entirely on its own using three distance sensors — one at the front and one on each side. It continuously reads all three sensors from a dedicated background thread and uses the results to make driving decisions in real time.

The autonomous mode runs a three-state machine:

- **Moving Forward** — the car drives forward at a fixed speed. If either side TOF sensor detects an object within 200 mm, the car turns away from it in place. If the front ultrasonic sensor detects an obstacle within 30 cm, the car stops and moves to the Reversing state.

- **Reversing** — the car backs up for 900 ms to create clearance from the obstacle.

- **Turning** — the car compares the left and right TOF sensor readings and spins in place for 300 ms toward whichever side has more free space. It then returns to Moving Forward.

### Arm Control Mode

A button on the remote switches from driving the wheels to controlling a four-joint robotic arm mounted on the car. The base, shoulder, elbow, and gripper joints are each mapped to a joystick axis.

---

## Distance Sensors

Three sensors work together to give the car awareness of its surroundings.

### HC-SR04 Ultrasonic Sensor (Front)

The HC-SR04 is mounted at the front of the car and handles forward obstacle detection. It works by sending a short 10 microsecond pulse on the TRIG pin, which causes the sensor to emit an ultrasonic burst. The time taken for the echo to return is measured on the ECHO pin, and the firmware converts that time to a distance in centimetres. If the measured distance falls to 30 cm or less, the car treats this as an imminent collision and triggers the reverse and turn sequence.

| Pin | ESP32 GPIO |
| --- | --- |
| TRIG | GPIO 4 |
| ECHO | GPIO 5 |

### VL53L0X Time-of-Flight Sensors (Left and Right)

Two VL53L0X sensors are mounted on the left and right sides of the car. Unlike the ultrasonic sensor, these use infrared laser pulses and measure the time taken for light to return — a technique called time-of-flight. This gives faster and more precise readings than ultrasound, making them well suited to detecting close side obstacles while the car is moving. Each sensor is read independently. If either side reading falls to 200 mm or less, the car turns away from that side to avoid clipping an obstacle. The right and left readings are also compared during the Turning state to decide which direction to spin.

Both VL53L0X sensors share the same default I2C address (0x29), which would normally make it impossible to use two on the same I2C bus. This is solved using the TCA9548A multiplexer described below.

| Sensor | Multiplexer Channel | Calibration Offset |
| --- | --- | --- |
| Left TOF | Channel 0 | -40 mm |
| Right TOF | Channel 1 | -20 mm |

### TCA9548A I2C Multiplexer

The TCA9548A sits between the ESP32 and the two VL53L0X sensors on the I2C bus. It acts as a switchboard — the firmware writes to the multiplexer's channel register to activate only one sensor at a time before each read. This allows two devices with the same I2C address (0x29) to coexist on the same two-wire bus without conflict. The multiplexer itself sits at I2C address 0x70.

| Device | I2C Address |
| --- | --- |
| TCA9548A Multiplexer | 0x70 |
| VL53L0X (both sensors) | 0x29 (selected one at a time via multiplexer) |

---

## Hardware Used

| Component | Purpose |
| --- | --- |
| ESP32 | Main robot car controller |
| 2x DC motors per side via H-bridge | Differential wheel drive |
| 4x hobby servos | Robotic arm joints |
| HC-SR04 ultrasonic sensor | Front obstacle detection |
| 2x VL53L0X time-of-flight sensors | Left and right side obstacle detection |
| TCA9548A I2C multiplexer | Allows two same-address TOF sensors on one I2C bus |

---

## Key Technical Details

- Wireless protocol: ESP-NOW (peer-to-peer, no router required)
- Motor control: ESP32 LEDC PWM at 5 kHz, 8-bit resolution
- Speed smoothing: Exponential filter (factor 0.8) on incoming motor commands
- Sensor reading: Dedicated background task that reads the sensors continuously, so sensor I/O never blocks the control loop
- Safety: Motors stop automatically after 1000 ms with no wireless signal received, also in autonomous mode

### Autonomous Navigation Thresholds

| Setting in `obstacle_avoider.h` | Value | Description |
| --- | --- | --- |
| frontCm | 30 cm | Front distance that triggers stop and reverse |
| sideMm | 200 mm | Side distance that triggers steering correction |
| driveDuty | 100 PWM | Normal forward and reverse speed (out of 255) |
| turnDuty | 150 PWM | In-place turning speed |
| reverseMs | 900 ms | How long the car reverses before turning |

---

## Pin Summary

| Function | GPIO |
| --- | --- |
| Left motors (MA / MB) | GPIO 25 / 26 |
| Right motors (MA / MB) | GPIO 32 / 33 |
| Arm — Base servo | GPIO 16 |
| Arm — Shoulder servo | GPIO 17 |
| Arm — Elbow servo | GPIO 18 |
| Arm — Gripper servo | GPIO 19 |
| Ultrasonic TRIG / ECHO | GPIO 4 / 5 |
| I2C SDA / SCL (distance sensors) | GPIO 21 / 22 |
| GPS: NEO-6M TX / RX | GPIO 27 / 23 |
| Compass: BNO055 SDA / SCL | GPIO 13 / 14 |

---

## Libraries Used

| Library | Purpose |
| --- | --- |
| Arduino ESP32 core | GPIO, LEDC PWM, WiFi |
| esp_now.h | Wireless communication |
| Wire.h | I2C for distance sensors and multiplexer |
| ESP32Servo | Servo motor control |
| VL53L0X (Pololu) | Time-of-flight sensor driver |
| rover_nav (in `lib/`) | GPS route, obstacle avoidance and driving decisions |

---

*Personal hobbyist project — designed, wired, and programmed independently.*
