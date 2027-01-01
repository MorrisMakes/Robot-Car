# Robot Car
 runs on an ESP32 microcontroller and controls a differential-drive robot with a  4-DOF robotic arm. The robot can operate in two top-level modes: Manual Control (driven  remotely via ESP-NOW wireless) and Autonomous Navigation (obstacle avoidance using  three distance sensors). A second button on the remote switches the robot between driving  the wheels and controlling the robotic arm.

## GPS waypoints

The mode button on the remote makes the car drive itself:

- **Waypoints in `include/route.h`:** it drives them in order and stops at the last one. The distance sensors still make it back off and turn away from obstacles, then it heads for the same waypoint again.
- **No waypoints:** it drives around and avoids obstacles, as before.

One press starts it, one press stops it. Every start begins at the first waypoint.

The car stands still when it loses the remote for 1 second, the GPS for 2 seconds, the compass for 1 second or a distance sensor for half a second while driving itself. After a lost remote or arm mode, switch the mode button off and on again to continue.

### Extra wiring

| Part | Pin on part | ESP32 pin |
| --- | --- | --- |
| NEO-6M GPS | TX | 27 |
| NEO-6M GPS | RX | 23 |
| BNO055 compass | SDA | 13 |
| BNO055 compass | SCL | 14 |

Both also need power and ground, with all grounds connected. Connect the compass straight to the ESP32, not to the multiplexer. Mount it away from the motors, battery and motor wires.

### Before the car can drive

The wheels are switched off in `include/config.h` (`MOTORS_ENABLED 0`), also for hand control. Use the serial monitor at 115200.

1. Check that all three distances change when you hold a hand in front of the sensors.
2. Turn the car in all directions until the compass shows calibration 3/3 (magnet 3/3), then leave it still. The calibration is saved.
3. Point the car true north and set `COMPASS_MOUNT_DEG` so the heading reads 0. Set `COMPASS_DECLINATION_DEG` for your town.
4. Wait outdoors until a GPS position shows.
5. Lift the wheels off the ground, set `MOTORS_ENABLED` to 1 and upload. Check that both sides turn forward with the sticks, then switch between arm and driving a few times.
6. Measure the top speed and set `MAX_SPEED_MPS`. Set `MOTOR_MIN_DUTY` to where the wheels just start to turn.
7. Put your waypoints in `include/route.h`. Start with one, in an open area, with the remote in your hand.

GPS is a few metres off, so a waypoint counts as reached within 2.5 metres.

### Build and test

- Build: `pio run`
- Test the driving decisions on a PC: `pio test -e native` (needs a C++ compiler on the PC)
