#include <Arduino.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <VL53L0X.h>
#include "bno055_compass.h"
#include "car_control.h"
#include "config.h"
#include "neo6m_gps.h"
#include "route.h"

// Define ultrasonic sensor pins
const int ULTRASONIC_TRIG_PIN = 4;
const int ULTRASONIC_ECHO_PIN = 5;

// I2C address of the TCA9548A multiplexer
#define TCAADDR 0x70

// Function to select multiplexer channel
void tcaselect(uint8_t channel) {
    if (channel > 7) return;
    Wire.beginTransmission(TCAADDR);
    Wire.write(1 << channel);
    Wire.endTransmission();
}

// Define multiplexer channels for each TOF sensor
const uint8_t TOF_LEFT_CHANNEL = 0;
const uint8_t TOF_RIGHT_CHANNEL = 1;

// Create VL53L0X sensor objects
VL53L0X sensorLeft;
VL53L0X sensorRight;

// Define offsets for TOF sensors
const int TOF_LEFT_OFFSET = -40;
const int TOF_RIGHT_OFFSET = -20;

// Pin and PWM definitions class
class PinDefinitions {
public:
    static const int LEFT_MA = 25;
    static const int LEFT_MB = 26;
    static const int RIGHT_MA = 32;
    static const int RIGHT_MB = 33;

    static const int PWM_FREQUENCY = 5000;
    static const int PWM_RESOLUTION = 8;

    static const int SERVO_BASE_PIN = 16;
    static const int SERVO_SHOULDER_PIN = 17;
    static const int SERVO_ELBOW_PIN = 18;
    static const int SERVO_GRIPPER_PIN = 19;
};

// Servo objects
Servo baseServo;
Servo shoulderServo;
Servo elbowServo;
Servo gripperServo;

// One side of the car. NEGATIVE speed = forward, as the motors are wired.
class Motor {
private:
    int pinMA;
    int pinMB;
    int currentSpeed;
    const float SMOOTHING_FACTOR = 0.8;
    bool isAttached;

    void write(int dutyA, int dutyB) {
        // The pin that goes low is written first, so both are never on together
        if (dutyA == 0) {
            ledcWrite(pinMA, 0);
            ledcWrite(pinMB, dutyB);
        } else {
            ledcWrite(pinMB, 0);
            ledcWrite(pinMA, dutyA);
        }
    }

public:
    Motor(int ma, int mb) : pinMA(ma), pinMB(mb), currentSpeed(0), isAttached(false) {}

    void holdOff() {
        for (int pin : {pinMA, pinMB}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
    }

    void attach() {
#if MOTORS_ENABLED
        if (!isAttached) {
            bool okA = ledcAttach(pinMA, PinDefinitions::PWM_FREQUENCY, PinDefinitions::PWM_RESOLUTION);
            bool okB = ledcAttach(pinMB, PinDefinitions::PWM_FREQUENCY, PinDefinitions::PWM_RESOLUTION);
            if (!okA || !okB) {
                Serial.printf("PWM failed on motor pins %d, %d\n", pinMA, pinMB);
                ledcDetach(pinMA);
                ledcDetach(pinMB);
                holdOff();
                return;
            }
            isAttached = true;
            stop();
        }
#endif
    }

    void detach() {
        if (isAttached) {
            stop();
            ledcDetach(pinMA);
            ledcDetach(pinMB);
            isAttached = false;
            holdOff();
        }
    }

    void setSpeed(int targetSpeed) {
        if (!isAttached) return;
        currentSpeed = currentSpeed + (SMOOTHING_FACTOR * (targetSpeed - currentSpeed));
        if (currentSpeed > 0) write(currentSpeed, 0);
        else write(0, -currentSpeed);
    }

    void stop() {
        if (!isAttached) return;
        currentSpeed = 0;
        write(0, 0);
    }
};

Motor leftMotors(PinDefinitions::LEFT_MA, PinDefinitions::LEFT_MB);
Motor rightMotors(PinDefinitions::RIGHT_MA, PinDefinitions::RIGHT_MB);

Neo6mGps gps;
Bno055Compass compass;
rover::CarControl car;   // decides what the wheels do, see lib/rover_nav/src/car_control.h

// ---------- Distance sensors. Read in a background task, so a slow sensor never holds up the motors. ----------

struct SensorReading {
    int value = 0;
    uint32_t timeMs = 0;
    bool seen = false;
};
portMUX_TYPE sensorLock = portMUX_INITIALIZER_UNLOCKED;
SensorReading frontReading, leftReading, rightReading;
bool tofLeftReady = false;
bool tofRightReady = false;

void storeReading(SensorReading& target, int value) {
    portENTER_CRITICAL(&sensorLock);
    target.value = value;
    target.timeMs = millis();
    target.seen = true;
    portEXIT_CRITICAL(&sensorLock);
}

rover::Distances getDistances() {
    rover::Distances d;
    portENTER_CRITICAL(&sensorLock);
    const uint32_t now = millis();
    d.fresh = true;
    for (const SensorReading* r : {&frontReading, &leftReading, &rightReading}) {
        if (!r->seen || now - r->timeMs > SENSOR_TIMEOUT_MS) d.fresh = false;
    }
    d.frontCm = frontReading.value;
    d.leftMm = leftReading.value;
    d.rightMm = rightReading.value;
    portEXIT_CRITICAL(&sensorLock);
    return d;
}

// Distance in cm. 400 = nothing in range. -1 = the sensor does not answer.
int readUltrasonicSensor() {
    if (digitalRead(ULTRASONIC_ECHO_PIN) == HIGH) return -1;   // still busy with the last pulse
    digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

    uint32_t start = micros();
    while (digitalRead(ULTRASONIC_ECHO_PIN) == LOW) {
        if (micros() - start > 5000) return -1;
    }
    start = micros();
    while (digitalRead(ULTRASONIC_ECHO_PIN) == HIGH) {
        if (micros() - start > 23000) return 400;
    }
    return (micros() - start) / 58;
}

void readTOFSensor(VL53L0X& sensor, uint8_t channel, int offset, SensorReading& target) {
    tcaselect(channel);
    int distance = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred() || distance == 65535) return;   // no answer, so the old reading gets too old
    storeReading(target, max(0, distance + offset));
}

void sensorTask(void*) {
    while (true) {
        int front = readUltrasonicSensor();
        if (front >= 0) storeReading(frontReading, front);
        if (tofLeftReady) readTOFSensor(sensorLeft, TOF_LEFT_CHANNEL, TOF_LEFT_OFFSET, leftReading);
        if (tofRightReady) readTOFSensor(sensorRight, TOF_RIGHT_CHANNEL, TOF_RIGHT_OFFSET, rightReading);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

bool startTOFSensor(VL53L0X& sensor, uint8_t channel, const char* name) {
    tcaselect(channel);
    sensor.setTimeout(100);
    bool ok = sensor.init();
    if (ok) sensor.startContinuous();
    Serial.printf("%s TOF sensor: %s\n", name, ok ? "ready" : "NOT FOUND, the car will not drive itself");
    return ok;
}

// ---------- Remote. The radio callback runs in another task, so it only leaves a copy here. ----------

portMUX_TYPE radioLock = portMUX_INITIALIZER_UNLOCKED;
rover::RemotePacket radioMail;
bool newRadioMail = false;

void onDataReceived(const esp_now_recv_info_t*, const uint8_t* data, int length) {
    if (length != sizeof(rover::RemotePacket)) return;
    portENTER_CRITICAL(&radioLock);
    memcpy(&radioMail, data, sizeof radioMail);
    newRadioMail = true;
    portEXIT_CRITICAL(&radioLock);
}

bool readRadio(uint32_t now) {
    rover::RemotePacket packet;
    portENTER_CRITICAL(&radioLock);
    const bool got = newRadioMail;
    packet = radioMail;
    newRadioMail = false;
    portEXIT_CRITICAL(&radioLock);
    if (got) car.remote.onPacket(packet, now);
    return got;
}

// ---------- Arm ----------

bool isArmMode = false;

// The arm and the motors share the ESP32's PWM, so one is released before the other starts.
void handleArmMode(bool armMode) {
    if (isArmMode == armMode) return;
    isArmMode = armMode;
    if (isArmMode) {
        leftMotors.detach();
        rightMotors.detach();
        baseServo.attach(PinDefinitions::SERVO_BASE_PIN);
        shoulderServo.attach(PinDefinitions::SERVO_SHOULDER_PIN);
        elbowServo.attach(PinDefinitions::SERVO_ELBOW_PIN);
        gripperServo.attach(PinDefinitions::SERVO_GRIPPER_PIN);
    } else {
        baseServo.detach();
        shoulderServo.detach();
        elbowServo.detach();
        gripperServo.detach();
        leftMotors.attach();
        rightMotors.attach();
    }
    Serial.println(isArmMode ? "Mode: ARM CONTROL" : "Mode: DRIVE CONTROL");
}

void moveArm() {
    const int8_t* servos = car.remote.packet().servos;   // base, shoulder, elbow, gripper
    baseServo.write(map(servos[0], -128, 127, 0, 180));
    shoulderServo.write(map(servos[1], -128, 127, 0, 180));
    elbowServo.write(map(servos[2], -128, 127, 0, 180));
    gripperServo.write(map(servos[3], -128, 127, 0, 180));
}

// ---------- Serial monitor ----------

void printMACAddress() {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    Serial.printf("MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void printStatus(const rover::Distances& d, rover::Duty wheels) {
    static const char* modes[] = {"stop (no remote, or press the mode button)", "manual", "self-driving", "arm"};
    static const char* states[] = {"idle", "driving", "turning", "NO GPS", "NO COMPASS", "arrived"};
    Serial.printf("Mode: %s  wheels: %d %d%s%s\n", modes[(int)car.mode()], wheels.left, wheels.right,
        MOTORS_ENABLED ? "" : " (motors OFF in config.h)",
        car.sensorSilent ? "  STOPPED: a distance sensor is silent" : "");
    Serial.printf("  Distance: front %d cm, left %d mm, right %d mm%s\n", d.frontCm, d.leftMm, d.rightMm,
        d.fresh ? "" : "  (NOT ALL SENSORS ANSWER)");
    Serial.printf("  Route: %s, waypoint %d of %d, %.1f m left\n", states[(int)car.nav.state()],
        car.nav.waypointCount() ? car.nav.targetIndex() + 1 : 0, car.nav.waypointCount(), car.nav.distanceToTargetM());
    Serial.printf("  GPS: %.1f messages/s, %.6f, %.6f  compass: %s, calibration %d/3 (magnet %d/3), heading %.0f\n",
        gps.perSecond, car.nav.estimate().lat, car.nav.estimate().lon,
        compass.chip.found() ? "found" : "NOT FOUND", compass.chip.systemLevel(),
        compass.chip.magnetLevel(), compass.lastHeading);
}

void setup() {
    // First, so the motors are off while the rest starts
    leftMotors.holdOff();
    rightMotors.holdOff();
    leftMotors.attach();
    rightMotors.attach();

    Serial.begin(115200);
    Wire.begin();
    gps.begin();
    compass.begin();

    pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
    pinMode(ULTRASONIC_ECHO_PIN, INPUT);

    car.minDuty = MOTOR_MIN_DUTY;
    car.nav.config.trackWidthM = TRACK_WIDTH_M;
    car.nav.config.maxSpeedMps = MAX_SPEED_MPS;
    car.nav.config.cruiseSpeedMps = CRUISE_SPEED_MPS;
    for (int i = 0; i < ROUTE_LENGTH; i++) {
        if (!car.nav.addWaypoint(ROUTE[i])) Serial.printf("Waypoint %d does not fit and is skipped\n", i + 1);
    }

    tofLeftReady = startTOFSensor(sensorLeft, TOF_LEFT_CHANNEL, "Left");
    tofRightReady = startTOFSensor(sensorRight, TOF_RIGHT_CHANNEL, "Right");
    xTaskCreatePinnedToCore(sensorTask, "distance", 4096, nullptr, 1, nullptr, 0);

    WiFi.mode(WIFI_STA);
    printMACAddress();
    if (esp_now_init() != ESP_OK || esp_now_register_recv_cb(onDataReceived) != ESP_OK) {
        Serial.println("Radio failed. The car will not move.");   // no packets means stop
    }
    Serial.printf("Motors %s. Mode button: %s\n", MOTORS_ENABLED ? "ENABLED" : "OFF in config.h",
        car.nav.waypointCount() ? "drives the GPS route" : "drives around and avoids obstacles (no route set)");
}

void loop() {
    static uint32_t next = millis(), lastPrint = 0;
    const uint32_t now = millis();
    if ((int32_t)(now - next) < 0) {
        delay(1);
        return;
    }
    next = now + LOOP_MS;

    const bool newPacket = readRadio(now);
    rover::GpsFix fix;
    rover::CompassReading heading;
    if (gps.read(fix, now)) car.nav.onGps(fix);
    if (compass.read(heading, now)) car.nav.onCompass(heading);

    const rover::Distances distances = getDistances();
    const rover::Duty wheels = car.update(distances, now);

    // With the remote lost the arm stays as it is. The wheels are stopped below.
    if (car.mode() == rover::RemoteMode::Arm) {
        handleArmMode(true);
        if (newPacket) moveArm();
    } else if (car.mode() != rover::RemoteMode::Stop) {
        handleArmMode(false);
    }

    if (wheels.left == 0 && wheels.right == 0) {
        leftMotors.stop();
        rightMotors.stop();
        // Saving pauses the compass and the loop for a moment, so only outside self-driving
        if (car.mode() != rover::RemoteMode::Auto) compass.saveIfReady(now);
    } else {
        leftMotors.setSpeed(-wheels.left);      // negative = forward
        rightMotors.setSpeed(-wheels.right);
    }

    if (now - lastPrint >= 1000) {
        lastPrint = now;
        printStatus(distances, wheels);
    }
}
