#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <thread>
#include <mutex>
#include <VL53L0X.h>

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

    static const int MOTOR_CHANNEL_L_A = 0;
    static const int MOTOR_CHANNEL_L_B = 1;
    static const int MOTOR_CHANNEL_R_A = 2;
    static const int MOTOR_CHANNEL_R_B = 3;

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

struct ServoData {
    int8_t base;
    int8_t shoulder;
    int8_t elbow;
    int8_t gripper;
};

struct MotorData {
    int8_t leftMotors;
    int8_t rightMotors;
    bool modeButton;
    bool secondButton;
    ServoData servos;
};

class Motor {
private:
    int pinMA;
    int pinMB;
    int channelA;
    int channelB;
    int currentSpeed;
    const float SMOOTHING_FACTOR = 0.8;
    bool isAttached;

public:
    Motor(int ma, int mb, int chA, int chB)
      : pinMA(ma), pinMB(mb), channelA(chA), channelB(chB), currentSpeed(0), isAttached(false) {
        attach();
    }

    void attach() {
        if (!isAttached) {
            ledcSetup(channelA, PinDefinitions::PWM_FREQUENCY, PinDefinitions::PWM_RESOLUTION);
            ledcSetup(channelB, PinDefinitions::PWM_FREQUENCY, PinDefinitions::PWM_RESOLUTION);

            ledcAttachPin(pinMA, channelA);
            ledcAttachPin(pinMB, channelB);

            isAttached = true;
            Serial.printf("Motor pins %d, %d attached to channels %d, %d\n",
                pinMA, pinMB, channelA, channelB);
        }
    }

    void detach() {
        if (isAttached) {
            ledcDetachPin(pinMA);
            ledcDetachPin(pinMB);
            isAttached = false;
            currentSpeed = 0;
            Serial.printf("Motor pins %d, %d detached\n", pinMA, pinMB);
        }
    }

    void setSpeed(int targetSpeed) {
        if (!isAttached) {
            Serial.println("Warning: Attempting to set speed on detached motor");
            return;
        }

        currentSpeed = currentSpeed + (SMOOTHING_FACTOR * (targetSpeed - currentSpeed));

        if (currentSpeed > 0) {
            ledcWrite(channelA, currentSpeed);
            ledcWrite(channelB, 0);
        }
        else if (currentSpeed < 0) {
            ledcWrite(channelA, 0);
            ledcWrite(channelB, abs(currentSpeed));
        }
        else {
            ledcWrite(channelA, 0);
            ledcWrite(channelB, 0);
        }
    }

    void stop() {
        if (isAttached) {
            currentSpeed = 0;
            ledcWrite(channelA, 0);
            ledcWrite(channelB, 0);
        }
    }
};

class RobotDrive {
private:
    Motor leftMotors;
    Motor rightMotors;
    bool isAutonomousMode;
    bool isArmMode;
    bool previousButtonState;
    unsigned long lastCommandTime;
    unsigned long actionStartTime;
    bool isTurning;
    bool isStopped;
    bool isReversing;

    static const unsigned long COMMAND_TIMEOUT = 1000;
    static const uint16_t OBSTACLE_THRESHOLD_CENTER = 30;
    static const uint16_t OBSTACLE_THRESHOLD_TOF = 200;
    static const int AUTONOMOUS_SPEED = 100;
    static const int TURNING_SPEED = 150;
    static const unsigned long REVERSE_DURATION = 900;
    static const unsigned long TURN_DURATION = 300;

    std::mutex sensorMutex;
    uint16_t lastDistanceCenter;
    uint16_t lastDistanceLeft;
    uint16_t lastDistanceRight;

public:
    RobotDrive()
      : leftMotors(PinDefinitions::LEFT_MA, PinDefinitions::LEFT_MB,
            PinDefinitions::MOTOR_CHANNEL_L_A, PinDefinitions::MOTOR_CHANNEL_L_B),
        rightMotors(PinDefinitions::RIGHT_MA, PinDefinitions::RIGHT_MB,
            PinDefinitions::MOTOR_CHANNEL_R_A, PinDefinitions::MOTOR_CHANNEL_R_B),
        isAutonomousMode(false),
        isArmMode(false),
        previousButtonState(false),
        lastCommandTime(0),
        actionStartTime(0),
        isTurning(false),
        isStopped(false),
        isReversing(false),
        lastDistanceCenter(0),
        lastDistanceLeft(0),
        lastDistanceRight(0) {}

    void setMotorSpeeds(int leftSpeed, int rightSpeed) {
        if (abs(leftSpeed) < 10) leftSpeed = 0;
        if (abs(rightSpeed) < 10) rightSpeed = 0;

        lastCommandTime = millis();

        if (!isArmMode) {
            leftMotors.setSpeed(leftSpeed);
            rightMotors.setSpeed(rightSpeed);
        }
    }

    void handleModeButton(bool buttonPressed) {
        if (buttonPressed && !previousButtonState) {
            isAutonomousMode = !isAutonomousMode;
            isTurning = false;

            Serial.println("\n=== Mode Change ===");
            Serial.print("Current Mode: ");
            Serial.println(isAutonomousMode ? "AUTONOMOUS" : "MANUAL CONTROL");
            Serial.println("=================\n");

            stop();
        }
        previousButtonState = buttonPressed;
    }

    void handleArmMode(bool armModePressed) {
        if (isArmMode != armModePressed) {
            isArmMode = armModePressed;

            if (isArmMode) {
                leftMotors.detach();
                rightMotors.detach();

                baseServo.attach(PinDefinitions::SERVO_BASE_PIN);
                shoulderServo.attach(PinDefinitions::SERVO_SHOULDER_PIN);
                elbowServo.attach(PinDefinitions::SERVO_ELBOW_PIN);
                gripperServo.attach(PinDefinitions::SERVO_GRIPPER_PIN);
                Serial.println("Servos attached - Arm Mode activated");
            }
            else {
                baseServo.detach();
                shoulderServo.detach();
                elbowServo.detach();
                gripperServo.detach();
                Serial.println("Servos detached - Arm Mode deactivated");

                leftMotors.attach();
                rightMotors.attach();
                Serial.println("Motors reattached - Drive Mode activated");
            }

            Serial.println("\n=== Mode Change ===");
            Serial.print("Current Mode: ");
            Serial.println(isArmMode ? "ARM CONTROL" : "DRIVE CONTROL");
            Serial.println("=================\n");
            stop();
        }
    }

    uint16_t readUltrasonicSensor() {
        digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
        delayMicroseconds(2);
        digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

        unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH);
        uint16_t distance = duration / 29 / 2;

        Serial.print("Ultrasonic Distance: ");
        Serial.print(distance);
        Serial.println(" mm");

        return distance;
    }

    uint16_t readTOFSensor(uint8_t channel) {
        tcaselect(channel);
        uint16_t distance = 0;
        if (channel == TOF_LEFT_CHANNEL) {
            distance = sensorLeft.readRangeSingleMillimeters();
            distance += TOF_LEFT_OFFSET;
        } else if (channel == TOF_RIGHT_CHANNEL) {
            distance = sensorRight.readRangeSingleMillimeters();
            distance += TOF_RIGHT_OFFSET;
        }
        return distance;
    }

    void updateAutonomous() {
        // Read all sensors only when in autonomous mode
        uint16_t distanceCenter = readUltrasonicSensor();
        uint16_t distanceLeft = readTOFSensor(TOF_LEFT_CHANNEL);
        uint16_t distanceRight = readTOFSensor(TOF_RIGHT_CHANNEL);

        {
            std::lock_guard<std::mutex> lock(sensorMutex);
            lastDistanceCenter = distanceCenter;
            lastDistanceLeft = distanceLeft;
            lastDistanceRight = distanceRight;
        }

        Serial.printf("Center Distance: %d mm\n", lastDistanceCenter);
        // Serial.printf("Left Distance: %d mm\n", lastDistanceLeft);
        // Serial.printf("Right Distance: %d mm\n", lastDistanceRight);

        if (isReversing) {
            Serial.println("State: Reversing");
            setMotorSpeeds(AUTONOMOUS_SPEED, AUTONOMOUS_SPEED);
            if (millis() - actionStartTime >= REVERSE_DURATION) {
                isReversing = false;
                isTurning = true; // Always turn after reversing
                actionStartTime = millis();
                Serial.println("Transition to Turning");
            }
        }
        else if (isTurning) {
            Serial.println("State: Turning");
            // Always turn for TURN_DURATION, then move forward
            if (millis() - actionStartTime >= TURN_DURATION) {
                isTurning = false;
                Serial.println("Transition to Moving Forward");
            } else {
                if (lastDistanceLeft > lastDistanceRight) {
                    setMotorSpeeds(TURNING_SPEED, -TURNING_SPEED);
                    Serial.println("Turning Left");
                } else {
                    setMotorSpeeds(-TURNING_SPEED, TURNING_SPEED);
                    Serial.println("Turning Right");
                }
            }
        }
        else {
            Serial.println("State: Moving Forward");
            if (lastDistanceCenter <= OBSTACLE_THRESHOLD_CENTER) {
                stop();
                isReversing = true;
                actionStartTime = millis();
                Serial.println("Obstacle Detected in Front, Transition to Reversing");
            }
            else if (lastDistanceRight <= OBSTACLE_THRESHOLD_TOF) {
                setMotorSpeeds(TURNING_SPEED, -TURNING_SPEED); // Turn left in place
                Serial.println("Right obstacle detected, turning left in place");
            }
            else if (lastDistanceLeft <= OBSTACLE_THRESHOLD_TOF) {
                setMotorSpeeds(-TURNING_SPEED, TURNING_SPEED); // Turn right in place
                Serial.println("Left obstacle detected, turning right in place");
            }
            else {
                setMotorSpeeds(-AUTONOMOUS_SPEED, -AUTONOMOUS_SPEED);
            }
        }

        delay(50);
    }

    void readSensorThread() {
        while (true) {
            delay(200); // Thread does nothing now, or you can remove the thread entirely
        }
    }

    bool getAutonomousMode() const {
        return isAutonomousMode;
    }

    bool getArmMode() const {
        return isArmMode;
    }

    void stop() {
        leftMotors.stop();
        rightMotors.stop();
    }

    void update() {
        if (millis() - lastCommandTime > COMMAND_TIMEOUT) {
            stop();
        }

        if (isAutonomousMode) {
            updateAutonomous();
        }
    }
};

class ESPNowCommunication {
private:
    RobotDrive& robotDrive;
    static RobotDrive* instancePtr;
    unsigned long lastDisplayUpdate;
    static const unsigned long DISPLAY_INTERVAL = 1000;

    static void onDataReceived(const uint8_t* mac, const uint8_t* incomingData, int len) {
        if (len < sizeof(MotorData) || !instancePtr) return;

        MotorData* data = (MotorData*)incomingData;

        instancePtr->handleModeButton(data->modeButton);

        if (!instancePtr->getAutonomousMode()) {
            if (data->secondButton) {
                if (instancePtr->getArmMode()) {
                    Serial.println("\n--- Arm Mode ---");
                    Serial.printf("Base: %d, Shoulder: %d\n", data->servos.base, data->servos.shoulder);
                    Serial.printf("Elbow: %d, Gripper: %d\n", data->servos.elbow, data->servos.gripper);

                    int baseAngle = map(data->servos.base, -128, 127, 0, 180);
                    int shoulderAngle = map(data->servos.shoulder, -128, 127, 0, 180);
                    int elbowAngle = map(data->servos.elbow, -128, 127, 0, 180);
                    int gripperAngle = map(data->servos.gripper, -128, 127, 0, 180);

                    Serial.printf("Mapped Angles - Base: %d, Shoulder: %d, Elbow: %d, Gripper: %d\n",
                        baseAngle, shoulderAngle, elbowAngle, gripperAngle);

                    baseServo.write(baseAngle);
                    shoulderServo.write(shoulderAngle);
                    elbowServo.write(elbowAngle);
                    gripperServo.write(gripperAngle);
                }

                instancePtr->handleArmMode(true);
            }
            else {
                instancePtr->handleArmMode(false);

                int leftSpeed = map(data->leftMotors, -127, 127, 255, -255);
                int rightSpeed = map(data->rightMotors, -127, 127, 255, -255);

                unsigned long currentTime = millis();
                static unsigned long lastDisplayUpdate = 0;
                if (currentTime - lastDisplayUpdate >= DISPLAY_INTERVAL) {
                    Serial.println("\n--- Robot Status ---");
                    Serial.print("Mode: ");
                    Serial.println("MANUAL DRIVE");
                    Serial.print("Left Motors: ");
                    Serial.println(leftSpeed);
                    Serial.print("Right Motors: ");
                    Serial.println(rightSpeed);
                    Serial.println("------------------\n");
                    lastDisplayUpdate = currentTime;
                }

                instancePtr->setMotorSpeeds(leftSpeed, rightSpeed);
            }
        }
    }

public:
    ESPNowCommunication(RobotDrive& drive)
      : robotDrive(drive), lastDisplayUpdate(0) {
        instancePtr = &robotDrive;
    }

    void printMACAddress() {
        Serial.println("ESP32 MAC Address:");
        Serial.print("MAC: ");
        uint8_t macAddr[6];
        esp_read_mac(macAddr, ESP_MAC_WIFI_STA);
        char macStr[18];
        snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
            macAddr[0], macAddr[1], macAddr[2], macAddr[3], macAddr[4], macAddr[5]);
        Serial.println(macStr);
    }

    bool init() {
        WiFi.mode(WIFI_STA);
        if (esp_now_init() != ESP_OK) {
            Serial.println("ESP-NOW initialization failed");
            return false;
        }

        esp_now_register_recv_cb(onDataReceived);

        Serial.println("\n=== Initial Mode ===");
        Serial.println("Current Mode: MANUAL CONTROL");
        Serial.println("==================\n");
        return true;
    }
};

// Static member initialization
RobotDrive* ESPNowCommunication::instancePtr = nullptr;

// Global instances
RobotDrive robotDrive;
ESPNowCommunication communication(robotDrive);

void setup() {
    Serial.begin(115200);
    Wire.begin();

    pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
    pinMode(ULTRASONIC_ECHO_PIN, INPUT);

    Serial.println("Servos will be initialized when entering arm mode");

    communication.printMACAddress();

    if (!communication.init()) {
        Serial.println("Communication initialization failed!");
        while (1) { delay(1000); }
    }

    Serial.println("Initializing TOF sensors...");

    tcaselect(TOF_LEFT_CHANNEL);
    if (!sensorLeft.init()) {
        Serial.println("Failed to initialize left TOF sensor!");
    } else {
        sensorLeft.setTimeout(500);
        sensorLeft.startContinuous();
        Serial.println("Left TOF sensor initialized successfully.");
    }

    tcaselect(TOF_RIGHT_CHANNEL);
    if (!sensorRight.init()) {
        Serial.println("Failed to initialize right TOF sensor!");
    } else {
        sensorRight.setTimeout(500);
        sensorRight.startContinuous();
        Serial.println("Right TOF sensor initialized successfully.");
    }

    robotDrive.stop();
    Serial.println("Robot initialized successfully!");
}

void loop() {
    robotDrive.update();
}