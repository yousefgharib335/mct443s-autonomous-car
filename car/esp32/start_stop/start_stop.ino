// Start and stop the car from the Pi. Based on forward_drive.ino.
//
// After calibration the motors stay OFF. Over USB serial (115200 baud), send:
//   start   drive forward and hold the direction the car points in now
//   stop    turn the motors off
// Each command ends with a new line.

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// IMU
Adafruit_MPU6050 mpu;

constexpr uint8_t kSdaPin = 16;
constexpr uint8_t kSclPin = 17;

// Left motor
constexpr uint8_t kLeftEnablePin = 21;
constexpr uint8_t kLeftIn1Pin = 26;
constexpr uint8_t kLeftIn2Pin = 27;
constexpr uint8_t kLeftEncoderAPin = 32;
constexpr uint8_t kLeftEncoderBPin = 33;

// Right motor
constexpr uint8_t kRightEnablePin = 22;
constexpr uint8_t kRightIn3Pin = 18;
constexpr uint8_t kRightIn4Pin = 19;
constexpr uint8_t kRightEncoderAPin = 25;
constexpr uint8_t kRightEncoderBPin = 23;

// Wheel speed control (tune these)
constexpr float targetSpeed = 2000;  // Encoder ticks per second, both wheels
constexpr float Kp = 0.10;          // PWM per tick/s of error
constexpr float Ki = 0.50;          // PWM per tick/s of error, per second
constexpr int maxPwm = 255;

// Heading hold (tune these)
// The correction is a fraction of targetSpeed: 0.01 per degree means the two
// wheels are each changed by 1% of the target for every degree of yaw.
constexpr float headingKp = 0.010;     // Per degree away from the start heading
constexpr float headingKd = 0.001;     // Per degree/second of turning
constexpr float maxCorrection = 0.30;  // Largest change, 0.30 = 30% of target
constexpr float gyroZSign = 1;         // Yaw must go up when the car turns LEFT.
                                       // If it goes down, change this to -1

// Timing
constexpr unsigned long gyroPeriodMs = 10;
constexpr unsigned long controlPeriodMs = 50;
constexpr unsigned long printPeriodMs = 100;

// Encoder counters
volatile long leftCount = 0;
volatile long rightCount = 0;

// Speed controller state for one wheel
struct WheelControl {
  long previousCount;
  float speed;     // Measured speed (ticks/s)
  float integral;  // I part of the output (PWM)
  int pwm;
};

WheelControl leftWheel = {0, 0, 0, 0};
WheelControl rightWheel = {0, 0, 0, 0};

// Commands from the Pi
bool driving = false;
String command = "";

// Heading state
float yaw = 0;             // Degrees from the start heading, left is positive
float yawRate = 0;         // Degrees per second, left is positive
float headingChange = 0;   // Ticks/s added to the left wheel, taken from the right

unsigned long previousGyroTime = 0;
unsigned long previousControlTime = 0;
unsigned long previousPrintTime = 0;

// Gyroscope offsets
float gyroXOffset = 0;
float gyroYOffset = 0;
float gyroZOffset = 0;

// Accelerometer offsets
float accXOffset = 0;
float accYOffset = 0;
float accZOffset = 0;

// Calibration settings
constexpr int calibrationSamples = 1000;
constexpr float gravity = 9.80665;

// Left encoder interrupt
void IRAM_ATTR leftEncoderISR() {
  if (digitalRead(kLeftEncoderBPin)) {
    leftCount++;
  } else {
    leftCount--;
  }
}

// Right encoder interrupt
void IRAM_ATTR rightEncoderISR() {
  if (digitalRead(kRightEncoderBPin)) {
    rightCount++;
  } else {
    rightCount--;
  }
}

// PI speed control for one wheel
void updateWheel(WheelControl &wheel, float target, long count, float seconds, uint8_t enablePin) {
  // Only the size of the speed is used, because the two encoders may count
  // in opposite directions. This works while the car only drives forward.
  wheel.speed = fabsf((count - wheel.previousCount) / seconds);
  wheel.previousCount = count;

  float error = target - wheel.speed;

  // Limit the integral so it cannot keep growing at full power
  wheel.integral += Ki * error * seconds;
  wheel.integral = constrain(wheel.integral, 0.0f, (float)maxPwm);

  float output = Kp * error + wheel.integral;
  wheel.pwm = (int)constrain(output, 0.0f, (float)maxPwm);

  analogWrite(enablePin, wheel.pwm);
}

// Add up the gyro readings to get the yaw angle
void updateYaw(float seconds) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  yawRate = gyroZSign * (g.gyro.z - gyroZOffset) * RAD_TO_DEG;
  yaw += yawRate * seconds;
}

// PD heading control. When the car has turned left, the left wheel speeds up
// and the right wheel slows down, which turns the car back to the right.
void updateHeading() {
  float correction = headingKp * yaw + headingKd * yawRate;
  correction = constrain(correction, -maxCorrection, maxCorrection);
  headingChange = correction * targetSpeed;
}

void startMotors() {
  if (!driving) {
    // Start the speed control fresh
    leftWheel = {leftCount, 0, 0, 0};
    rightWheel = {rightCount, 0, 0, 0};
    previousControlTime = millis();

    // Lock the heading: the direction the car points now is 0 degrees
    yaw = 0;
    driving = true;
  }
  Serial.println("STARTED");
}

void stopMotors() {
  driving = false;
  analogWrite(kLeftEnablePin, 0);
  analogWrite(kRightEnablePin, 0);

  headingChange = 0;
  leftWheel.speed = 0;
  rightWheel.speed = 0;
  leftWheel.pwm = 0;
  rightWheel.pwm = 0;
  Serial.println("STOPPED");
}

// Collect characters until a full line has arrived, then act on it
void readCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      command.trim();
      if (command == "start") {
        startMotors();
      } else if (command == "stop") {
        stopMotors();
      }
      command = "";
    } else if (command.length() < 20) {
      command += c;
    }
  }
}

// IMU calibration
void calibrateIMU() {
  Serial.println("Keep the robot stationary...");
  Serial.println("Calibration starts in 3 seconds");

  delay(3000);

  Serial.println("Calibrating IMU...");

  sensors_event_t a, g, temp;

  float sumGx = 0;
  float sumGy = 0;
  float sumGz = 0;

  float sumAx = 0;
  float sumAy = 0;
  float sumAz = 0;

  for (int i = 0; i < calibrationSamples; i++) {
    mpu.getEvent(&a, &g, &temp);

    // Gyroscope
    sumGx += g.gyro.x;
    sumGy += g.gyro.y;
    sumGz += g.gyro.z;

    // Accelerometer
    sumAx += a.acceleration.x;
    sumAy += a.acceleration.y;
    sumAz += a.acceleration.z;

    delay(5);
  }

  // Calculate gyroscope offsets
  gyroXOffset = sumGx / calibrationSamples;
  gyroYOffset = sumGy / calibrationSamples;
  gyroZOffset = sumGz / calibrationSamples;

  // Calculate accelerometer offsets
  accXOffset = sumAx / calibrationSamples;
  accYOffset = sumAy / calibrationSamples;
  accZOffset = (sumAz / calibrationSamples) - gravity;

  Serial.println("Calibration complete!");

  // Print gyroscope offsets
  Serial.println("Gyroscope offsets (deg/s)");

  Serial.print("Gx: ");
  Serial.println(gyroXOffset * RAD_TO_DEG, 4);

  Serial.print("Gy: ");
  Serial.println(gyroYOffset * RAD_TO_DEG, 4);

  Serial.print("Gz: ");
  Serial.println(gyroZOffset * RAD_TO_DEG, 4);

  // Print accelerometer offsets
  Serial.println("Accelerometer offsets (m/s^2)");

  Serial.print("Ax: ");
  Serial.println(accXOffset, 4);

  Serial.print("Ay: ");
  Serial.println(accYOffset, 4);

  Serial.print("Az: ");
  Serial.println(accZOffset, 4);

  Serial.println("----------------------------");
}

void setup() {
  Serial.begin(115200);

  // Left motor pins
  pinMode(kLeftEnablePin, OUTPUT);
  pinMode(kLeftIn1Pin, OUTPUT);
  pinMode(kLeftIn2Pin, OUTPUT);

  // Right motor pins
  pinMode(kRightEnablePin, OUTPUT);
  pinMode(kRightIn3Pin, OUTPUT);
  pinMode(kRightIn4Pin, OUTPUT);

  // Stop motors during calibration
  digitalWrite(kLeftEnablePin, LOW);
  digitalWrite(kRightEnablePin, LOW);

  // Encoder pins
  pinMode(kLeftEncoderAPin, INPUT_PULLUP);
  pinMode(kLeftEncoderBPin, INPUT_PULLUP);
  pinMode(kRightEncoderAPin, INPUT_PULLUP);
  pinMode(kRightEncoderBPin, INPUT_PULLUP);

  // Attach encoder interrupts
  attachInterrupt(digitalPinToInterrupt(kLeftEncoderAPin),
                  leftEncoderISR, RISING);

  attachInterrupt(digitalPinToInterrupt(kRightEncoderAPin),
                  rightEncoderISR, RISING);

  // Initialize I2C
  Wire.begin(kSdaPin, kSclPin);

  // Initialize MPU6050
  if (!mpu.begin(0x68, &Wire)) {
    Serial.println("MPU6050 connection failed!");

    while (true) {
      delay(100);
    }
  }

  Serial.println("MPU6050 connected successfully!");

  // IMU configuration
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Calibrate IMU
  calibrateIMU();

  delay(1000);

  // Left motor forward
  digitalWrite(kLeftIn1Pin, HIGH);
  digitalWrite(kLeftIn2Pin, LOW);

  // Right motor forward
  digitalWrite(kRightIn3Pin, HIGH);
  digitalWrite(kRightIn4Pin, LOW);

  previousPrintTime = millis();
  previousGyroTime = millis();

  // Forget anything sent during calibration, so the car cannot start late
  while (Serial.available() > 0) {
    Serial.read();
  }

  // No power until "start" arrives
  stopMotors();
  Serial.println("READY");
}

void loop() {
  readCommands();

  unsigned long now = millis();

  // Yaw angle
  if (now - previousGyroTime >= gyroPeriodMs) {
    float seconds = (now - previousGyroTime) / 1000.0f;
    previousGyroTime = now;

    updateYaw(seconds);
  }

  // Heading hold and wheel speed control
  if (driving && now - previousControlTime >= controlPeriodMs) {
    float seconds = (now - previousControlTime) / 1000.0f;
    previousControlTime = now;

    updateHeading();
    updateWheel(leftWheel, targetSpeed + headingChange, leftCount, seconds, kLeftEnablePin);
    updateWheel(rightWheel, targetSpeed - headingChange, rightCount, seconds, kRightEnablePin);
  }

  if (now - previousPrintTime < printPeriodMs) {
    return;
  }
  previousPrintTime = now;

  sensors_event_t a, g, temp;

  mpu.getEvent(&a, &g, &temp);

  // Calibrated accelerometer (m/s²)
  float ax = a.acceleration.x - accXOffset;
  float ay = a.acceleration.y - accYOffset;
  float az = a.acceleration.z - accZOffset;

  // Calibrated gyroscope (degrees/second)
  float gx = (g.gyro.x - gyroXOffset) * RAD_TO_DEG;
  float gy = (g.gyro.y - gyroYOffset) * RAD_TO_DEG;
  float gz = (g.gyro.z - gyroZOffset) * RAD_TO_DEG;

  // Heading (degrees) and speed correction (ticks/s)
  Serial.print("Yaw: ");
  Serial.print(yaw, 1);

  Serial.print(" | Corr: ");
  Serial.print(headingChange, 0);

  // Wheel speeds (ticks/s) and motor power
  Serial.print(" | Target: ");
  Serial.print(targetSpeed, 0);

  Serial.print(" | L speed: ");
  Serial.print(leftWheel.speed, 0);

  Serial.print(" R speed: ");
  Serial.print(rightWheel.speed, 0);

  Serial.print(" | L PWM: ");
  Serial.print(leftWheel.pwm);

  Serial.print(" R PWM: ");
  Serial.print(rightWheel.pwm);

  // Encoder readings
  Serial.print(" | Left: ");
  Serial.print(leftCount);

  Serial.print(" | Right: ");
  Serial.print(rightCount);

  // Accelerometer readings
  Serial.print(" | Ax: ");
  Serial.print(ax, 3);

  Serial.print(" Ay: ");
  Serial.print(ay, 3);

  Serial.print(" Az: ");
  Serial.print(az, 3);

  // Gyroscope readings
  Serial.print(" | Gx: ");
  Serial.print(gx, 3);

  Serial.print(" Gy: ");
  Serial.print(gy, 3);

  Serial.print(" Gz: ");
  Serial.println(gz, 3);
}
