// Task 2: lane_follow_v2 plus the ultrasonic sensor. Everything else is the same,
// so lane_follow.py (Task 1) works with this sketch too. Run task2.py on the Pi.
// The Pi steers from the camera, this ESP drives the wheels.
//
// The motors stay OFF until the Pi sends a command. One command per line:
//   V <speed> <turn>
//     speed: forward speed in encoder ticks per second, 0 = stop
//     turn:  turning rate in degrees per second, left is positive, 0 = straight
// Example: "V 500 0" drives straight ahead at 500 ticks/s.
// The gyro makes the car turn at the asked rate, so the camera on the Pi decides
// the direction and the ESP keeps the turning smooth.
//
// The Pi must keep repeating the command. If none arrives for
// commandTimeoutMs, the motors stop. The car only drives forward.
//
// Telemetry line sent to the Pi every telemetryPeriodMs:
//   T,time_ms,left_count,right_count,left_speed,right_speed,yaw,yaw_rate,left_pwm,right_pwm
// Ultrasonic line, after each measurement (about every sonarPeriodMs):
//   U,time_ms,distance_cm      distance_cm is -1 when no echo came back (nothing in range)
//
// Ultrasonic (HC-SR04): TRIG on D13, ECHO on D34. The sensor needs 5 V, and its ECHO
// gives 5 V, so ECHO goes through a voltage divider to 3.3 V before D34.
// The echo is timed by an interrupt, so waiting for it never holds up the motors.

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

// Ultrasonic
constexpr uint8_t kTrigPin = 13;
constexpr uint8_t kEchoPin = 34;     // Input only pin, fine for ECHO

// Wheel speed control (tune these)
constexpr float maxSpeed = 2000;    // Ticks/s, faster commands are limited to this
constexpr float Kp = 0.25;          // PWM per tick/s of error
constexpr float Ki = 1.25;          // PWM per tick/s of error, per second
constexpr int maxPwm = 255;

// Heading hold (tune these)
// The correction is a fraction of the speed: 0.02 per degree means the two
// wheels are each changed by 2% of the speed for every degree of yaw error.
constexpr float headingKp = 0.040;     // Per degree away from the wanted heading
constexpr float headingKd = 0.001;     // Per degree/second of unwanted turning
constexpr float maxCorrection = 0.60;  // Largest change, 0.60 = 60% of speed
constexpr float gyroZSign = 1;         // Yaw must go up when the car turns LEFT.
                                       // If it goes down, change this to -1
constexpr float maxHeadingError = 30;  // Degrees the wanted heading can run ahead

// Timing
constexpr unsigned long gyroPeriodMs = 10;
constexpr unsigned long controlPeriodMs = 50;
constexpr unsigned long telemetryPeriodMs = 50;
constexpr unsigned long commandTimeoutMs = 300;
constexpr unsigned long sonarPeriodMs = 60;      // HC-SR04 needs at least 60 ms between pings
constexpr unsigned long sonarTimeoutUs = 25000;  // No echo after this = nothing within 4 m

// Encoder counters
volatile long leftCount = 0;
volatile long rightCount = 0;

// Ultrasonic echo timing, set by the interrupt
volatile unsigned long echoStartUs = 0;
volatile unsigned long echoLengthUs = 0;   // 0 = not finished yet
unsigned long pingTimeUs = 0;
bool waitingForEcho = false;

// Speed controller state for one wheel
struct WheelControl {
  long previousCount;
  float speed;     // Measured speed (ticks/s)
  float integral;  // I part of the output (PWM)
  int pwm;
};

WheelControl leftWheel = {0, 0, 0, 0};
WheelControl rightWheel = {0, 0, 0, 0};

// Latest command from the Pi
float targetSpeed = 0;     // Ticks per second
float turnRate = 0;        // Degrees per second, left is positive
bool driving = false;
unsigned long previousCommandTime = 0;

char commandLine[32];
uint8_t commandLength = 0;
bool commandTooLong = false;

// Heading state
float yaw = 0;             // Degrees since power-up, left is positive
float wantedYaw = 0;       // Heading to hold, moved by the turn command
float yawRate = 0;         // Degrees per second, left is positive
float headingChange = 0;   // Ticks/s added to the left wheel, taken from the right

unsigned long previousGyroTime = 0;
unsigned long previousControlTime = 0;
unsigned long previousTelemetryTime = 0;
unsigned long previousSonarTime = 0;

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

// ECHO goes high when the sound leaves and low when it comes back
void IRAM_ATTR echoISR() {
  if (digitalRead(kEchoPin)) {
    echoStartUs = micros();
  } else if (echoStartUs != 0) {
    echoLengthUs = micros() - echoStartUs;
  }
}

// Start a measurement: a 10 microsecond pulse on TRIG
void sendPing() {
  echoStartUs = 0;
  echoLengthUs = 0;
  digitalWrite(kTrigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(kTrigPin, LOW);
  pingTimeUs = micros();
  waitingForEcho = true;
}

// Send the distance once the echo is back, or -1 if it never came
void checkEcho() {
  if (!waitingForEcho) {
    return;
  }
  unsigned long length = echoLengthUs;
  if (length > 0) {
    waitingForEcho = false;
    Serial.printf("U,%lu,%.1f\n", millis(), length / 58.0f);   // 58 us per cm, there and back
  } else if (micros() - pingTimeUs > sonarTimeoutUs) {
    waitingForEcho = false;
    Serial.printf("U,%lu,-1\n", millis());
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

// PD heading control. The turn command moves the wanted heading. When the car
// points too far left, the left wheel speeds up and the right wheel slows down.
void updateHeading(float seconds) {
  wantedYaw += turnRate * seconds;
  wantedYaw = constrain(wantedYaw, yaw - maxHeadingError, yaw + maxHeadingError);

  float correction = headingKp * (yaw - wantedYaw) + headingKd * (yawRate - turnRate);
  correction = constrain(correction, -maxCorrection, maxCorrection);
  headingChange = correction * targetSpeed;
}

void stopMotors() {
  driving = false;
  targetSpeed = 0;
  turnRate = 0;
  headingChange = 0;
  leftWheel.integral = 0;
  rightWheel.integral = 0;
  leftWheel.pwm = 0;
  rightWheel.pwm = 0;
  analogWrite(kLeftEnablePin, 0);
  analogWrite(kRightEnablePin, 0);
}

// Handle one complete line, such as "V 500 0"
void handleCommand(const char *line) {
  float speed, turn;
  char extra;

  // Exactly two numbers are needed. Damaged lines are ignored.
  if (sscanf(line, "V %f %f %c", &speed, &turn, &extra) != 2 ||
      !isfinite(speed) || !isfinite(turn)) {
    return;
  }

  previousCommandTime = millis();

  if (speed <= 0) {
    stopMotors();
    return;
  }

  // Hold the direction the car points in when it starts moving
  if (!driving) {
    wantedYaw = yaw;
    driving = true;
  }
  targetSpeed = constrain(speed, 0.0f, maxSpeed);
  turnRate = constrain(turn, -180.0f, 180.0f);
}

void readCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      commandLine[commandLength] = '\0';
      if (!commandTooLong) {
        handleCommand(commandLine);
      }
      commandLength = 0;
      commandTooLong = false;
    } else if (commandLength < sizeof(commandLine) - 1) {
      commandLine[commandLength++] = c;
    } else {
      commandTooLong = true;
    }
  }
}

void sendTelemetry() {
  // Counts are sent without a sign, so forward is always positive
  Serial.printf("T,%lu,%ld,%ld,%.0f,%.0f,%.2f,%.2f,%d,%d\n",
                millis(), labs(leftCount), labs(rightCount),
                leftWheel.speed, rightWheel.speed, yaw, yawRate,
                leftWheel.pwm, rightWheel.pwm);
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

  // Ultrasonic pins
  pinMode(kTrigPin, OUTPUT);
  digitalWrite(kTrigPin, LOW);
  pinMode(kEchoPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(kEchoPin), echoISR, CHANGE);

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

  // Both motors are set to forward but get no power until a command arrives

  // Left motor forward
  digitalWrite(kLeftIn1Pin, HIGH);
  digitalWrite(kLeftIn2Pin, LOW);

  // Right motor forward
  digitalWrite(kRightIn3Pin, HIGH);
  digitalWrite(kRightIn4Pin, LOW);

  stopMotors();

  leftWheel.previousCount = leftCount;
  rightWheel.previousCount = rightCount;
  previousControlTime = millis();
  previousTelemetryTime = millis();

  // The direction the car points now is 0 degrees
  yaw = 0;
  previousGyroTime = millis();

  // Forget commands that arrived during calibration
  while (Serial.available() > 0) {
    Serial.read();
  }

  Serial.println("READY");
}

// Measure a wheel's speed while the motors are off
void measureWheel(WheelControl &wheel, long count, float seconds) {
  wheel.speed = fabsf((count - wheel.previousCount) / seconds);
  wheel.previousCount = count;
}

void loop() {
  readCommands();

  unsigned long now = millis();

  // Safety stop when the Pi goes quiet
  if (driving && now - previousCommandTime >= commandTimeoutMs) {
    stopMotors();
    Serial.println("STOPPED: no command from the Pi");
  }

  // Yaw angle
  if (now - previousGyroTime >= gyroPeriodMs) {
    float seconds = (now - previousGyroTime) / 1000.0f;
    previousGyroTime = now;

    updateYaw(seconds);
  }

  // Heading and wheel speed control
  if (now - previousControlTime >= controlPeriodMs) {
    float seconds = (now - previousControlTime) / 1000.0f;
    previousControlTime = now;

    if (driving) {
      updateHeading(seconds);
      updateWheel(leftWheel, targetSpeed + headingChange, leftCount, seconds, kLeftEnablePin);
      updateWheel(rightWheel, targetSpeed - headingChange, rightCount, seconds, kRightEnablePin);
    } else {
      measureWheel(leftWheel, leftCount, seconds);
      measureWheel(rightWheel, rightCount, seconds);
    }
  }

  if (now - previousTelemetryTime >= telemetryPeriodMs) {
    previousTelemetryTime = now;
    sendTelemetry();
  }

  // Ultrasonic: ping every sonarPeriodMs, report when the echo is back
  checkEcho();
  if (!waitingForEcho && now - previousSonarTime >= sonarPeriodMs) {
    previousSonarTime = now;
    sendPing();
  }
}
