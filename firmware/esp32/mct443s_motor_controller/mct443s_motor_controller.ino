#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

struct MotorConfig {
  uint8_t enable, in1, in2, encoderA, encoderB;
  int motorSign, encoderSign;
  uint32_t countsPerWheelRev;
  float kp, ki;
};

// GPIO numbers on the ESP32 Dev Module (ESP32-WROOM-32).
// Left motor: L298N channel A (OUT1 and OUT2).
constexpr uint8_t kLeftEnablePin = 21;    // ENA (PWM)
constexpr uint8_t kLeftIn1Pin = 26;       // IN1
constexpr uint8_t kLeftIn2Pin = 27;       // IN2
constexpr uint8_t kLeftEncoderAPin = 32;  // Left encoder A
constexpr uint8_t kLeftEncoderBPin = 33;  // Left encoder B

// Right motor: L298N channel B (OUT3 and OUT4).
constexpr uint8_t kRightEnablePin = 22;    // ENB (PWM)
constexpr uint8_t kRightIn3Pin = 18;       // IN3
constexpr uint8_t kRightIn4Pin = 19;       // IN4
constexpr uint8_t kRightEncoderAPin = 34;  // Right encoder A
constexpr uint8_t kRightEncoderBPin = 35;  // Right encoder B

// MPU6050 on the ESP32-WROOM right header. AD0 low selects 0x68.
constexpr int kImuSdaPin = 16;
constexpr int kImuSclPin = 17;
constexpr uint8_t kImuAddress = 0x68;
constexpr uint8_t kRegSampleDivider = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXHigh = 0x3B;
constexpr uint8_t kRegPowerManagement = 0x6B;
constexpr uint8_t kRegPowerManagement2 = 0x6C;
constexpr uint8_t kRegWhoAmI = 0x75;
constexpr uint32_t kImuPeriodMs = 40;

// Set the measured x4 counts per wheel revolution before enabling speed mode.
constexpr MotorConfig kLeft{
  kLeftEnablePin, kLeftIn1Pin, kLeftIn2Pin, kLeftEncoderAPin, kLeftEncoderBPin,
  1, 1, 0, 0.0f, 0.0f
};
constexpr MotorConfig kRight{
  kRightEnablePin, kRightIn3Pin, kRightIn4Pin, kRightEncoderAPin, kRightEncoderBPin,
  1, 1, 0, 0.0f, 0.0f
};
constexpr uint32_t kPwmHz = 10000;
constexpr uint8_t kPwmBits = 8;
constexpr uint32_t kControlUs = 20000;
constexpr uint32_t kFeedbackMs = 100;
constexpr uint32_t kTimeoutMs = 300;
constexpr float kBenchDuty = 0.25f;
constexpr float kSpeedDuty = 0.50f;
constexpr float kMaxRadPerSec = 8.0f;
constexpr float kTwoPi = 6.28318530718f;

enum class Mode { Idle, Bench, Speed };

struct Encoder {
  uint8_t a, b;
  uint8_t previous = 0;
  uint32_t count = 0;
};

struct Motor {
  const MotorConfig &config;
  Encoder encoder;
  uint32_t previousCount = 0;
  int64_t total = 0;
  float speed = 0.0f;
  float integral = 0.0f;
  int direction = 0;
  bool pwmReady = false;

  explicit Motor(const MotorConfig &c) : config(c), encoder{c.encoderA, c.encoderB} {}
};

Motor left(kLeft), right(kRight);
portMUX_TYPE encoderLock = portMUX_INITIALIZER_UNLOCKED;
// Quadrature table for state transitions 00 -> 01 -> 11 -> 10 -> 00.
DRAM_ATTR static const int8_t kStep[16] = {
   0,  1, -1,  0, -1,  0,  0,  1,
   1,  0,  0, -1,  0, -1,  1,  0
};
Mode mode = Mode::Idle;
bool pwmReady = false;
bool imuReady = false;
bool imuReadFailed = false;
uint32_t lastImuMs = 0;
float leftTarget = 0.0f, rightTarget = 0.0f;
uint32_t lastCommandMs = 0, lastControlUs = 0, lastFeedbackMs = 0;
char input[64];
size_t inputLength = 0;
bool discardLine = false;

uint8_t IRAM_ATTR readEncoder(const Encoder &encoder);
void IRAM_ATTR encoderEdge(void *argument);
bool beginMotor(Motor &motor);
void coast(Motor &motor);
void drive(Motor &motor, float duty);
void updateEncoder(Motor &motor, uint32_t count, float dt);
float speedDuty(Motor &motor, float target, float dt);
bool calibrated(const Motor &motor);

uint8_t IRAM_ATTR readEncoder(const Encoder &encoder) {
  return (gpio_get_level(static_cast<gpio_num_t>(encoder.a)) << 1)
         | gpio_get_level(static_cast<gpio_num_t>(encoder.b));
}

void IRAM_ATTR encoderEdge(void *argument) {
  Encoder &encoder = *static_cast<Encoder *>(argument);
  portENTER_CRITICAL_ISR(&encoderLock);
  const uint8_t current = readEncoder(encoder);
  encoder.count += kStep[(encoder.previous << 2) | current];
  encoder.previous = current;
  portEXIT_CRITICAL_ISR(&encoderLock);
}

bool beginMotor(Motor &motor) {
  const MotorConfig &c = motor.config;
  for (uint8_t pin : {c.enable, c.in1, c.in2}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pinMode(c.encoderA, INPUT);
  pinMode(c.encoderB, INPUT);
  motor.encoder.previous = readEncoder(motor.encoder);
  attachInterruptArg(c.encoderA, encoderEdge, &motor.encoder, CHANGE);
  attachInterruptArg(c.encoderB, encoderEdge, &motor.encoder, CHANGE);
  motor.pwmReady = ledcAttach(c.enable, kPwmHz, kPwmBits);
  if (motor.pwmReady) {
    ledcWrite(c.enable, 0);
  }
  return motor.pwmReady;
}

void coast(Motor &motor) {
  if (motor.pwmReady) {
    ledcWrite(motor.config.enable, 0);
  }
  digitalWrite(motor.config.in1, LOW);
  digitalWrite(motor.config.in2, LOW);
  motor.direction = 0;
}

void stopMotors() {
  mode = Mode::Idle;
  leftTarget = rightTarget = 0.0f;
  left.integral = right.integral = 0.0f;
  coast(left);
  coast(right);
}

void drive(Motor &motor, float duty) {
  const uint32_t pwm = lroundf(fabsf(duty) * ((1U << kPwmBits) - 1U));
  if (pwm == 0) {
    coast(motor);
    return;
  }
  const int requested = (duty > 0 ? 1 : -1) * motor.config.motorSign;
  if (motor.direction != 0 && requested != motor.direction) {
    coast(motor);  // Leave the bridge disabled for one control interval before reversal.
    return;
  }
  if (motor.direction != requested) {
    digitalWrite(motor.config.in1, requested > 0);
    digitalWrite(motor.config.in2, requested < 0);
    motor.direction = requested;
  }
  ledcWrite(motor.config.enable, pwm);
}

void updateEncoder(Motor &motor, uint32_t count, float dt) {
  const uint32_t wrapDelta = count - motor.previousCount;
  const int64_t delta = (wrapDelta <= INT32_MAX ? static_cast<int64_t>(wrapDelta)
                       : static_cast<int64_t>(wrapDelta) - (INT64_C(1) << 32))
                       * motor.config.encoderSign;
  motor.previousCount = count;
  motor.total += delta;
  if (motor.config.countsPerWheelRev) {
    const float instant = delta * kTwoPi / (motor.config.countsPerWheelRev * dt);
    motor.speed += (dt / (0.05f + dt)) * (instant - motor.speed);
  }
}

float speedDuty(Motor &motor, float target, float dt) {
  if (target == 0.0f) {
    motor.integral = 0.0f;
    return 0.0f;
  }
  const float sign = target > 0.0f ? 1.0f : -1.0f;
  const float error = fabsf(target) - sign * motor.speed;
  const float candidate = constrain(motor.integral + motor.config.ki * error * dt,
                                    0.0f, kSpeedDuty);
  const float output = motor.config.kp * error + candidate;
  if ((output >= 0.0f && output <= kSpeedDuty)
      || (output > kSpeedDuty && error < 0.0f) || (output < 0.0f && error > 0.0f)) {
    motor.integral = candidate;
  }
  return sign * constrain(motor.config.kp * error + motor.integral, 0.0f, kSpeedDuty);
}

bool calibrated(const Motor &motor) {
  const MotorConfig &c = motor.config;
  return c.countsPerWheelRev > 0 && isfinite(c.kp) && isfinite(c.ki)
         && c.kp > 0.0f && c.ki >= 0.0f;
}

void reportStatus(const char *status) {
  if (Serial.availableForWrite() >= static_cast<int>(strlen(status) + 2)) {
    Serial.println(status);
  }
}

void handleLine(const char *line) {
  if (strcmp(line, "STOP") == 0) {
    stopMotors();
    reportStatus("OK,STOP");
    return;
  }
  char command, extra;
  float l, r;
  if (sscanf(line, " %c %f %f %c", &command, &l, &r, &extra) != 3
      || !isfinite(l) || !isfinite(r) || (command != 'P' && command != 'V')) {
    stopMotors();
    reportStatus("ERR,COMMAND");
    return;
  }
  if (!pwmReady) {
    reportStatus("ERR,PWM");
    return;
  }
  const bool speed = command == 'V';
  if (speed && (!calibrated(left) || !calibrated(right))) {
    stopMotors();
    reportStatus("ERR,CALIBRATE");
    return;
  }
  const float limit = speed ? kMaxRadPerSec : kBenchDuty;
  if (fabsf(l) > limit || fabsf(r) > limit) {
    stopMotors();
    reportStatus("ERR,LIMIT");
    return;
  }
  const Mode requested = speed ? Mode::Speed : Mode::Bench;
  if (mode != requested) {
    stopMotors();
  }
  if (l * leftTarget < 0.0f) left.integral = 0.0f;
  if (r * rightTarget < 0.0f) right.integral = 0.0f;
  mode = requested;
  leftTarget = l;
  rightTarget = r;
  lastCommandMs = millis();
}

void readCommands() {
  // Limit work per loop so serial input cannot starve the stop timer.
  for (int remaining = 64; remaining > 0 && Serial.available(); --remaining) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      if (!discardLine && inputLength != 0) {
        input[inputLength] = '\0';
        handleLine(input);
      }
      inputLength = 0;
      discardLine = false;
    } else if (c != '\r' && !discardLine) {
      if (inputLength < sizeof(input) - 1 && c != '\0') {
        input[inputLength++] = c;
      } else {
        stopMotors();
        discardLine = true;
        reportStatus("ERR,COMMAND");
      }
    }
  }
}

void writeSerialFrame(const char *message, int size, size_t capacity) {
  if (size > 0 && static_cast<size_t>(size) < capacity && Serial.availableForWrite() >= size) {
    Serial.write(reinterpret_cast<const uint8_t *>(message), size);
  }
}

void reportFeedback(uint32_t now) {
  char message[128], l[20], r[20];
  if (left.config.countsPerWheelRev) snprintf(l, sizeof(l), "%.3f", left.speed);
  else strcpy(l, "NA");
  if (right.config.countsPerWheelRev) snprintf(r, sizeof(r), "%.3f", right.speed);
  else strcpy(r, "NA");
  const int size = snprintf(message, sizeof(message), "E,%lu,%lld,%lld,%s,%s\n",
                            static_cast<unsigned long>(now),
                            static_cast<long long>(left.total), static_cast<long long>(right.total),
                            l, r);
  writeSerialFrame(message, size, sizeof(message));
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readImuRegisters(uint8_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(kImuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kImuAddress, length) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    data[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool beginImu() {
  if (!Wire.begin(kImuSdaPin, kImuSclPin, 100000)) {
    return false;
  }
  Wire.setTimeOut(5);
  uint8_t whoAmI;
  if (!readImuRegisters(kRegWhoAmI, &whoAmI, 1) || whoAmI != 0x68) {
    return false;
  }
  return writeImuRegister(kRegPowerManagement, 0x01)  // Wake and use the X gyro PLL.
         && writeImuRegister(kRegPowerManagement2, 0x00)
         && writeImuRegister(kRegConfig, 0x03)       // Enable the low-pass filter.
         && writeImuRegister(kRegSampleDivider, 4)   // 1 kHz / (1 + 4) = 200 Hz.
         && writeImuRegister(kRegGyroConfig, 0x00)    // +/-250 degrees/s.
         && writeImuRegister(kRegAccelConfig, 0x00);  // +/-2 g.
}

int32_t imuWord(const uint8_t *bytes) {
  const int32_t value = (static_cast<int32_t>(bytes[0]) << 8) | bytes[1];
  return value >= 0x8000 ? value - 0x10000 : value;
}

void reportImu() {
  uint8_t data[14];
  const uint32_t now = millis();
  if (!readImuRegisters(kRegAccelXHigh, data, sizeof(data))) {
    if (!imuReadFailed) {
      reportStatus("ERR,IMU_READ");
    }
    imuReadFailed = true;
    return;
  }
  imuReadFailed = false;
  // Skip the two temperature bytes between acceleration and angular rate.
  constexpr float accelScale = 9.80665f / 16384.0f;
  constexpr float gyroScale = kTwoPi / (360.0f * 131.0f);
  char message[96];
  const int size = snprintf(message, sizeof(message), "I,%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n",
                            static_cast<unsigned long>(now),
                            imuWord(data) * accelScale,
                            imuWord(data + 2) * accelScale,
                            imuWord(data + 4) * accelScale,
                            imuWord(data + 8) * gyroScale,
                            imuWord(data + 10) * gyroScale,
                            imuWord(data + 12) * gyroScale);
  writeSerialFrame(message, size, sizeof(message));
}

void setup() {
  Serial.begin(115200);
  const bool leftReady = beginMotor(left);
  const bool rightReady = beginMotor(right);
  pwmReady = leftReady && rightReady;
  stopMotors();
  imuReady = beginImu();
  lastImuMs = millis();
  lastControlUs = micros();
  reportStatus(pwmReady ? "READY" : "ERR,PWM");
  reportStatus(imuReady ? "OK,IMU" : "ERR,IMU_INIT");
}

void loop() {
  readCommands();
  const uint32_t now = millis();
  if (mode != Mode::Idle && now - lastCommandMs >= kTimeoutMs) {
    stopMotors();
    reportStatus("ERR,TIMEOUT");
  }
  const uint32_t tick = micros();
  const uint32_t elapsed = tick - lastControlUs;
  if (elapsed >= kControlUs) {
    lastControlUs = tick;
    uint32_t leftCount, rightCount;
    portENTER_CRITICAL(&encoderLock);
    leftCount = left.encoder.count;
    rightCount = right.encoder.count;
    portEXIT_CRITICAL(&encoderLock);
    const float dt = elapsed * 1.0e-6f;
    updateEncoder(left, leftCount, dt);
    updateEncoder(right, rightCount, dt);
    if (mode != Mode::Idle) {
      drive(left, mode == Mode::Bench ? leftTarget : speedDuty(left, leftTarget, dt));
      drive(right, mode == Mode::Bench ? rightTarget : speedDuty(right, rightTarget, dt));
    }
  }
  if (now - lastFeedbackMs >= kFeedbackMs) {
    lastFeedbackMs = now;
    reportFeedback(now);
  }
  if (imuReady && now - lastImuMs >= kImuPeriodMs) {
    lastImuMs = now;
    reportImu();
  }
}
