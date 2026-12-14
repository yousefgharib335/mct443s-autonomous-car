#include <Arduino.h>
#include <driver/gpio.h>
#include <stdio.h>
#include <string.h>

// GPIO numbers on the ESP32-WROOM-32. GPIO16 and GPIO17 remain reserved for the IMU.
constexpr uint8_t kLeftEnablePin = 21;    // ENA (PWM)
constexpr uint8_t kLeftIn1Pin = 26;       // IN1
constexpr uint8_t kLeftIn2Pin = 27;       // IN2
constexpr uint8_t kLeftEncoderAPin = 32;
constexpr uint8_t kLeftEncoderBPin = 33;

constexpr uint8_t kRightEnablePin = 22;   // ENB (PWM)
constexpr uint8_t kRightIn3Pin = 18;      // IN3
constexpr uint8_t kRightIn4Pin = 19;      // IN4
constexpr uint8_t kRightEncoderAPin = 34;
constexpr uint8_t kRightEncoderBPin = 35;

constexpr uint32_t kPwmHz = 10000;
constexpr uint8_t kPwmBits = 8;
constexpr uint32_t kTestDuty = 64;  // 25% of the 8-bit PWM range.
constexpr uint32_t kTestDurationMs = 1000;
constexpr uint32_t kReportPeriodMs = 100;

struct Motor {
  uint8_t enable, in1, in2, encoderA, encoderB;
  uint8_t previousState = 0;
  int64_t ticks = 0;
  bool pwmReady = false;
};

Motor left{kLeftEnablePin, kLeftIn1Pin, kLeftIn2Pin, kLeftEncoderAPin, kLeftEncoderBPin};
Motor right{kRightEnablePin, kRightIn3Pin, kRightIn4Pin, kRightEncoderAPin, kRightEncoderBPin};
portMUX_TYPE encoderLock = portMUX_INITIALIZER_UNLOCKED;

// Quadrature sequence 00 -> 01 -> 11 -> 10 -> 00.
DRAM_ATTR static const int8_t kStep[16] = {
   0,  1, -1,  0, -1,  0,  0,  1,
   1,  0,  0, -1,  0, -1,  1,  0
};

bool testRunning = false;
uint32_t testStartMs = 0;
uint32_t lastReportMs = 0;

uint8_t IRAM_ATTR readEncoder(const Motor &motor) {
  return (gpio_get_level(static_cast<gpio_num_t>(motor.encoderA)) << 1)
         | gpio_get_level(static_cast<gpio_num_t>(motor.encoderB));
}

void IRAM_ATTR encoderEdge(void *argument) {
  Motor &motor = *static_cast<Motor *>(argument);
  portENTER_CRITICAL_ISR(&encoderLock);
  const uint8_t state = readEncoder(motor);
  motor.ticks += kStep[(motor.previousState << 2) | state];
  motor.previousState = state;
  portEXIT_CRITICAL_ISR(&encoderLock);
}

void beginMotor(Motor &motor) {
  for (uint8_t pin : {motor.enable, motor.in1, motor.in2}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  motor.pwmReady = ledcAttach(motor.enable, kPwmHz, kPwmBits);

  pinMode(motor.encoderA, INPUT);
  pinMode(motor.encoderB, INPUT);
  motor.previousState = readEncoder(motor);
  attachInterruptArg(motor.encoderA, encoderEdge, &motor, CHANGE);
  attachInterruptArg(motor.encoderB, encoderEdge, &motor, CHANGE);
}

void stopMotor(const Motor &motor) {
  if (motor.pwmReady) {
    ledcWrite(motor.enable, 0);
  }
  digitalWrite(motor.in1, LOW);
  digitalWrite(motor.in2, LOW);
}

void stopMotors() {
  stopMotor(left);
  stopMotor(right);
  testRunning = false;
}

void runMotor(const Motor &motor) {
  digitalWrite(motor.in1, HIGH);
  digitalWrite(motor.in2, LOW);
  ledcWrite(motor.enable, kTestDuty);
}

void reportStatus(const char *status) {
  if (Serial.availableForWrite() >= static_cast<int>(strlen(status) + 2)) {
    Serial.println(status);
  }
}

void handleCommand(const char *command) {
  if (strcmp(command, "STOP") == 0) {
    stopMotors();
    reportStatus("STOPPED");
    return;
  }

  const bool both = strcmp(command, "BOTH") == 0;
  const bool runLeft = both || strcmp(command, "LEFT") == 0;
  const bool runRight = both || strcmp(command, "RIGHT") == 0;
  if (!runLeft && !runRight) {
    stopMotors();
    reportStatus("ERR,COMMAND");
    return;
  }
  if (!left.pwmReady || !right.pwmReady) {
    reportStatus("ERR,PWM");
    return;
  }
  if (testRunning) {
    reportStatus("ERR,BUSY");
    return;
  }

  testStartMs = millis();
  testRunning = true;
  if (runLeft) runMotor(left);
  if (runRight) runMotor(right);
  reportStatus("RUNNING");
}

void readCommands() {
  static char command[8];
  static size_t length = 0;
  static bool discardLine = false;

  // Limit serial work per loop so the motor timeout remains responsive.
  for (int i = 0; i < 32 && Serial.available(); ++i) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      if (!discardLine && length != 0) {
        command[length] = '\0';
        handleCommand(command);
      }
      length = 0;
      discardLine = false;
    } else if (c != '\r' && !discardLine) {
      if (length == sizeof(command) - 1 || c == '\0') {
        stopMotors();
        discardLine = true;
        reportStatus("ERR,COMMAND");
      } else {
        command[length++] = c;
      }
    }
  }
}

void reportEncoders(uint32_t now) {
  portENTER_CRITICAL(&encoderLock);
  const int64_t leftTicks = left.ticks;
  const int64_t rightTicks = right.ticks;
  portEXIT_CRITICAL(&encoderLock);

  char message[64];
  const int length = snprintf(message, sizeof(message), "E,%lu,%lld,%lld\n",
                              static_cast<unsigned long>(now),
                              static_cast<long long>(leftTicks),
                              static_cast<long long>(rightTicks));
  if (length > 0 && static_cast<size_t>(length) < sizeof(message)
      && Serial.availableForWrite() >= length) {
    Serial.write(reinterpret_cast<const uint8_t *>(message), length);
  }
}

void setup() {
  Serial.begin(115200);
  beginMotor(left);
  beginMotor(right);
  stopMotors();
  reportStatus(left.pwmReady && right.pwmReady ? "READY" : "ERR,PWM");
}

void loop() {
  const uint32_t now = millis();
  if (testRunning && now - testStartMs >= kTestDurationMs) {
    stopMotors();
    reportStatus("DONE");
  }
  readCommands();
  if (now - lastReportMs >= kReportPeriodMs) {
    lastReportMs = now;
    reportEncoders(now);
  }
}
