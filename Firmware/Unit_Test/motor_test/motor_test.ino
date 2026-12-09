#include <Arduino.h>

// Motor wiring (DRV8833)
constexpr int MOTOR_IN1 = D0; // AIN1
constexpr int MOTOR_IN2 = D1; // AIN2
constexpr int MOTOR_IN3 = D2; // BIN1
constexpr int MOTOR_IN4 = D3; // BIN2

// Polarity & PWM settings from config
constexpr bool INVERT_LEFT = true;
constexpr bool INVERT_RIGHT = true;
constexpr int MAX_PWM = 255;
constexpr int TEST_PWM = 180;
constexpr uint32_t STEP_DURATION_MS = 1500;
constexpr uint32_t PAUSE_DURATION_MS = 800;

void setMotorRaw(int pinA, int pinB, int pwm) {
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  int mag = abs(pwm);

  if (mag == 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  } else if (pwm > 0) {
    analogWrite(pinA, mag);
    analogWrite(pinB, 0);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, mag);
  }
}

void setLeftMotor(int speed) {
  setMotorRaw(MOTOR_IN1, MOTOR_IN2, INVERT_LEFT ? -speed : speed);
}

void setRightMotor(int speed) {
  setMotorRaw(MOTOR_IN3, MOTOR_IN4, INVERT_RIGHT ? -speed : speed);
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

void runStep(const char* label, int leftSpeed, int rightSpeed, uint32_t holdMs) {
  Serial.println(label);
  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);
  delay(holdMs);
  stopMotors();
  delay(PAUSE_DURATION_MS);
}

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_IN3, OUTPUT);
  pinMode(MOTOR_IN4, OUTPUT);
  stopMotors();
}

void loop() {
  runStep("LEFT forward", TEST_PWM, 0, STEP_DURATION_MS);
  runStep("LEFT reverse", -TEST_PWM, 0, STEP_DURATION_MS);
  runStep("RIGHT forward", 0, TEST_PWM, STEP_DURATION_MS);
  runStep("RIGHT reverse", 0, -TEST_PWM, STEP_DURATION_MS);
  runStep("BOTH forward", TEST_PWM, TEST_PWM, STEP_DURATION_MS);
  runStep("BOTH reverse", -TEST_PWM, -TEST_PWM, STEP_DURATION_MS);
}