#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Ultrasonic sensor wiring (HC-SR04)
constexpr int PIN_TRIG = D10; // GPIO10
constexpr int PIN_ECHO = D7;  // GPIO20 (level-shifted to 3.3 V)

constexpr uint32_t SENSOR_INTERVAL_MS = 80;
constexpr uint32_t ECHO_TIMEOUT_US = 25000;
constexpr uint32_t TRIGGER_LOW_US = 2;
constexpr uint32_t TRIGGER_HIGH_US = 10;
constexpr float SOUND_SPEED_CM_PER_US = 0.0343f;
constexpr float SENSOR_MIN_CM = 2.0f;
constexpr float SENSOR_MAX_CM = 400.0f;

// IMU wiring & settings (MPU6050)
constexpr int MPU_SDA = D4; // GPIO6
constexpr int MPU_SCL = D5; // GPIO7
constexpr int MPU_INT = D6; // GPIO21
constexpr uint8_t BALANCE_IMU_ADDRESS = 0x69;
constexpr uint32_t BALANCE_I2C_HZ = 400000;
constexpr uint16_t BALANCE_I2C_TIMEOUT_MS = 5;

constexpr int BALANCE_GYRO_X_OFFSET = -479;
constexpr int BALANCE_GYRO_Y_OFFSET = 84;
constexpr int BALANCE_GYRO_Z_OFFSET = 15;
constexpr int BALANCE_ACCEL_Z_OFFSET = 1638;

constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t REPORT_INTERVAL_MS = 250;

bool imuReady = false;
uint32_t lastUltrasonicMs = 0;
uint32_t lastReportMs = 0;
float latestDistanceCm = -1.0f;

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(BALANCE_IMU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

bool initImu() {
  Wire.begin(MPU_SDA, MPU_SCL, BALANCE_I2C_HZ);
#if defined(ARDUINO_ARCH_ESP32)
  Wire.setTimeOut(BALANCE_I2C_TIMEOUT_MS);
#endif
  pinMode(MPU_INT, INPUT);

  Wire.beginTransmission(BALANCE_IMU_ADDRESS);
  if (Wire.endTransmission(true) != 0) {
    return false;
  }
  return writeImuRegister(REG_PWR_MGMT_1, 0x00); // Wake MPU6050
}

bool readImuRaw(int16_t& ax, int16_t& ay, int16_t& az,
                int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(BALANCE_IMU_ADDRESS);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t bytesToRead = 14;
  size_t received = Wire.requestFrom(BALANCE_IMU_ADDRESS, bytesToRead, true);
  if (received != bytesToRead) {
    return false;
  }

  ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  (void)Wire.read(); // TEMP_OUT_H
  (void)Wire.read(); // TEMP_OUT_L
  gx = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  gy = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  gz = static_cast<int16_t>((Wire.read() << 8) | Wire.read());

  az = static_cast<int16_t>(az - BALANCE_ACCEL_Z_OFFSET);
  gx = static_cast<int16_t>(gx - BALANCE_GYRO_X_OFFSET);
  gy = static_cast<int16_t>(gy - BALANCE_GYRO_Y_OFFSET);
  gz = static_cast<int16_t>(gz - BALANCE_GYRO_Z_OFFSET);
  return true;
}

float readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(TRIGGER_LOW_US);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(TRIGGER_HIGH_US);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long durationUs = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (durationUs == 0) {
    return -1.0f;
  }

  float distanceCm = (durationUs * 0.5f) * SOUND_SPEED_CM_PER_US;
  if (distanceCm < SENSOR_MIN_CM || distanceCm > SENSOR_MAX_CM) {
    return -1.0f;
  }
  return distanceCm;
}

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  imuReady = initImu();
  Serial.println(imuReady ? "MPU6050 ready" : "MPU6050 not detected");
}

void loop() {
  uint32_t now = millis();

  if (now - lastUltrasonicMs >= SENSOR_INTERVAL_MS) {
    lastUltrasonicMs = now;
    latestDistanceCm = readUltrasonicCm();
  }

  if (now - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = now;

    if (latestDistanceCm < 0.0f) {
      Serial.print("Dist: out_of_range/timeout");
    } else {
      Serial.print("Dist: ");
      Serial.print(latestDistanceCm, 1);
      Serial.print(" cm");
    }

    int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    if (imuReady && readImuRaw(ax, ay, az, gx, gy, gz)) {
      double pitchDeg = atan2(static_cast<double>(ax),
                              sqrt(static_cast<double>(ay) * ay +
                                   static_cast<double>(az) * az)) *
                        180.0 / PI;
      double angle180 = pitchDeg + 180.0;

      Serial.print(" | Angle180: ");
      Serial.print(angle180, 1);
      Serial.print(" deg | Accel[X,Y,Z]: ");
      Serial.print(ax);
      Serial.print(",");
      Serial.print(ay);
      Serial.print(",");
      Serial.print(az);
      Serial.print(" | Gyro[X,Y,Z]: ");
      Serial.print(gx);
      Serial.print(",");
      Serial.print(gy);
      Serial.print(",");
      Serial.print(gz);
      Serial.print(" | INT: ");
      Serial.println(digitalRead(MPU_INT));
    } else {
      Serial.println(" | IMU: read_error");
    }
  }
}