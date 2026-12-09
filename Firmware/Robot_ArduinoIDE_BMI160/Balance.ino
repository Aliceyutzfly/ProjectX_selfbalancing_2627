// IMU sampling, PID correction and final motor output.
#include <Arduino.h>
#include <Wire.h>
#include "src/lib/PID/PID_v1.h"
#include "src/lib/DFRobot_BMI160/DFRobot_BMI160.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <math.h>
#include "robot_config.h"
#include "balance.h"

DFRobot_BMI160 bmi160;
constexpr float BMI160_GYRO_LSB_PER_DPS = 16.384f; // Library default is +/-2000 degrees/s.
constexpr float PITCH_FILTER_ALPHA = 0.98f;
constexpr uint8_t BMI160_GYRO_DATA_READY = 0x40; // STATUS.drdy_gyr
uint8_t imuAddress = BALANCE_IMU_ADDRESS;
double deadZone = DEFAULT_DEAD_ZONE_DEG;
double uprightAngle = DEFAULT_BALANCE_UPRIGHT_DEG;
double input = uprightAngle, output = 0, target = uprightAngle;
PID pid(&input, &output, &target, BALANCE_KP, BALANCE_KI, BALANCE_KD, DIRECT);
SemaphoreHandle_t stateMutex = nullptr;
void (*motorWriter)(int, int) = nullptr;
bool initialized = false, armed = false, angleValid = false;
volatile bool imuInterrupt = false;
double filteredPitch = 0.0;
uint32_t lastSample = 0;
unsigned goodSamples = 0;
int motorPWM = 0;
int baseLeft = 0, baseRight = 0, actualLeft = 0, actualRight = 0;
bool outputLimited = false;
uint32_t lastDriveUpdate = 0;
const char* message = "IMU not initialized";

// Interrupt means new data is available, not that the body crossed a tilt limit.
// Sensor reads and motor updates happen in the task, never inside this ISR.
void IRAM_ATTR dataReady() {
  imuInterrupt = true;
}

// Caller holds the controller mutex (or runs before task startup).
// Automatic mode reinitializes PID history when control resumes.
void resetPIDLocked() {
  pid.SetMode(MANUAL);
  output = 0;
  motorPWM = 0;
}

// Called with the mutex held. Faults latch motors OFF until an explicit re-arm.
void disarmLocked(const char* reason) {
  armed = false;
  target = uprightAngle;
  resetPIDLocked();
  baseLeft = baseRight = actualLeft = actualRight = 0;
  outputLimited = false;
  if (motorWriter)
    motorWriter(0, 0);
  message = reason;
}

void sensorFault(const char* reason) {
  angleValid = false;
  goodSamples = 0;
  if (armed)
    disarmLocked(reason);
  else
    message = reason;
}

bool readImuRegister(uint8_t address, uint8_t reg, uint8_t& value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size_t(1)) != 1)
    return false;
  value = static_cast<uint8_t>(Wire.read());
  return true;
}

bool bmi160Present(uint8_t address) {
  uint8_t chipId;
  return readImuRegister(address, BMI160_CHIP_ID_ADDR, chipId) && chipId == BMI160_CHIP_ID;
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Poll data-ready as a fallback when the interrupt edge is missed.
bool readAngle() {
  uint8_t status;
  if (!readImuRegister(imuAddress, BMI160_STATUS_ADDR, status)) {
    sensorFault("IMU read failed - motors off");
    return false;
  }
  if (!(status & BMI160_GYRO_DATA_READY))
    return false;

  int16_t sample[6];
  if (bmi160.getAccelGyroData(sample) != BMI160_OK) {
    sensorFault("IMU read failed - motors off");
    return false;
  }
  const double accelX = sample[3];
  const double accelY = sample[4];
  const double accelZ = sample[5];
  if (accelX == 0 && accelY == 0 && accelZ == 0) {
    sensorFault("Invalid IMU data - motors off");
    return false;
  }

  // The rotated mounting makes front-back tilt a rotation about sensor X.
  const double accelPitch = atan2(accelY, hypot(accelX, accelZ)) * (180.0 / PI);
  const double gyroX = sample[0] / BMI160_GYRO_LSB_PER_DPS;
  const uint32_t now = millis();
  const uint32_t elapsed = now - lastSample;
  if (!angleValid || elapsed > BALANCE_FRESH_SAMPLE_MS) {
    filteredPitch = accelPitch;
  } else {
    const double predictedPitch = filteredPitch + gyroX * (elapsed / 1000.0);
    filteredPitch = PITCH_FILTER_ALPHA * predictedPitch + (1.0 - PITCH_FILTER_ALPHA) * accelPitch;
  }
  const double measured = 180.0 - filteredPitch;
  if (!isfinite(measured)) {
    sensorFault("Invalid angle - motors off");
    return false;
  }
  if (elapsed > BALANCE_FRESH_SAMPLE_MS)
    goodSamples = 0;
  input = measured;
  lastSample = now;
  angleValid = true;
  if (goodSamples < BALANCE_REQUIRED_SAMPLES)
    ++goodSamples;
  return true;
}

// Angle dead zone affects only attitude correction, never base driving.
void updateAttitudeCorrection() {
  target = uprightAngle;
  if (fabs(input - target) <= deadZone) {
    resetPIDLocked();
    return;
  }
  pid.SetMode(AUTOMATIC);
  if (pid.Compute()) {
    motorPWM =
        constrain(int(lround(output * BALANCE_OUTPUT_SIGN)), -ATTITUDE_MAX_PWM, ATTITUDE_MAX_PWM);
  }
}

// Mix first, saturate second, then suppress small final wheel outputs.
// Output-limited telemetry reports saturation; wheel telemetry includes filtering.
void writeMixedMotorOutputs() {
  const int mixedLeft = baseLeft + motorPWM;
  const int mixedRight = baseRight + motorPWM;
  actualLeft = constrain(mixedLeft, -BALANCE_MAX_PWM, BALANCE_MAX_PWM);
  actualRight = constrain(mixedRight, -BALANCE_MAX_PWM, BALANCE_MAX_PWM);
  outputLimited = actualLeft != mixedLeft || actualRight != mixedRight;
  if (abs(actualLeft) < MOTOR_PWM_DEAD_ZONE)
    actualLeft = 0;
  if (abs(actualRight) < MOTOR_PWM_DEAD_ZONE)
    actualRight = 0;
  motorWriter(actualLeft, actualRight);
}

// Called only for a fresh IMU sample while the controller is enabled.
void updateBalance(uint32_t now) {
  if (now - lastDriveUpdate > CONTROL_TIMEOUT_MS) {
    disarmLocked("Drive updates timed out - motors off");
    return;
  }
  updateAttitudeCorrection();
  writeMixedMotorOutputs();
  message = "Drive plus attitude correction";
}

// One periodic task keeps balancing independent of HTTP and WebSocket waits.
// The mutex serializes published requests, settings, and emergency shutdown.
void balanceTask(void*) {
  TickType_t wakeTime = xTaskGetTickCount();
  uint32_t lastRun = millis(), lastPoll = 0;
  for (;;) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    const uint32_t now = millis();
    if (armed && now - lastRun > BALANCE_MAX_LOOP_GAP_MS)
      disarmLocked("Control loop delayed - motors off");
    lastRun = now;
    const bool signaled = imuInterrupt;
    imuInterrupt = false;
    // Poll as a fallback if an interrupt edge was missed. No busy waiting.
    bool fresh = false;
    if (signaled || now - lastPoll >= BALANCE_PERIOD_MS) {
      lastPoll = now;
      fresh = readAngle();
    }
    const uint32_t afterRead = millis();
    if (armed && afterRead - now > BALANCE_MAX_LOOP_GAP_MS) {
      disarmLocked("Sensor read delayed - motors off");
    }
    if (afterRead - lastSample > BALANCE_IMU_TIMEOUT_MS) {
      sensorFault("IMU timeout - motors off");
    } else if (armed && fresh)
      updateBalance(afterRead);
    xSemaphoreGive(stateMutex);
    vTaskDelayUntil(&wakeTime, pdMS_TO_TICKS(BALANCE_PERIOD_MS));
  }
}

bool balanceBegin(void (*writeMotors)(int, int)) {
  motorWriter = writeMotors;
  motorWriter(0, 0);
  stateMutex = xSemaphoreCreateMutex();
  if (!stateMutex) {
    message = "Balance memory allocation failed";
    return false;
  }
  if (!Wire.begin(MPU_SDA, MPU_SCL, BALANCE_I2C_HZ)) {
    message = "BMI160 I2C bus initialization failed";
    return false;
  }
  Wire.setTimeOut(BALANCE_I2C_TIMEOUT_MS);
  delay(50); // Allow the module to finish powering up before checking its chip ID.
  if (!bmi160Present(imuAddress)) {
    imuAddress = imuAddress == 0x69 ? 0x68 : 0x69;
    if (!bmi160Present(imuAddress)) {
      message = "BMI160 not detected at 0x68 or 0x69 - check power and SDA/SCL";
      return false;
    }
  }
  if (bmi160.I2cInit(imuAddress) != BMI160_OK) {
    message = "BMI160 detected but initialization failed";
    return false;
  }
  // INT1 is an active-high, push-pull data-ready output connected to D6.
  if (!writeImuRegister(BMI160_INT_OUT_CTRL_ADDR,
                        BMI160_INT1_OUTPUT_EN_MASK | BMI160_INT1_OUTPUT_TYPE_MASK) ||
      !writeImuRegister(BMI160_INT_MAP_1_ADDR, BMI160_INT1_DATA_READY_MASK) ||
      !writeImuRegister(BMI160_INT_ENABLE_1_ADDR, BMI160_DATA_RDY_INT_EN_MASK)) {
    message = "BMI160 interrupt configuration failed";
    return false;
  }
  pid.SetSampleTime(BALANCE_PERIOD_MS);
  pid.SetOutputLimits(-ATTITUDE_MAX_PWM, ATTITUDE_MAX_PWM);
  pid.SetMode(MANUAL);
  pinMode(MPU_INT, INPUT);
  attachInterrupt(digitalPinToInterrupt(MPU_INT), dataReady, RISING);
  initialized = true;
  lastSample = millis(); // Give the first sample a full freshness interval.
  message = "Ready - drive plus attitude correction";
  if (xTaskCreate(balanceTask, "balance", BALANCE_TASK_STACK_BYTES, nullptr, BALANCE_TASK_PRIORITY,
                  nullptr) != pdPASS) {
    initialized = false;
    detachInterrupt(digitalPinToInterrupt(MPU_INT));
    writeImuRegister(BMI160_INT_ENABLE_1_ADDR, 0);
    message = "Could not start balance task";
    return false;
  }
  return true;
}

bool balanceArm() {
  if (!stateMutex)
    return false;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool accepted = false;
  if (!initialized) { /* Preserve the initialization failure message. */
  } else if (!angleValid || goodSamples < BALANCE_REQUIRED_SAMPLES ||
             millis() - lastSample > BALANCE_FRESH_SAMPLE_MS)
    message = "Wait for fresh IMU readings, then press STOP";
  else if (armed) {
    accepted = true;
  } else {
    target = uprightAngle;
    resetPIDLocked();
    pid.SetMode(AUTOMATIC); // Reset accumulated correction on every explicit arm.
    lastDriveUpdate = millis();
    armed = true;
    message = "Drive plus attitude correction";
    accepted = true;
  }
  xSemaphoreGive(stateMutex);
  return accepted;
}

void balanceDisarm() {
  if (!stateMutex) {
    if (motorWriter)
      motorWriter(0, 0);
    return;
  }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  disarmLocked(initialized ? "Controller off - motors stopped" : message);
  xSemaphoreGive(stateMutex);
}

BalanceStatus balanceStatus() {
  if (stateMutex)
    xSemaphoreTake(stateMutex, portMAX_DELAY);
  BalanceStatus state{initialized && angleValid && goodSamples >= BALANCE_REQUIRED_SAMPLES &&
                          millis() - lastSample <= BALANCE_FRESH_SAMPLE_MS,
                      armed,
                      angleValid,
                      input,
                      target,
                      motorPWM,
                      message,
                      baseLeft,
                      baseRight,
                      actualLeft,
                      actualRight,
                      outputLimited,
                      pid.GetKp(),
                      pid.GetKi(),
                      pid.GetKd(),
                      deadZone};
  if (stateMutex)
    xSemaphoreGive(stateMutex);
  return state;
}

// Publishing a request never writes a motor or enables the controller.
void balanceSetDrive(int left, int right) {
  if (!stateMutex)
    return;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  baseLeft = constrain(left, -BALANCE_MAX_PWM, BALANCE_MAX_PWM);
  baseRight = constrain(right, -BALANCE_MAX_PWM, BALANCE_MAX_PWM);
  lastDriveUpdate = millis();
  xSemaphoreGive(stateMutex);
}

bool balanceSetUpright(double degrees) {
  if (!isfinite(degrees) || degrees < MIN_UPRIGHT_DEG || degrees > MAX_UPRIGHT_DEG)
    return false;
  if (stateMutex)
    xSemaphoreTake(stateMutex, portMAX_DELAY);
  const bool accepted = !armed;
  if (accepted) {
    uprightAngle = target = degrees;
    resetPIDLocked();
  }
  if (stateMutex)
    xSemaphoreGive(stateMutex);
  return accepted;
}

bool balanceValidTunings(double kp, double ki, double kd) {
  return isfinite(kp) && isfinite(ki) && isfinite(kd) && kp >= 0 && kp <= PID_MAX_KP && ki >= 0 &&
         ki <= PID_MAX_KI && kd >= 0 && kd <= PID_MAX_KD;
}

bool balanceSetTunings(double kp, double ki, double kd) {
  if (!balanceValidTunings(kp, ki, kd))
    return false;
  if (stateMutex)
    xSemaphoreTake(stateMutex, portMAX_DELAY);
  const bool accepted = !armed;
  if (accepted) {
    resetPIDLocked();
    pid.SetTunings(kp, ki, kd);
  }
  if (stateMutex)
    xSemaphoreGive(stateMutex);
  return accepted;
}

bool balanceSetDeadZone(double degrees) {
  if (!isfinite(degrees) || degrees < 0 || degrees > MAX_DEAD_ZONE_DEG)
    return false;
  if (stateMutex)
    xSemaphoreTake(stateMutex, portMAX_DELAY);
  const bool accepted = !armed;
  if (accepted) {
    deadZone = degrees;
    resetPIDLocked();
  }
  if (stateMutex)
    xSemaphoreGive(stateMutex);
  return accepted;
}
