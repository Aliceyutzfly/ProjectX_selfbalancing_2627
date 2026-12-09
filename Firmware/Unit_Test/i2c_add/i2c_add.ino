#include <Arduino.h>
#include <Wire.h>

constexpr int MPU_SDA = D4; // GPIO6
constexpr int MPU_SCL = D5; // GPIO7

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(MPU_SDA, MPU_SCL, 100000); // Start at 100 kHz for bring-up
  Serial.println("Scanning I2C...");
}

void loop() {
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission(true) == 0) {
      Serial.print("Found device at 0x");
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("No I2C devices found - check 3V3, GND, SDA (D4), SCL (D5)");
  }
  delay(1500);
}