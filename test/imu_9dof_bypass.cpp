#include <Arduino.h>
#include <Wire.h>

// ICM-20948 I2C address
#define ICM_ADDR 0x69

// AK09916 (Magnetometer) I2C address
#define MAG_ADDR 0x0C

// ICM-20948 Registers
#define REG_BANK_SEL      0x7F
#define WHO_AM_I          0x00
#define PWR_MGMT_1        0x06
#define INT_PIN_CFG       0x0F
#define USER_CTRL         0x03
#define ACCEL_XOUT_H      0x2D
#define GYRO_XOUT_H       0x33

// AK09916 Registers
#define MAG_WIA2          0x01
#define MAG_ST1           0x10
#define MAG_HXL           0x11
#define MAG_CNTL2         0x31
#define MAG_CNTL3         0x32

void selectBank(uint8_t bank) {
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(REG_BANK_SEL);
  Wire.write(bank << 4);
  Wire.endTransmission();
}

void writeRegister(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

void readRegisters(uint8_t addr, uint8_t reg, uint8_t* buffer, uint8_t count) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, count);
  for (uint8_t i = 0; i < count; i++) {
    buffer[i] = Wire.read();
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  delay(1000);

  Wire.begin();
  Wire.setClock(400000);

  Serial.println("\n╔════════════════════════════════════════════════════════╗");
  Serial.println("║   ICM-20948 9DOF Test (I2C Bypass Mode)              ║");
  Serial.println("╚════════════════════════════════════════════════════════╝\n");

  // === Step 1: Initialize ICM-20948 ===
  selectBank(0);
  
  // Wake up ICM-20948
  writeRegister(ICM_ADDR, PWR_MGMT_1, 0x01);
  delay(100);

  // Disable I2C master, enable bypass
  writeRegister(ICM_ADDR, USER_CTRL, 0x00);
  delay(10);
  writeRegister(ICM_ADDR, INT_PIN_CFG, 0x02);
  delay(10);

  uint8_t whoAmI = readRegister(ICM_ADDR, WHO_AM_I);
  Serial.print("ICM-20948 WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);
  
  if (whoAmI != 0xEA) {
    Serial.println("❌ ICM-20948 not found!");
    while (1);
  }

  // === Step 2: Initialize Magnetometer (via bypass) ===
  delay(100);
  
  uint8_t magWhoAmI = readRegister(MAG_ADDR, MAG_WIA2);
  Serial.print("AK09916 WHO_AM_I: 0x");
  Serial.println(magWhoAmI, HEX);
  
  if (magWhoAmI != 0x09) {
    Serial.println("❌ AK09916 not found!");
    while (1);
  }

  // Reset magnetometer
  writeRegister(MAG_ADDR, MAG_CNTL3, 0x01);
  delay(100);

  // Set continuous measurement mode 4 (100Hz)
  writeRegister(MAG_ADDR, MAG_CNTL2, 0x08);
  delay(10);

  Serial.println("✓ All sensors initialized!\n");
  Serial.println("     ax       ay       az       gx       gy       gz       mx       my       mz");
  Serial.println("  -------  -------  -------  -------  -------  -------  -------  -------  -------\n");

  delay(1000);
}

void loop() {
  // === Read Accel & Gyro from ICM-20948 ===
  selectBank(0);
  
  uint8_t rawData[12];
  readRegisters(ICM_ADDR, ACCEL_XOUT_H, rawData, 6);
  
  int16_t ax_raw = (rawData[0] << 8) | rawData[1];
  int16_t ay_raw = (rawData[2] << 8) | rawData[3];
  int16_t az_raw = (rawData[4] << 8) | rawData[5];
  
  readRegisters(ICM_ADDR, GYRO_XOUT_H, rawData, 6);
  
  int16_t gx_raw = (rawData[0] << 8) | rawData[1];
  int16_t gy_raw = (rawData[2] << 8) | rawData[3];
  int16_t gz_raw = (rawData[4] << 8) | rawData[5];
  
  // Convert to physical units
  float ax = ax_raw / 16384.0;  // ±2g range
  float ay = ay_raw / 16384.0;
  float az = az_raw / 16384.0;
  
  float gx = gx_raw / 131.0;  // ±250 dps range
  float gy = gy_raw / 131.0;
  float gz = gz_raw / 131.0;

  // === Read Magnetometer from AK09916 ===
  uint8_t st1 = readRegister(MAG_ADDR, MAG_ST1);
  
  float mx = 0, my = 0, mz = 0;
  
  if (st1 & 0x01) {  // Data ready
    uint8_t magData[9];
    readRegisters(MAG_ADDR, MAG_HXL, magData, 9);
    
    int16_t mx_raw = (magData[1] << 8) | magData[0];
    int16_t my_raw = (magData[3] << 8) | magData[2];
    int16_t mz_raw = (magData[5] << 8) | magData[4];
    
    // Convert to µT (0.15 µT/LSB)
    mx = mx_raw * 0.15;
    my = my_raw * 0.15;
    mz = mz_raw * 0.15;
  }

  // === Print all 9 axes ===
  char buf[100];
  sprintf(buf, "%7.3f  %7.3f  %7.3f  %7.1f  %7.1f  %7.1f  %7.1f  %7.1f  %7.1f",
          ax, ay, az, gx, gy, gz, mx, my, mz);
  Serial.println(buf);

  delay(100);  // 10Hz update rate
}
