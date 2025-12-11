/**
 * AHRS Module for ICM-20948 - Implementation
 * Madgwick 9DOF sensor fusion running on Teensy 4.1
 */

#include "AHRS_ICM20948.h"
#include "Config.h"

// Global variables
float ahrs_roll = 0.0f, ahrs_pitch = 0.0f, ahrs_yaw = 0.0f;
bool ahrs_updated = false;
bool ahrs_mag_valid = false;

// Quaternion
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// Timing
unsigned long lastAHRSUpdate = 0;
unsigned long lastMagRead = 0;

// Magnetometer cache
float cached_mx = 0, cached_my = 0, cached_mz = 0;

// Gyro calibration
float gx_offset = 0, gy_offset = 0, gz_offset = 0;
bool gyro_calibrated = false;

bool setupAHRS() {
    DEBUG_SERIAL.println("\n[AHRS] Initializing ICM-20948...");
    
    // Initialize I2C
    Wire.begin();
    Wire.setClock(400000); // 400kHz
    delay(100);
    
    // Check WHO_AM_I
    uint8_t whoami = readICMRegister(ICM_WHO_AM_I);
    DEBUG_SERIAL.print("  WHO_AM_I: 0x");
    DEBUG_SERIAL.println(whoami, HEX);
    
    if (whoami != 0xEA) {
        DEBUG_SERIAL.println("  ✗ ICM-20948 not found!");
        return false;
    }
    
    // Reset device
    writeICMRegister(ICM_PWR_MGMT_1, 0x80);
    delay(100);
    
    // Wake up and select best clock
    writeICMRegister(ICM_PWR_MGMT_1, 0x01);
    delay(30);
    
    // Enable all sensors
    writeICMRegister(ICM_PWR_MGMT_2, 0x00);
    delay(10);
    
    // Configure gyro: ±250 dps
    writeICMRegister(ICM_GYRO_CONFIG_1, 0x01);
    delay(10);
    
    // Configure accel: ±2g
    writeICMRegister(ICM_ACCEL_CONFIG, 0x01);
    delay(10);
    
    // Set sample rate for 100Hz
    writeICMRegister(ICM_ACCEL_SMPLRT_DIV_1, 0x0A);
    writeICMRegister(ICM_ACCEL_SMPLRT_DIV_2, 0x00);
    delay(10);
    
    DEBUG_SERIAL.println("  ✓ ICM-20948 initialized");
    
    // Enable I2C bypass mode for direct magnetometer access
    writeICMRegister(ICM_USER_CTRL, 0x00);  // Disable I2C master
    delay(10);
    writeICMRegister(ICM_INT_PIN_CFG, 0x02);  // Enable bypass
    delay(10);
    
    // Initialize magnetometer via bypass
    if (setupMagnetometer()) {
        DEBUG_SERIAL.println("  ✓ Magnetometer initialized (bypass mode)");
        ahrs_mag_valid = true;
    } else {
        DEBUG_SERIAL.println("  ⚠ Magnetometer init failed (6DOF mode)");
        ahrs_mag_valid = false;
    }
    
    // Calibrate gyro
    calibrateGyro();
    
    DEBUG_SERIAL.println("  ✓ AHRS ready @ 100Hz");
    return true;
}

void calibrateGyro() {
    DEBUG_SERIAL.print("  Calibrating gyro");
    
    const int samples = 300; // 3 seconds @ 100Hz
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    
    for (int i = 0; i < samples; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        if (readICMData(ax, ay, az, gx, gy, gz)) {
            sum_gx += gx;
            sum_gy += gy;
            sum_gz += gz;
        }
        
        if (i % 100 == 0) DEBUG_SERIAL.print(".");
        delay(10); // 100Hz
    }
    
    gx_offset = sum_gx / samples;
    gy_offset = sum_gy / samples;
    gz_offset = sum_gz / samples;
    gyro_calibrated = true;
    
    DEBUG_SERIAL.println(" ✓ DONE!");
    DEBUG_SERIAL.print("  Offsets: GX=");
    DEBUG_SERIAL.print(gx_offset, 1);
    DEBUG_SERIAL.print(", GY=");
    DEBUG_SERIAL.print(gy_offset, 1);
    DEBUG_SERIAL.print(", GZ=");
    DEBUG_SERIAL.println(gz_offset, 1);
}

void updateAHRS() {
    unsigned long now = micros();
    float dt = (now - lastAHRSUpdate) / 1000000.0f;
    
    if (dt < 0.001f) return; // Too soon
    
    lastAHRSUpdate = now;
    
    // Read IMU data
    int16_t ax, ay, az, gx, gy, gz;
    if (!readICMData(ax, ay, az, gx, gy, gz)) {
        ahrs_updated = false;
        return;
    }
    
    // Apply gyro calibration
    gx -= gx_offset;
    gy -= gy_offset;
    gz -= gz_offset;
    
    // Convert to physical units
    // Gyro: ±250 dps -> 131 LSB/(deg/s)
    float gx_dps = gx / 131.0f;
    float gy_dps = gy / 131.0f;
    float gz_dps = gz / 131.0f;
    
    // Convert to rad/s
    float gx_rad = gx_dps * DEG_TO_RAD;
    float gy_rad = gy_dps * DEG_TO_RAD;
    float gz_rad = gz_dps * DEG_TO_RAD;
    
    // Accel: ±2g -> 16384 LSB/g
    float ax_g = ax / 16384.0f;
    float ay_g = ay / 16384.0f;
    float az_g = az / 16384.0f;
    
    // Read magnetometer (max 20Hz)
    float mx = cached_mx, my = cached_my, mz = cached_mz;
    if (ahrs_mag_valid && (millis() - lastMagRead > MAG_UPDATE_RATE_MS)) {
        int16_t mx_raw, my_raw, mz_raw;
        if (readMagData(mx_raw, my_raw, mz_raw)) {
            // Convert to µT (0.15 µT/LSB for AK09916)
            cached_mx = mx_raw * 0.15f;
            cached_my = my_raw * 0.15f;
            cached_mz = mz_raw * 0.15f;
            mx = cached_mx;
            my = cached_my;
            mz = cached_mz;
            lastMagRead = millis();
        }
    }
    
    // Run Madgwick filter
    madgwickUpdate(gx_rad, gy_rad, gz_rad, ax_g, ay_g, az_g, mx, my, mz, dt);
    
    // Convert quaternion to Euler angles
    quaternionToEuler(q0, q1, q2, q3, ahrs_roll, ahrs_pitch, ahrs_yaw);
    
    ahrs_updated = true;
}

float invSqrt(float x) {
    float halfx = 0.5f * x;
    union {
        float f;
        uint32_t i;
    } conv = { .f = x };
    conv.i = 0x5f3759df - (conv.i >> 1);
    conv.f *= 1.5f - (halfx * conv.f * conv.f);
    conv.f *= 1.5f - (halfx * conv.f * conv.f);
    return conv.f;
}

void madgwickUpdate(float gx, float gy, float gz, float ax, float ay, float az, 
                    float mx, float my, float mz, float dt) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float hx, hy;
    float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz;
    float _2q0, _2q1, _2q2, _2q3, _2q0q2, _2q2q3, q0q0, q0q1, q0q2, q0q3;
    float q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;
    
    // Calculate gyro magnitude - reject mag during fast motion
    float gyroMagnitude = sqrtf(gx*gx + gy*gy + gz*gz);
    bool useMag = ahrs_mag_valid && (gyroMagnitude < MAG_REJECTION_THRESHOLD) && 
                  ((mx != 0.0f) || (my != 0.0f) || (mz != 0.0f));
    
    // Rate of change of quaternion from gyroscope
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
    
    // Compute feedback only if accelerometer measurement valid
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        // Normalize accelerometer measurement
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;
        
        if (useMag) {
            // Normalize magnetometer measurement
            recipNorm = invSqrt(mx * mx + my * my + mz * mz);
            mx *= recipNorm;
            my *= recipNorm;
            mz *= recipNorm;
            
            // Auxiliary variables to avoid repeated arithmetic
            _2q0 = 2.0f * q0;
            _2q1 = 2.0f * q1;
            _2q2 = 2.0f * q2;
            _2q3 = 2.0f * q3;
            _2q0q2 = 2.0f * q0 * q2;
            _2q2q3 = 2.0f * q2 * q3;
            q0q0 = q0 * q0;
            q0q1 = q0 * q1;
            q0q2 = q0 * q2;
            q0q3 = q0 * q3;
            q1q1 = q1 * q1;
            q1q2 = q1 * q2;
            q1q3 = q1 * q3;
            q2q2 = q2 * q2;
            q2q3 = q2 * q3;
            q3q3 = q3 * q3;
            
            // Reference direction of Earth's magnetic field
            _2q0mx = 2.0f * q0 * mx;
            _2q0my = 2.0f * q0 * my;
            _2q0mz = 2.0f * q0 * mz;
            _2q1mx = 2.0f * q1 * mx;
            
            hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + 
                 _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
            hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + 
                 my * q2q2 + _2q2 * mz * q3 - my * q3q3;
            
            _2bx = sqrtf(hx * hx + hy * hy);
            _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + 
                   _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
            _4bx = 2.0f * _2bx;
            _4bz = 2.0f * _2bz;
            
            // Gradient descent algorithm corrective step
            s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - 
                 _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + 
                 (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + 
                 _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
                 
            s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 
                 4.0f * q1 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + 
                 _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + 
                 (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + 
                 (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
                 
            s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 
                 4.0f * q2 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + 
                 (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + 
                 (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + 
                 (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
                 
            s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + 
                 (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + 
                 (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + 
                 _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
                 
        } else {
            // 6DOF mode (no magnetometer)
            _2q0 = 2.0f * q0;
            _2q1 = 2.0f * q1;
            _2q2 = 2.0f * q2;
            _2q3 = 2.0f * q3;
            
            q0q0 = q0 * q0;
            q1q1 = q1 * q1;
            q2q2 = q2 * q2;
            q3q3 = q3 * q3;
            
            s0 = 4.0f * q0 * q2q2 + _2q2 * ax + 4.0f * q0 * q1q1 - _2q1 * ay;
            s1 = 4.0f * q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - 
                 4.0f * q1 + 8.0f * q1 * q1q1 + 8.0f * q1 * q2q2 + 4.0f * q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + 4.0f * q2 * q3q3 - _2q3 * ay - 
                 4.0f * q2 + 8.0f * q2 * q1q1 + 8.0f * q2 * q2q2 + 4.0f * q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
        }
        
        // Normalize step magnitude
        recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm;
        s1 *= recipNorm;
        s2 *= recipNorm;
        s3 *= recipNorm;
        
        // Apply feedback step
        qDot1 -= AHRS_BETA * s0;
        qDot2 -= AHRS_BETA * s1;
        qDot3 -= AHRS_BETA * s2;
        qDot4 -= AHRS_BETA * s3;
    }
    
    // Integrate rate of change of quaternion
    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;
    
    // Normalize quaternion
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
}

void quaternionToEuler(float q0, float q1, float q2, float q3, 
                       float &roll, float &pitch, float &yaw) {
    // Roll (X-axis rotation)
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    roll = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;
    
    // Pitch (Y-axis rotation)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f)
        pitch = copysignf(90.0f, sinp); // Use 90 degrees if out of range
    else
        pitch = asinf(sinp) * RAD_TO_DEG;
    
    // Yaw (Z-axis rotation)
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    yaw = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG;
    
    // Normalize yaw to 0-360
    if (yaw < 0) yaw += 360.0f;
}

// I2C Helper Functions
uint8_t readICMRegister(uint8_t reg) {
    Wire.beginTransmission(ICM20948_ADDRESS);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)ICM20948_ADDRESS, (uint8_t)1);
    return Wire.read();
}

void writeICMRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(ICM20948_ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission(true);
}

bool readICMData(int16_t &ax, int16_t &ay, int16_t &az, 
                 int16_t &gx, int16_t &gy, int16_t &gz) {
    Wire.beginTransmission(ICM20948_ADDRESS);
    Wire.write(ICM_ACCEL_XOUT_H);
    Wire.endTransmission(false);
    
    if (Wire.requestFrom((uint8_t)ICM20948_ADDRESS, (uint8_t)12) != 12) {
        return false;
    }
    
    ax = (Wire.read() << 8) | Wire.read();
    ay = (Wire.read() << 8) | Wire.read();
    az = (Wire.read() << 8) | Wire.read();
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
    
    return true;
}

// Magnetometer Functions (I2C Bypass Mode)
bool setupMagnetometer() {
    DEBUG_SERIAL.println("  [MAG] Configuring AK09916 (bypass mode)...");
    
    // Check magnetometer WHO_AM_I via bypass
    Wire.beginTransmission(AK09916_ADDRESS);
    Wire.write(AK_WIA2);
    Wire.endTransmission(false);
    
    if (Wire.requestFrom(AK09916_ADDRESS, (uint8_t)1) != 1) {
        DEBUG_SERIAL.println("    ✗ Magnetometer not responding");
        return false;
    }
    
    uint8_t whoami = Wire.read();
    DEBUG_SERIAL.print("    AK09916 WHO_AM_I: 0x");
    DEBUG_SERIAL.println(whoami, HEX);
    
    if (whoami != 0x09) {
        DEBUG_SERIAL.println("    ✗ Wrong WHO_AM_I");
        return false;
    }
    
    // Reset magnetometer
    Wire.beginTransmission(AK09916_ADDRESS);
    Wire.write(AK_CNTL3);
    Wire.write(0x01);  // Soft reset
    Wire.endTransmission();
    delay(100);
    
    // Set continuous measurement mode 4 (100Hz)
    Wire.beginTransmission(AK09916_ADDRESS);
    Wire.write(AK_CNTL2);
    Wire.write(0x08);  // Mode 4: 100Hz
    Wire.endTransmission();
    delay(10);
    
    DEBUG_SERIAL.println("    ✓ AK09916 configured (100Hz continuous, bypass mode)");
    return true;
}

bool readMagData(int16_t &mx, int16_t &my, int16_t &mz) {
    // Read ST1 to check if data is ready
    Wire.beginTransmission(AK09916_ADDRESS);
    Wire.write(AK_ST1);
    Wire.endTransmission(false);
    
    if (Wire.requestFrom(AK09916_ADDRESS, (uint8_t)1) != 1) {
        return false;
    }
    
    uint8_t st1 = Wire.read();
    
    // Check if data is ready (bit 0 of ST1)
    if ((st1 & 0x01) == 0) {
        return false;  // Data not ready
    }
    
    // Read magnetometer data (8 bytes: HXL, HXH, HYL, HYH, HZL, HZH, ST2, dummy)
    Wire.beginTransmission(AK09916_ADDRESS);
    Wire.write(AK_HXL);
    Wire.endTransmission(false);
    
    if (Wire.requestFrom(AK09916_ADDRESS, (uint8_t)8) != 8) {
        return false;
    }
    
    // Read data (little endian)
    uint8_t hxl = Wire.read();
    uint8_t hxh = Wire.read();
    uint8_t hyl = Wire.read();
    uint8_t hyh = Wire.read();
    uint8_t hzl = Wire.read();
    uint8_t hzh = Wire.read();
    uint8_t st2 = Wire.read();
    Wire.read(); // dummy byte
    
    // Check for overflow (bit 3 of ST2)
    if (st2 & 0x08) {
        return false;  // Magnetic sensor overflow
    }
    
    // Extract magnetometer data (little endian)
    mx = (int16_t)((hxh << 8) | hxl);
    my = (int16_t)((hyh << 8) | hyl);
    mz = (int16_t)((hzh << 8) | hzl);
    
    return true;
}

// Bank selection helper
void selectBank(uint8_t bank) {
    Wire.beginTransmission(ICM20948_ADDRESS);
    Wire.write(ICM_REG_BANK_SEL);
    Wire.write(bank << 4);
    Wire.endTransmission(true);
    delayMicroseconds(100);
}
