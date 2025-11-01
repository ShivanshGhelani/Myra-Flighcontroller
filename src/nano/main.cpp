/**
 * @file madgwick_main.cpp
 * @brief Arduino Nano 33 BLE Sense Rev2 + Madgwick AHRS
 * @date 2025-11-01
 * 
 * Simple, proven 9DOF AHRS using Madgwick filter
 * - Direct quaternion computation (no complex settings)
 * - 100Hz output for drone FC
 * - Proper 360° yaw tracking
 * - I2C master mode: Continuously sends AHRS data to Teensy @ 100Hz
 */

#include <Arduino.h>
#include <Arduino_BMI270_BMM150.h>
#include <Arduino_LPS22HB.h>
#include <Arduino_HS300x.h>
#include <Wire.h>

// Configuration
#define SAMPLE_RATE 100.0f     // Hz
#define OUTPUT_RATE 100        // Hz
#define BETA 0.3f              // Madgwick filter gain (increased for faster convergence)

// Magnetometer rejection thresholds
#define MAG_REJECTION_THRESHOLD 1.5f  // Reject mag if gyro rate > 1.5 rad/s
#define MAG_UPDATE_RATE_MS 50         // Update mag at 20Hz max

// Quaternion
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// Current AHRS values (for I2C transmission)
float current_roll = 0.0f;
float current_pitch = 0.0f;
float current_yaw = 0.0f;

// Timing
unsigned long lastUpdate = 0;
unsigned long lastOutput = 0;
unsigned long lastMagRead = 0;

// Magnetometer cache
float cached_mx = 0, cached_my = 0, cached_mz = 0;
bool mag_available = false;

// Calibration
bool calibrated = false;
int calibSamples = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

// Fast inverse square root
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

// Madgwick AHRS update (9DOF with magnetometer, 6DOF during fast motion)
void MadgwickUpdate(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz, float dt) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float hx, hy;
  float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz, _2q0, _2q1, _2q2, _2q3, _2q0q2, _2q2q3;
  float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

  // Calculate gyro magnitude - reject mag during fast motion
  float gyroMagnitude = sqrtf(gx*gx + gy*gy + gz*gz);
  bool useMag = (gyroMagnitude < MAG_REJECTION_THRESHOLD) && ((mx != 0.0f) || (my != 0.0f) || (mz != 0.0f));

  // Use 6DOF if magnetometer rejected or invalid
  if (!useMag) {
    // Simplified 6DOF version (no mag)
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    s0 = 4.0f * q0 * q2q2 + _2q2 * ax + 4.0f * q0 * q1q1 - _2q1 * ay;
    s1 = 4.0f * q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - 4.0f * q1 + 8.0f * q1 * q1q1 + 8.0f * q1 * q2q2 + 4.0f * q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + 4.0f * q2 * q3q3 - _2q3 * ay - 4.0f * q2 + 8.0f * q2 * q1q1 + 8.0f * q2 * q2q2 + 4.0f * q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - BETA * s0;
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy) - BETA * s1;
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx) - BETA * s2;
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx) - BETA * s3;
  } else {
    // Full 9DOF with magnetometer
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    recipNorm = invSqrt(mx * mx + my * my + mz * mz);
    mx *= recipNorm;
    my *= recipNorm;
    mz *= recipNorm;

    _2q0mx = 2.0f * q0 * mx;
    _2q0my = 2.0f * q0 * my;
    _2q0mz = 2.0f * q0 * mz;
    _2q1mx = 2.0f * q1 * mx;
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

    hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
    _2bx = sqrtf(hx * hx + hy * hy);
    _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
    _4bx = 2.0f * _2bx;
    _4bz = 2.0f * _2bz;

    s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - BETA * s0;
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy) - BETA * s1;
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx) - BETA * s2;
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx) - BETA * s3;
  }

  // Integrate quaternion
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

// Convert quaternion to Euler angles
void getEulerAngles(float *roll, float *pitch, float *yaw) {
  *roll = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2) * 57.29578f;
  *pitch = asinf(-2.0f * (q1*q3 - q0*q2)) * 57.29578f;
  *yaw = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3) * 57.29578f + 180.0f;
  
  // Wrap yaw to 0-360°
  if (*yaw < 0) *yaw += 360.0f;
  if (*yaw >= 360.0f) *yaw -= 360.0f;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) delay(10);

  Serial.println("\n\n╔════════════════════════════════════════════════════╗");
  Serial.println("║    Madgwick AHRS - Arduino Nano 33 BLE Sense     ║");
  Serial.println("║    100Hz Output for Drone Flight Controller      ║");
  Serial.println("╚════════════════════════════════════════════════════╝\n");

  // Initialize sensors with delays
  Serial.print("• Barometer... ");
  delay(100);
  if (!BARO.begin()) {
    Serial.println("FAILED (continuing)");
  } else {
    Serial.println("OK");
  }

  Serial.print("• Humidity... ");
  delay(50);
  if (!HS300x.begin()) {
    Serial.println("FAILED (continuing)");
  } else {
    Serial.println("OK");
  }

  Serial.print("• IMU + Magnetometer... ");
  delay(50);
  if (!IMU.begin()) {
    Serial.println("FAILED!");
    Serial.println("\n✗ Cannot continue without IMU!");
    while (1) delay(1000);
  }
  Serial.println("OK");

  Serial.println("\n╔════════════════════════════════════════════════════╗");
  Serial.println("║  CALIBRATION: Keep sensor STILL for 3 seconds!   ║");
  Serial.println("╚════════════════════════════════════════════════════╝");
  Serial.print("\nCalibrating gyro");
  
  // Initialize I2C as master for continuous transmission
  Wire.begin();
  Serial.println("\n• I2C Master initialized - Continuous 100Hz transmission to Teensy");
  
  lastUpdate = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - lastUpdate) / 1000000.0f;
  lastUpdate = now;

  // Read sensors - always read without checking availability
  float ax, ay, az, gx, gy, gz;
  IMU.readAcceleration(ax, ay, az);
  IMU.readGyroscope(gx, gy, gz);

  // Read magnetometer at 20Hz max (rate limited)
  if (millis() - lastMagRead >= MAG_UPDATE_RATE_MS) {
    IMU.readMagneticField(cached_mx, cached_my, cached_mz);
    mag_available = true;
    lastMagRead = millis();
  }

  // Calibration phase (3 seconds)
  if (!calibrated) {
    gx_offset += gx;
    gy_offset += gy;
    gz_offset += gz;
    calibSamples++;

    if (calibSamples % 60 == 0) Serial.print(".");

    if (calibSamples >= 300) {
      gx_offset /= 300.0f;
      gy_offset /= 300.0f;
      gz_offset /= 300.0f;
      calibrated = true;
      
      Serial.println(" ✓ DONE!\n");
      Serial.println("╔════════════════════════════════════════════════════╗");
      Serial.println("║         AHRS ACTIVE - 100Hz for Drone FC         ║");
      Serial.println("╚════════════════════════════════════════════════════╝\n");
      Serial.println("Roll°  | Pitch° | Yaw°   | Mag");
      Serial.println("─────────────────────────────────────");
      
      lastOutput = millis();
    }
    delay(10);
    return;
  }

  // Apply gyro calibration
  gx -= gx_offset;
  gy -= gy_offset;
  gz -= gz_offset;

  // Convert to radians/sec
  gx *= DEG_TO_RAD;
  gy *= DEG_TO_RAD;
  gz *= DEG_TO_RAD;

  // Axis remapping for Nano 33 BLE (swap X/Y, invert)
  float ax_r = -ay;
  float ay_r = -ax;
  float az_r = az;
  
  float gx_r = -gy;
  float gy_r = -gx;
  float gz_r = gz;
  
  float mx_r = -cached_my;
  float my_r = -cached_mx;
  float mz_r = cached_mz;

  // Update AHRS
  MadgwickUpdate(gx_r, gy_r, gz_r, ax_r, ay_r, az_r, mx_r, my_r, mz_r, dt);

  // Output at 100Hz
  if (millis() - lastOutput >= 10) {
    lastOutput = millis();

    float roll, pitch, yaw;
    getEulerAngles(&roll, &pitch, &yaw);
    
    // Update global variables for I2C
    current_roll = roll;
    current_pitch = pitch;
    current_yaw = yaw;
    
    // Send AHRS data to Teensy continuously via I2C (100Hz)
    Wire.beginTransmission(0x42);  // Teensy as I2C slave at 0x41
    Wire.write((uint8_t*)&current_roll, 4);
    Wire.write((uint8_t*)&current_pitch, 4);
    Wire.write((uint8_t*)&current_yaw, 4);
    uint8_t error = Wire.endTransmission();
    
    // Debug I2C errors (print every 100 transmissions)
    static uint32_t tx_count = 0;
    static uint32_t err_count = 0;
    tx_count++;
    if (error != 0) err_count++;
    
    if (tx_count % 100 == 0) {
      Serial.print(" [I2C: ");
      Serial.print(tx_count);
      Serial.print(" tx, ");
      Serial.print(err_count);
      Serial.print(" err]");
    }

    bool magValid = mag_available && (sqrtf(cached_mx*cached_mx + cached_my*cached_my + cached_mz*cached_mz) > 10.0f);
    char magStatus = magValid ? 'Y' : 'N';

    // Compact format for 100Hz - AHRS only for now
    Serial.print(roll, 1);
    Serial.print(" | ");
    Serial.print(pitch, 1);
    Serial.print(" | ");
    Serial.print(yaw, 1);
    Serial.print(" | ");
    Serial.println(magStatus);
  }
}
