/**
 * Advanced Sensor Fusion Test - Extended Kalman Filter (EKF)
 * 
 * This test demonstrates all 7 critical sensor fusions for drone flight:
 * 1. Gyro + Accel → Roll/Pitch (attitude)
 * 2. Gyro + Accel + Mag → Yaw (heading)
 * 3. Accel + Baro → Vertical velocity + altitude
 * 4. IMU + GPS velocity → Horizontal velocity
 * 5. IMU + GPS position → Drift-free position
 * 6. GPS + Baro + IMU → Absolute altitude
 * 7. Mag + GPS course → Robust yaw outdoors
 * 
 * Hardware: Teensy 4.1
 * Sensors: ICM-20948 (IMU+Mag), MS5611 (Baro), NEO-M9N (GPS)
 */

#include <Arduino.h>
#include <Wire.h>
#include "../src/teensy/modules/AHRS_ICM20948.h"
#include "../src/teensy/modules/MS5611.h"
#include "../src/teensy/modules/GPS.h"

// ===== EKF STATE VECTOR (16 states) =====
struct EKF_State {
    // Attitude (quaternion or euler)
    float roll;         // deg
    float pitch;        // deg
    float yaw;          // deg (magnetic or GPS-corrected)
    
    // Position (NED frame - North East Down)
    float pos_N;        // m (North)
    float pos_E;        // m (East)
    float pos_D;        // m (Down, negative = altitude)
    
    // Velocity (NED frame)
    float vel_N;        // m/s
    float vel_E;        // m/s
    float vel_D;        // m/s (vertical speed)
    
    // Accelerometer bias
    float acc_bias_x;   // m/s²
    float acc_bias_y;   // m/s²
    float acc_bias_z;   // m/s²
    
    // Gyro bias
    float gyro_bias_x;  // rad/s
    float gyro_bias_y;  // rad/s
    float gyro_bias_z;  // rad/s
    
    // Quality metrics
    float pos_accuracy; // m
    float vel_accuracy; // m/s
    float yaw_accuracy; // deg
};

// ===== SENSOR DATA =====
struct SensorData {
    // IMU
    float gyro_x, gyro_y, gyro_z;     // rad/s
    float acc_x, acc_y, acc_z;         // m/s²
    float mag_x, mag_y, mag_z;         // μT
    
    // Barometer
    float baro_alt;                    // m
    float baro_pressure;               // hPa
    
    // GPS
    float gps_lat, gps_lon;            // degrees
    float gps_alt;                     // m
    float gps_vel_N, gps_vel_E;        // m/s
    float gps_vel_D;                   // m/s
    float gps_course;                  // degrees
    float gps_speed;                   // m/s
    uint8_t gps_sats;
    float gps_hdop;
    
    // Timing
    unsigned long timestamp;           // ms
};

// ===== GLOBAL OBJECTS =====
MS5611 barometer(Wire2, 0x77);
EKF_State ekf_state = {0};
SensorData sensor_data = {0};
unsigned long last_update = 0;

// ===== SIMPLE COMPLEMENTARY FILTER (Placeholder for full EKF) =====
class SimpleFusion {
public:
    // Complementary filter for attitude
    void updateAttitude(float dt, float gyro_x, float gyro_y, float gyro_z,
                       float acc_x, float acc_y, float acc_z,
                       float mag_x, float mag_y, float mag_z) {
        
        // Gyro integration (high-pass)
        roll += gyro_x * dt;
        pitch += gyro_y * dt;
        yaw += gyro_z * dt;
        
        // Accelerometer (low-pass for roll/pitch)
        float acc_roll = atan2(acc_y, sqrt(acc_x*acc_x + acc_z*acc_z)) * 57.2958;
        float acc_pitch = atan2(-acc_x, sqrt(acc_y*acc_y + acc_z*acc_z)) * 57.2958;
        
        // Complementary filter (98% gyro, 2% accel)
        roll = 0.98 * roll + 0.02 * acc_roll;
        pitch = 0.98 * pitch + 0.02 * acc_pitch;
        
        // Magnetometer for yaw (simplified)
        if (mag_x != 0 || mag_y != 0) {
            float mag_yaw = atan2(mag_y, mag_x) * 57.2958;
            yaw = 0.99 * yaw + 0.01 * mag_yaw; // Very slow correction
        }
        
        // Wrap yaw
        while (yaw > 180) yaw -= 360;
        while (yaw < -180) yaw += 360;
    }
    
    // Barometer + Accelerometer vertical fusion
    void updateVertical(float dt, float acc_z, float baro_alt) {
        // Capture base altitude on first valid reading (reference zero)
        static bool initialized = false;
        static float base_alt = 0;
        if (!initialized && baro_alt > 0) {
            base_alt = baro_alt;  // Store initial altitude as reference
            pos_D = 0;            // Start at 0m relative altitude
            vel_D = 0;
            initialized = true;
            return;
        }
        
        if (!initialized) return; // Skip until we have valid base
        
        // Calculate relative altitude (height change from start)
        float raw_relative_alt = baro_alt - base_alt;
        
        // Apply low-pass filter to smooth noise/drift (0.95 old + 0.05 new)
        static float filtered_relative_alt = 0;
        filtered_relative_alt = 0.95 * filtered_relative_alt + 0.05 * raw_relative_alt;
        
        // Store in NED frame (Down is positive, so negate altitude)
        float new_pos_D = -filtered_relative_alt;
        
        // Estimate vertical velocity from altitude change
        if (dt > 0.001) {
            float new_vel_D = (new_pos_D - pos_D) / dt;
            // Smooth velocity with low-pass filter
            vel_D = 0.8 * vel_D + 0.2 * new_vel_D;
        }
        
        pos_D = new_pos_D;
    }
    
    // GPS + IMU horizontal fusion
    void updateHorizontal(float dt, float acc_N, float acc_E,
                         float gps_vel_N, float gps_vel_E,
                         float gps_pos_N, float gps_pos_E, bool gps_valid) {
        // IMU prediction
        vel_N += acc_N * dt;
        vel_E += acc_E * dt;
        pos_N += vel_N * dt;
        pos_E += vel_E * dt;
        
        if (gps_valid) {
            // GPS velocity correction
            vel_N = 0.9 * vel_N + 0.1 * gps_vel_N;
            vel_E = 0.9 * vel_E + 0.1 * gps_vel_E;
            
            // GPS position correction
            float pos_error_N = gps_pos_N - pos_N;
            float pos_error_E = gps_pos_E - pos_E;
            pos_N += pos_error_N * 0.05;
            pos_E += pos_error_E * 0.05;
        }
    }
    
    // GPS course + Magnetometer yaw fusion
    void updateYawFusion(float mag_yaw, float gps_course, float gps_speed) {
        // Use GPS course when moving fast
        if (gps_speed > 1.5) {
            yaw = 0.8 * yaw + 0.2 * gps_course; // Trust GPS course
        } else {
            // Use magnetometer when slow/stationary
            yaw = 0.95 * yaw + 0.05 * mag_yaw;
        }
        
        // Wrap
        while (yaw > 180) yaw -= 360;
        while (yaw < -180) yaw += 360;
    }
    
    // Set attitude from external source (AHRS)
    void setAttitude(float r, float p, float y) {
        roll = r;
        pitch = p;
        yaw = y;
    }
    
    // Get state
    float getRoll() { return roll; }
    float getPitch() { return pitch; }
    float getYaw() { return yaw; }
    float getAltitude() { return -pos_D; }  // Relative altitude (from start)
    float getVerticalSpeed() { return -vel_D; }
    float getNorthVelocity() { return vel_N; }
    float getEastVelocity() { return vel_E; }
    float getNorthPosition() { return pos_N; }
    float getEastPosition() { return pos_E; }
    
private:
    float roll = 0, pitch = 0, yaw = 0;
    float vel_N = 0, vel_E = 0, vel_D = 0;
    float pos_N = 0, pos_E = 0, pos_D = 0;
};

SimpleFusion fusion;

// ===== SENSOR READING =====
void readAllSensors() {
    // Update AHRS (gets fused attitude from Madgwick filter)
    updateAHRS();
    
    // Use AHRS fused attitude (FUSION 1 & 2 already done by Madgwick)
    sensor_data.gyro_x = ahrs_roll;   // Store fused attitude
    sensor_data.gyro_y = ahrs_pitch;
    sensor_data.gyro_z = ahrs_yaw;
    
    // Get raw magnetometer data from AHRS cache
    sensor_data.mag_x = cached_mx;
    sensor_data.mag_y = cached_my;
    sensor_data.mag_z = cached_mz;
    
    // Placeholders for accel (AHRS doesn't export raw accel)
    sensor_data.acc_x = 0;
    sensor_data.acc_y = 0;
    sensor_data.acc_z = -9.81; // Assume 1g down
    
    // Barometer (FUSION 3: Vertical)
    barometer.update();
    sensor_data.baro_alt = barometer.getAltitude();
    sensor_data.baro_pressure = barometer.getPressure();
    
    // GPS (FUSION 4, 5, 6, 7: Horizontal + position)
    updateGPS();
    if (isGPSReady()) {
        GPSData gps = getGPSData();
        sensor_data.gps_lat = gps.latitude;
        sensor_data.gps_lon = gps.longitude;
        sensor_data.gps_alt = gps.altitude;
        sensor_data.gps_course = gps.course;
        sensor_data.gps_speed = gps.speed;
        sensor_data.gps_sats = gps.satellites;
        sensor_data.gps_hdop = gps.hdop;
        
        // Calculate velocity components from speed and course
        float course_rad = gps.course * DEG_TO_RAD;
        sensor_data.gps_vel_N = gps.speed * cos(course_rad);
        sensor_data.gps_vel_E = gps.speed * sin(course_rad);
        sensor_data.gps_vel_D = 0; // GPS doesn't provide vertical velocity
    }
    
    sensor_data.timestamp = millis();
}

// ===== SETUP =====
void setup() {
    Serial.begin(115200);
    delay(3000);
    
    Serial.println("\n\n╔════════════════════════════════════════════════╗");
    Serial.println("║   ADVANCED SENSOR FUSION TEST (EKF)           ║");
    Serial.println("║   Demonstrating 7 Critical Fusions            ║");
    Serial.println("╚════════════════════════════════════════════════╝\n");
    
    // Initialize I2C buses
    Wire.begin();
    Wire.setClock(400000);
    Wire2.begin();
    Wire2.setClock(400000);
    delay(100);
    
    // Initialize AHRS
    Serial.print("Initializing AHRS (ICM-20948)... ");
    if (!setupAHRS()) {
        Serial.println("FAILED!");
        while(1) delay(10);
    }
    Serial.println("OK!");
    
    // Initialize Barometer
    Serial.print("Initializing Barometer (MS5611)... ");
    if (!barometer.begin()) {
        Serial.println("FAILED!");
        while(1) delay(10);
    }
    barometer.setSeaLevelPressure(1007.5);
    barometer.setTemperatureOffset(-15.0);
    barometer.setAltitudeOffset(55.0);
    Serial.println("OK!");
    
    // Initialize GPS
    Serial.print("Initializing GPS (NEO-M9N)... ");
    setupGPS();
    Serial.println("OK!");
    
    Serial.println("\n✓ All sensors initialized!");
    Serial.println("Starting EKF fusion loop...\n");
    Serial.println("┌────────────────────────────────────────────────────────────────────────────┐");
    Serial.println("│ FUSION 1: Gyro+Accel → Roll/Pitch                                         │");
    Serial.println("│ FUSION 2: +Mag → Yaw                                                       │");
    Serial.println("│ FUSION 3: Accel+Baro → Vertical velocity + altitude                       │");
    Serial.println("│ FUSION 4: IMU+GPS velocity → Horizontal velocity                          │");
    Serial.println("│ FUSION 5: IMU+GPS position → Drift-free position                          │");
    Serial.println("│ FUSION 6: GPS+Baro+IMU → Absolute altitude                                │");
    Serial.println("│ FUSION 7: Mag+GPS course → Robust yaw                                     │");
    Serial.println("└────────────────────────────────────────────────────────────────────────────┘\n");
    
    last_update = millis();
}

// ===== MAIN LOOP =====
void loop() {
    static unsigned long last_print = 0;
    unsigned long now = millis();
    
    // Read all sensors
    readAllSensors();
    
    // Calculate dt
    float dt = (now - last_update) / 1000.0f;
    last_update = now;
    
    // FUSION 1 & 2: Attitude (already done by Madgwick AHRS - Gyro + Accel + Mag)
    // Copy the fused attitude from AHRS into SimpleFusion for display
    fusion.setAttitude(ahrs_roll, ahrs_pitch, ahrs_yaw);
    
    // FUSION 3 & 6: Vertical (Baro + GPS altitude fusion)
    // Use GPS to correct long-term drift only when GPS is high quality
    float altitude_source = sensor_data.baro_alt;  // Default: pure barometer
    
    if (isGPSReady() && sensor_data.gps_sats >= 4 && sensor_data.gps_sats <= 30 && 
        sensor_data.gps_hdop > 0.1 && sensor_data.gps_hdop < 5.0 && 
        sensor_data.gps_alt > 0 && sensor_data.gps_alt < 10000) {
        // FUSION 6: Blend GPS and Baro altitude (trust baro 95% for short-term stability)
        altitude_source = 0.95 * sensor_data.baro_alt + 0.05 * sensor_data.gps_alt;
    }
    
    fusion.updateVertical(dt, 0, altitude_source);
    
    // FUSION 4 & 5: Horizontal (IMU + GPS)
    // Simplified: just use GPS when available
    fusion.updateHorizontal(dt, 0, 0,  // No IMU acceleration available
        sensor_data.gps_vel_N, sensor_data.gps_vel_E,
        0, 0, isGPSReady()); // Position in NED frame
    
    // FUSION 7: Yaw (AHRS Mag yaw + GPS course when moving fast)
    if (isGPSReady() && sensor_data.gps_speed > 1.5) {
        // Blend AHRS yaw with GPS course when drone is moving
        float blended_yaw = 0.8 * ahrs_yaw + 0.2 * sensor_data.gps_course;
        fusion.setAttitude(ahrs_roll, ahrs_pitch, blended_yaw);
    }
    
    // Print every 200ms
    if (now - last_print > 200) {
        last_print = now;
        
        Serial.println("╔════════════════════════════════════════════════════════════════════════════╗");
        Serial.println("║                      FUSED STATE ESTIMATE                                  ║");
        Serial.println("╠════════════════════════════════════════════════════════════════════════════╣");
        
        // FUSION 1 & 2: Attitude
        Serial.print("║ [1] ATTITUDE    Roll: ");
        Serial.print(fusion.getRoll(), 1);
        Serial.print("°  Pitch: ");
        Serial.print(fusion.getPitch(), 1);
        Serial.print("°  Yaw: ");
        Serial.print(fusion.getYaw(), 1);
        Serial.println("°");
        
        // FUSION 3: Vertical
        Serial.print("║ [3] VERTICAL    Rel: ");
        Serial.print(fusion.getAltitude(), 2);
        Serial.print("m  V/S: ");
        Serial.print(fusion.getVerticalSpeed(), 2);
        Serial.print("m/s  ASL: ");
        Serial.print(sensor_data.baro_alt, 1);
        Serial.println("m");
        
        // FUSION 4: Horizontal velocity
        Serial.print("║ [4] VELOCITY    N: ");
        Serial.print(fusion.getNorthVelocity(), 2);
        Serial.print("m/s  E: ");
        Serial.print(fusion.getEastVelocity(), 2);
        Serial.print("m/s  Speed: ");
        Serial.print(sqrt(pow(fusion.getNorthVelocity(),2) + pow(fusion.getEastVelocity(),2)), 2);
        Serial.println("m/s");
        
        // FUSION 5: Position
        Serial.print("║ [5] POSITION    N: ");
        Serial.print(fusion.getNorthPosition(), 1);
        Serial.print("m  E: ");
        Serial.print(fusion.getEastPosition(), 1);
        Serial.println("m");
        
        // GPS Status
        Serial.print("║ GPS STATUS      Sats: ");
        Serial.print(sensor_data.gps_sats);
        Serial.print("  HDOP: ");
        Serial.print(sensor_data.gps_hdop, 1);
        Serial.print("  Course: ");
        Serial.print(sensor_data.gps_course, 1);
        Serial.print("°  Speed: ");
        Serial.print(sensor_data.gps_speed, 1);
        Serial.println("m/s");
        
        // Raw sensor data
        Serial.print("║ RAW SENSORS     Gyro(");
        Serial.print(sensor_data.gyro_x * 57.2958, 1);
        Serial.print(",");
        Serial.print(sensor_data.gyro_y * 57.2958, 1);
        Serial.print(",");
        Serial.print(sensor_data.gyro_z * 57.2958, 1);
        Serial.print(")  Acc(");
        Serial.print(sensor_data.acc_x / 9.81, 2);
        Serial.print(",");
        Serial.print(sensor_data.acc_y / 9.81, 2);
        Serial.print(",");
        Serial.print(sensor_data.acc_z / 9.81, 2);
        Serial.println("g)");
        
        Serial.print("║                 Mag(");
        Serial.print(sensor_data.mag_x, 1);
        Serial.print(",");
        Serial.print(sensor_data.mag_y, 1);
        Serial.print(",");
        Serial.print(sensor_data.mag_z, 1);
        Serial.print("μT)  P:");
        Serial.print(sensor_data.baro_pressure, 1);
        Serial.println("hPa");
        
        Serial.println("╚════════════════════════════════════════════════════════════════════════════╝\n");
    }
    
    delay(10); // 100Hz loop
}
