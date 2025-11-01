#ifndef AHRS_DATA_H
#define AHRS_DATA_H

#include <Arduino.h>

/**
 * @brief AHRS Data Structure
 * Shared between Nano (AHRS sensor) and Teensy (flight controller)
 */
struct AHRSData {
    // Euler angles (degrees)
    float roll;             // X-axis rotation (-180 to +180)
    float pitch;            // Y-axis rotation (-90 to +90)
    float yaw;              // Z-axis rotation (0 to 360)
    
    // Quaternion (optional for advanced applications)
    float q0, q1, q2, q3;   // w, x, y, z
    
    // Angular rates (deg/s)
    float gyroX, gyroY, gyroZ;
    
    // Linear acceleration (g)
    float accelX, accelY, accelZ;
    
    // Magnetometer (µT)
    float magX, magY, magZ;
    
    // Status flags
    bool magnetometerActive; // true = 9DOF, false = 6DOF
    uint8_t calibrationStatus; // 0-3 calibration quality
    
    // Timestamp
    uint32_t timestamp;     // Milliseconds since boot
    
    // Constructor
    AHRSData() :
        roll(0.0f), pitch(0.0f), yaw(0.0f),
        q0(1.0f), q1(0.0f), q2(0.0f), q3(0.0f),
        gyroX(0.0f), gyroY(0.0f), gyroZ(0.0f),
        accelX(0.0f), accelY(0.0f), accelZ(0.0f),
        magX(0.0f), magY(0.0f), magZ(0.0f),
        magnetometerActive(false), calibrationStatus(0),
        timestamp(0) {}
};

/**
 * @brief AHRS Configuration
 */
namespace AHRSConfig {
    constexpr uint32_t UPDATE_RATE_HZ = 100;     // 100Hz AHRS update
    constexpr uint32_t UPDATE_INTERVAL_MS = 10;  // 10ms interval
}

#endif // AHRS_DATA_H
