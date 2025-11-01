/**
 * ESP32-S3 Configuration
 * PID Tuning Web Server
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// I2C CONFIGURATION (ESP32-S3 as Master, Teensy 4.1 as Slave)
// ============================================================================
#define I2C_SDA_PIN     8       // GPIO 8
#define I2C_SCL_PIN     9       // GPIO 9
#define I2C_FREQ        100000  // 100kHz
#define TEENSY_I2C_ADDR 0x50    // Teensy slave address

// ============================================================================
// WEB SERVER CONFIGURATION
// ============================================================================
#define WEB_SERVER_PORT 80

// WiFi AP Configuration (Access Point mode)
#define WIFI_AP_SSID     "FlightController"
#define WIFI_AP_PASSWORD "12345678"  // Minimum 8 characters

// ============================================================================
// I2C PROTOCOL - COMMAND BYTES
// ============================================================================
#define CMD_GET_PID     0x01    // Request current PID values
#define CMD_SET_PID     0x02    // Set new PID values
#define CMD_SAVE_PID    0x03    // Save PID to SD card
#define CMD_GET_STATUS  0x04    // Request armed/disarmed status
#define CMD_GET_HEALTH  0x05    // Request system health (IMU, RC status)
#define CMD_ACK         0xAA    // Acknowledgment byte
#define CMD_NACK        0x55    // Not acknowledged (armed/busy)

// ============================================================================
// SYSTEM HEALTH STRUCTURE
// ============================================================================
struct SystemHealth {
    bool ahrs_ok;      // AHRS/IMU communication OK
    bool rc_ok;        // RC receiver signal OK
    bool armed;        // Flight controller armed
    uint8_t reserved;  // Reserved for future use
};

// ============================================================================
// PID STRUCTURE (matches Teensy structure)
// ============================================================================
struct PIDParams {
    // Roll & Pitch gains (shared)
    float pitch_roll_kp;
    float pitch_roll_ki;
    float pitch_roll_kd;
    
    // Yaw gains
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
    
    // Control loop timing
    float dt;  // Delta time in seconds (e.g., 0.01 for 100Hz)
};

// Default PID values
#define DEFAULT_PR_KP   1.50f
#define DEFAULT_PR_KI   0.05f
#define DEFAULT_PR_KD   0.80f
#define DEFAULT_YAW_KP  2.00f
#define DEFAULT_YAW_KI  0.10f
#define DEFAULT_YAW_KD  0.50f
#define DEFAULT_DT      0.01f

// ============================================================================
// DEBUG SERIAL
// ============================================================================
#define DEBUG_SERIAL Serial

#endif // CONFIG_H
