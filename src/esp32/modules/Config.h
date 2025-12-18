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
#define I2C_SDA_PIN     8       // GPIO 8 (ESP32-S3 DevKit)
#define I2C_SCL_PIN     9       // GPIO 9 (ESP32-S3 DevKit)
#define I2C_FREQ        50000  // 50kHz
#define TEENSY_I2C_ADDR 0x50    // Teensy slave address

// ============================================================================
// LORA MODULE CONFIGURATION (E32 EBYTE 433T30D)
// ============================================================================
// ESP32-S3 DevKit UART0 pins (primary serial)
#define LORA_TX_PIN     43      // GPIO 43 (UART0 TXD0 - ESP32 TX to LoRa RXD)
#define LORA_RX_PIN     44      // GPIO 44 (UART0 RXD0 - ESP32 RX from LoRa TXD)
#define LORA_M0_PIN     1       // GPIO 1 (Mode control M0)
#define LORA_M1_PIN     2       // GPIO 2 (Mode control M1)
#define LORA_AUX_PIN    42      // GPIO 42 (Auxiliary - module ready signal)

// ============================================================================
// LED CONFIGURATION
// ============================================================================
// Using default LED_BUILTIN from board variant (GPIO 48 for ESP32-S3)

// ============================================================================
// WEB SERVER CONFIGURATION
// ============================================================================
#define WEB_SERVER_PORT 80

// WiFi AP Configuration (Access Point mode)
#define WIFI_AP_SSID     "Fusion_PID_Config"
#define WIFI_AP_PASSWORD "fusion2024"  // Minimum 8 characters

// ============================================================================
// I2C PROTOCOL - COMMAND BYTES
// ============================================================================
#define CMD_GET_PID         0x01    // Request current PID values
#define CMD_SET_PID         0x02    // Set new PID values
#define CMD_SAVE_PID        0x03    // Save PID to SD card
#define CMD_GET_STATUS      0x04    // Request armed/disarmed status
#define CMD_GET_HEALTH      0x05    // Request system health (IMU, RC status)
#define CMD_GET_SENSORS     0x06    // Request sensor data (GPS, altitude)
#define CMD_GET_TELEMETRY   0x07    // Request atomic telemetry status (armed, AHRS, RC, GPS)
#define CMD_ACK             0xAA    // Acknowledgment byte
#define CMD_NACK            0x55    // Not acknowledged (armed/busy)

// ============================================================================
// I2C RESULT ENUM - Distinguish real data vs cached vs failure
// ============================================================================
enum I2CResult {
    I2C_OK,       // Real data received from Teensy
    I2C_CACHED,   // Cached data returned (I2C failed, using last valid)
    I2C_FAIL      // I2C failed and no cached data available
};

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
// TELEMETRY STATUS STRUCTURE - Atomic status query (single I2C command)
// ============================================================================
struct TelemetryStatus {
    bool armed;        // Flight controller armed state
    bool ahrs_ok;      // AHRS/IMU communication OK
    bool rc_ok;        // RC receiver signal OK
    bool gps_valid;    // GPS fix valid
};

// ============================================================================
// SENSOR DATA STRUCTURE (GPS + Altimeter) - 36 bytes
// ============================================================================
struct SensorData {
    // GPS data
    bool gps_valid;       // GPS fix valid (1 byte)
    uint8_t padding1[3];  // Padding for alignment (3 bytes)
    float latitude;       // Latitude in degrees (4 bytes)
    float longitude;      // Longitude in degrees (4 bytes)
    float gps_altitude;   // GPS altitude in meters (MSL) (4 bytes)
    uint8_t satellites;   // Number of satellites (1 byte)
    uint8_t padding2[3];  // Padding for alignment (3 bytes)
    
    // Barometer data
    float baro_altitude;  // Barometric altitude in meters (MSL) (4 bytes)
    float altitude_agl;   // Altitude above ground level in meters (fused estimate) (4 bytes)
    float temperature;    // Temperature in °C (4 bytes)
    float pressure;       // Pressure in hPa (4 bytes)
};  // Total: 36 bytes

// ============================================================================
// PID STRUCTURE - Cascaded Control (matches Teensy structure)
// ============================================================================
struct PIDParams {
    // Angle loop (outer) - Roll/Pitch only
    float angle_kp;          // Angle P gain (deg/s per deg)
    float angle_ki;          // Angle I gain (optional, usually 0)
    
    // Rate loop (inner) - Roll/Pitch/Yaw
    float rate_kp_roll_pitch;   // Rate P gain
    float rate_ki_roll_pitch;   // Rate I gain
    float rate_kd_roll_pitch;   // Rate D gain
    float yaw_rate_kp;          // Yaw rate P gain
    float yaw_rate_ki;          // Yaw rate I gain
    float yaw_rate_kd;          // Yaw rate D gain
    
    // Control loop timing
    float dt;  // Delta time in seconds (e.g., 0.01 for 100Hz)
};

// Default PID values - Cascaded Control (Updated for 500mm quad with 10" props)
#define DEFAULT_ANGLE_KP           4.0f
#define DEFAULT_ANGLE_KI           0.0f
#define DEFAULT_RATE_KP_ROLL_PITCH 0.18f   // Tuned for 10" props
#define DEFAULT_RATE_KI_ROLL_PITCH 0.02f
#define DEFAULT_RATE_KD_ROLL_PITCH 0.005f  // Tuned for 10" props
#define DEFAULT_YAW_RATE_KP        0.15f
#define DEFAULT_YAW_RATE_KI        0.02f
#define DEFAULT_YAW_RATE_KD        0.0f
#define DEFAULT_DT                 0.01f

// ============================================================================
// PID SAFETY LIMITS - Cascaded Control (CRITICAL - DO NOT REMOVE)
// ============================================================================
#define ANGLE_KP_MIN    0.0f
#define ANGLE_KP_MAX    10.0f
#define ANGLE_KI_MIN    0.0f
#define ANGLE_KI_MAX    1.0f
#define RATE_KP_MIN     0.0f
#define RATE_KP_MAX     2.0f
#define RATE_KI_MIN     0.0f
#define RATE_KI_MAX     0.5f
#define RATE_KD_MIN     0.0f
#define RATE_KD_MAX     0.1f
#define PID_DT_MIN      0.001f  // 1ms minimum (1000Hz max)
#define PID_DT_MAX      0.05f   // 50ms maximum (20Hz min)

// ============================================================================
// DEBUG SERIAL
// ============================================================================
#define DEBUG_SERIAL Serial

#endif // CONFIG_H
