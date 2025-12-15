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
#define WIFI_AP_SSID     "FlightController"
#define WIFI_AP_PASSWORD "12345678"  // Minimum 8 characters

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
// SENSOR DATA STRUCTURE (GPS + Altimeter)
// ============================================================================
struct SensorData {
    // GPS data
    bool gps_valid;       // GPS fix valid
    float latitude;       // Latitude in degrees
    float longitude;      // Longitude in degrees
    float gps_altitude;   // GPS altitude in meters (MSL)
    uint8_t satellites;   // Number of satellites
    
    // Barometer data
    float baro_altitude;  // Barometric altitude in meters (MSL)
    float altitude_agl;   // Altitude above ground level in meters (fused estimate)
    float temperature;    // Temperature in °C
    float pressure;       // Pressure in hPa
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
// PID SAFETY LIMITS (CRITICAL - DO NOT REMOVE)
// ============================================================================
#define PID_KP_MIN      0.0f
#define PID_KP_MAX      20.0f
#define PID_KI_MIN      0.0f
#define PID_KI_MAX      5.0f
#define PID_KD_MIN      0.0f
#define PID_KD_MAX      10.0f
#define PID_DT_MIN      0.001f  // 1ms minimum (1000Hz max)
#define PID_DT_MAX      0.05f   // 50ms maximum (20Hz min)

// ============================================================================
// DEBUG SERIAL
// ============================================================================
#define DEBUG_SERIAL Serial

#endif // CONFIG_H
