/**
 * Flight Controller Configuration
 * All system constants and pin definitions
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// I2C CONFIGURATION - NEW ARCHITECTURE (DMP Hardware Sensor Fusion)
// ============================================================================
// I2C (Wire) - ICM-20948 9DOF IMU @ 0x69 with DMP (~225Hz internal, polled @ 100Hz)
#define I2C_SDA_PIN        18      // GPIO 18 (SDA - default Wire)
#define I2C_SCL_PIN        19      // GPIO 19 (SCL - default Wire)
#define ICM_ADDRESS        0x69    // ICM-20948 9DOF IMU address
#define DMP_INTERNAL_HZ    225     // DMP internal fusion rate (~225Hz actual)

// I2C1 (Wire1) - ESP32-S3 telemetry communication
#define I2C1_SDA_PIN       17      // GPIO 17 (SDA1)
#define I2C1_SCL_PIN       16      // GPIO 16 (SCL1)
#define I2C1_ESP32_ADDRESS 0x50    // ESP32-S3 I2C address (telemetry/PID tuning)

// I2C2 (Wire2) - MS5611 High-Precision Barometer @ 0x77
#define I2C2_SDA_PIN       25      // GPIO 25 (SDA2)
#define I2C2_SCL_PIN       24      // GPIO 24 (SCL2)
#define BARO_ADDRESS       0x77    // MS5611-01BA03 barometer address (GY-63 module)

// I2C Protocol Commands
#define CMD_GET_PID         0x01    // Request current PID values
#define CMD_SET_PID         0x02    // Set new PID values
#define CMD_SAVE_PID        0x03    // Save PID to SD card
#define CMD_GET_STATUS      0x04    // Request armed/disarmed status
#define CMD_GET_HEALTH      0x05    // Request system health (IMU, RC status)
#define CMD_GET_SENSORS     0x06    // Request sensor data (GPS, altitude)
#define CMD_GET_TELEMETRY   0x07    // Request atomic telemetry status (armed, AHRS, RC, GPS)
#define CMD_ACK             0xAA    // Acknowledgment byte
#define CMD_NACK            0x55    // Not acknowledged (armed/busy)

// System Health Structure
struct SystemHealth {
    bool ahrs_ok;      // AHRS/IMU communication OK
    bool rc_ok;        // RC receiver signal OK
    bool armed;        // Flight controller armed
    uint8_t reserved;  // Reserved for future use
};

// Telemetry Status Structure - Atomic status query (single I2C command)
struct TelemetryStatus {
    bool armed;        // Flight controller armed state
    bool ahrs_ok;      // AHRS/IMU communication OK
    bool rc_ok;        // RC receiver signal OK
    bool gps_valid;    // GPS fix valid
};

// Sensor Data Structure (GPS + Altimeter) - 36 bytes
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
// SD CARD CONFIGURATION
// ============================================================================
#define SD_CS_PIN       BUILTIN_SDCARD  // Teensy 4.1 built-in SD card
#define PID_CONFIG_FILE "/pid_config.bin"  // Binary file for PID storage

// ============================================================================
// GPS CONFIGURATION (SmartElex NEO-M9N GNSS Breakout)
// ============================================================================
// Module: u-blox NEO-M9N (92-channel, GPS+GLONASS+Galileo+BeiDou)
// Accuracy: 1.5m horizontal, 0.05m/s velocity, 0.3° heading
// Update Rate: 25Hz max (using 10Hz for flight control)
// Features: Jamming/spoofing detection, SAW filter + LNA, rechargeable RTC battery
// Hot start: ~2s, Cold start: ~24s (with battery backup)
// Power: 3.3V @ ~31mA tracking
//
// Connections:
//   Serial5 (UART) - Pins 21 (RX) and 20 (TX) @ 38400 baud - VERIFIED WORKING
//
// Protocols: NMEA (default), UBX, RTCM over UART
// Configuration: Use u-blox u-center software for advanced settings

#define GPS_SERIAL      Serial5     // Hardware UART for GPS (RX=21, TX=20)
#define GPS_BAUD        38400       // Configured to 38400 via u-center (verified working)
#define GPS_RX_PIN      21          // Teensy RX5 (connect to GPS TX)
#define GPS_TX_PIN      20          // Teensy TX5 (connect to GPS RX)

#define GPS_UPDATE_HZ   10          // GPS update rate (10Hz for flight control)
#define GPS_MAX_ALTITUDE 80000      // Max altitude in meters (module limit)
#define GPS_MAX_VELOCITY 500        // Max velocity in m/s (module limit)

// ============================================================================
// AHRS CONFIGURATION (ICM-20948 9DOF IMU)
// ============================================================================
// NOTE: DMP runs internally @ ~225Hz, we poll FIFO @ control loop rate (100Hz)
// Raw gyro read via getAGMT() for D-term (direct register access, no FIFO)
#define MADGWICK_BETA    0.3f       // Madgwick filter beta (not used with DMP)

// ============================================================================
// BAROMETER CONFIGURATION (MS5611-01BA03)
// ============================================================================
#define BARO_UPDATE_HZ   50         // Barometer update rate (50Hz)
#define BARO_SEA_LEVEL   1013.25f   // Sea level pressure (hPa) for altitude calculation

// ============================================================================
// RC INPUT CONFIGURATION (iBUS Protocol - FlySky FS-iA10B Receiver)
// ============================================================================
// Protocol: iBUS (115200 baud, 8N1, 32-byte packets)
// Update Rate: ~55Hz (2x faster than SBUS!)
// Connection: Receiver iBUS pin → Teensy Pin 7 (Serial2 RX) - CHANGED FROM PIN 0
// Channels: 14 (10 active for FlySky i6X transmitter)
//
// Channel Mapping:
//   CH1 = Roll (Right Gimbal Left/Right)
//   CH2 = Pitch (Right Gimbal Up/Down)  
//   CH3 = Throttle (Left Gimbal Up/Down)
//   CH4 = Yaw (Left Gimbal Left/Right)
//   CH5 = Arm/Disarm (Switch A)
//   CH6 = Aux (Switch B)
//   CH7 = Flight Mode (Switch C - 3 position)
//   CH8 = Return To Home (Switch D)
//   CH9 = VRA (Analog Knob A)
//   CH10 = VRB (Analog Knob B)
//   CH11-14 = Unused

#define IBUS_SERIAL      Serial2    // Hardware serial for iBUS (Pin 7 = RX2)
#define IBUS_CHANNELS    14         // iBUS supports 14 channels
#define IBUS_RX_PIN      7          // Teensy Pin 7 (Serial2 RX)

// ============================================================================
// MOTOR OUTPUT PINS (PWM capable)
// ============================================================================
// Motor Hardware: Emax 2213 935KV brushless motors
// ESC Hardware: Opto DShot ESCs (currently running PWM mode at 250Hz)
// Motor Mount: ~10° inward tilt angle for improved stability
// Note: DShot protocol not yet implemented - using standard PWM
#define MOTOR_FL_PIN 28  // Front Left (FlexPWM2 Module 2)
#define MOTOR_RL_PIN 29  // Rear Left
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_FR_PIN 37  // Front Right

// ============================================================================
// RC VALUE CONSTANTS (iBUS protocol values same as PWM microseconds)
// ============================================================================
#define RC_MIN_PULSE 1000  // Minimum channel value (iBUS/PWM compatible)
#define RC_MID_PULSE 1500  // Center channel value
#define RC_MAX_PULSE 2000  // Maximum channel value
#define RC_TIMEOUT   500   // RC signal timeout (ms) - 500ms
#define RC_DEADBAND  10    // Deadband around center

// ============================================================================
// FLIGHT MODES (Channel 7 - Switch C)
// ============================================================================
#define FLIGHT_MODE_MANUAL    0  // Low position (< 1300μs)
#define FLIGHT_MODE_ALTITUDE  1  // Middle position (1300-1700μs)
#define FLIGHT_MODE_AUTO      2  // High position (> 1700μs)

// ============================================================================
// MOTOR PWM CONSTANTS (for ESCs)
// ============================================================================
#define MOTOR_MIN    1000  // Minimum ESC signal (μs) - motors off
#define MOTOR_MAX    2000  // Maximum ESC signal (μs) - full throttle
#define MOTOR_ARM    1000  // Arming signal for ESCs
#define MOTOR_FREQ   250   // ESC PWM frequency (Hz)
// DShot Idle Throttle (ESC anti-desync)
// Prevents motor stalls and desync on BLHeli-S ESCs at zero throttle
// Applied only when armed - disarmed = true zero
#define MOTOR_IDLE_THROTTLE 0.05f  // 5% minimum spin when armed
// ============================================================================
// PID CONTROLLER GAINS - ROLL
// ============================================================================
// NOTE: Angle mode gains - P on angle error, D on gyro rate
// Increased to compensate for removed 0.01 scaling
#define ROLL_KP      4.0f   // Proportional gain (no scaling - direct authority)
#define ROLL_KI      0.0f   // Integral gain (disabled)
#define ROLL_KD      0.0f   // Derivative gain (disabled - P-only first)

// ============================================================================
// PID CONTROLLER GAINS - PITCH
// ============================================================================
#define PITCH_KP     4.0f   // Proportional gain (no scaling - direct authority)
#define PITCH_KI     0.0f   // Integral gain (disabled)
#define PITCH_KD     0.0f   // Derivative gain (disabled - P-only first)

// ============================================================================
// PID CONTROLLER GAINS - YAW (Rate-Only Control)
// ============================================================================
#define YAW_KP       2.0f   // Proportional gain (rate control)
#define YAW_KI       0.0f   // Integral gain (disabled)
#define YAW_KD       0.0f   // Derivative gain (disabled)

// ============================================================================
// PID LIMITS
// ============================================================================
// NOTE: Units are in µs (motor PWM units), but PID outputs are dimensionless
// (kp * degrees). The 0.01 scaling factor in FlightController.cpp converts
// PID output → motor units. This makes tuning feel "soft" but prevents saturation.
// Example: 10° error * kp(1.2) * 0.01 = 0.12µs correction (very gentle)
#define PID_ROLL_MAX    150.0f  // Maximum roll correction (μs) - prevents motor saturation
#define PID_PITCH_MAX   150.0f  // Maximum pitch correction (μs) - prevents motor saturation
#define PID_YAW_MAX     100.0f  // Maximum yaw correction (μs)
#define PID_INTEGRAL_MAX 50.0f  // Maximum integral windup

// ============================================================================
// CONTROL LOOP TIMING (Truth Source - No Contradictions)
// ============================================================================
#define CONTROL_LOOP_HZ  100                        // Main control loop frequency
#define CONTROL_LOOP_DT  (1.0f / CONTROL_LOOP_HZ)   // Calculated dt (0.01s = 10ms)

// ============================================================================
// DEBUG OUTPUT
// ============================================================================
#define DEBUG_SERIAL Serial
#define DEBUG_BAUD 115200
#define DEBUG_INTERVAL 100  // Print debug every 100ms

#endif // CONFIG_H
