/**
 * Flight Controller Configuration
 * All system constants and pin definitions
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// I2C CONFIGURATION
// ============================================================================
// I2C (Wire) - Nano AHRS communication
#define I2C_TEENSY_ADDRESS 0x42    // Teensy I2C slave address for Nano

// I2C2 (Wire1) - ESP32-S3 PID tuning communication
#define I2C2_SDA_PIN       17      // GPIO 17 (SDA2)
#define I2C2_SCL_PIN       16      // GPIO 16 (SCL1)
#define I2C2_TEENSY_ADDRESS 0x50   // Teensy I2C2 slave address for ESP32

// I2C Protocol Commands
#define CMD_GET_PID     0x01    // Request current PID values
#define CMD_SET_PID     0x02    // Set new PID values
#define CMD_SAVE_PID    0x03    // Save PID to SD card
#define CMD_GET_STATUS  0x04    // Request armed/disarmed status
#define CMD_GET_HEALTH  0x05    // Request system health (IMU, RC status)
#define CMD_ACK         0xAA    // Acknowledgment byte
#define CMD_NACK        0x55    // Not acknowledged (armed/busy)

// System Health Structure
struct SystemHealth {
    bool ahrs_ok;      // AHRS/IMU communication OK
    bool rc_ok;        // RC receiver signal OK
    bool armed;        // Flight controller armed
    uint8_t reserved;  // Reserved for future use
};

// ============================================================================
// SD CARD CONFIGURATION
// ============================================================================
#define SD_CS_PIN       BUILTIN_SDCARD  // Teensy 4.1 built-in SD card
#define PID_CONFIG_FILE "/pid_config.bin"  // Binary file for PID storage

// ============================================================================
// RC INPUT PINS (FlySky FSi6X - PWM signals)
// ============================================================================
#define RC_CH1_PIN  2   // Roll (Right Gimbal Left/Right)
#define RC_CH2_PIN  3   // Pitch (Right Gimbal Up/Down)
#define RC_CH3_PIN  4   // Throttle (Left Gimbal Up/Down)
#define RC_CH4_PIN  5   // Yaw (Left Gimbal Left/Right)
#define RC_CH5_PIN  6   // Arm/Disarm (Switch A)
#define RC_CH6_PIN  7   // Aux Switch B
#define RC_CH7_PIN  8   // Flight Mode (Switch C - 3 position)
#define RC_CH8_PIN  9   // Return To Home (Switch D)
#define RC_CH9_PIN  22  // VRA (Servo A)
#define RC_CH10_PIN 23  // VRB (Servo B)

// ============================================================================
// MOTOR OUTPUT PINS (PWM capable)
// ============================================================================
#define MOTOR_FL_PIN 37  // Front Left
#define MOTOR_FR_PIN 28  // Front Right
#define MOTOR_RR_PIN 36  // Rear Right
#define MOTOR_RL_PIN 29  // Rear Left

// ============================================================================
// RC PWM CONSTANTS
// ============================================================================
#define RC_MIN_PULSE 1000  // Minimum PWM pulse width (μs)
#define RC_MID_PULSE 1500  // Center PWM pulse width (μs)
#define RC_MAX_PULSE 2000  // Maximum PWM pulse width (μs)
#define RC_TIMEOUT   25000 // RC signal timeout (μs) - 25ms
#define RC_DEADBAND  10    // Deadband around center (μs)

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

// ============================================================================
// PID CONTROLLER GAINS - ROLL
// ============================================================================
#define ROLL_KP      1.5f   // Proportional gain
#define ROLL_KI      0.05f  // Integral gain
#define ROLL_KD      0.8f   // Derivative gain

// ============================================================================
// PID CONTROLLER GAINS - PITCH
// ============================================================================
#define PITCH_KP     1.5f   // Proportional gain
#define PITCH_KI     0.05f  // Integral gain
#define PITCH_KD     0.8f   // Derivative gain

// ============================================================================
// PID CONTROLLER GAINS - YAW
// ============================================================================
#define YAW_KP       2.0f   // Proportional gain
#define YAW_KI       0.1f   // Integral gain
#define YAW_KD       0.5f   // Derivative gain

// ============================================================================
// PID LIMITS
// ============================================================================
#define PID_ROLL_MAX    400.0f  // Maximum roll correction
#define PID_PITCH_MAX   400.0f  // Maximum pitch correction
#define PID_YAW_MAX     200.0f  // Maximum yaw correction
#define PID_INTEGRAL_MAX 100.0f // Maximum integral windup

// ============================================================================
// CONTROL LOOP TIMING
// ============================================================================
#define CONTROL_LOOP_DT  0.01f  // 10ms = 100Hz control rate
#define CONTROL_LOOP_HZ  100    // Control loop frequency

// ============================================================================
// DEBUG OUTPUT
// ============================================================================
#define DEBUG_SERIAL Serial
#define DEBUG_BAUD 115200
#define DEBUG_INTERVAL 100  // Print debug every 100ms

#endif // CONFIG_H
