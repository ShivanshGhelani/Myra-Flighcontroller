/**
 * Teensy 4.1 - Flight Controller
 * Modular architecture for easy maintenance
 * 
 * Modules:
 * - I2CComm: Receives AHRS data from Nano via I2C @ 100Hz
 * - I2C2Slave: PID tuning interface with ESP32-S3 via I2C2
 * - SDStorage: Persistent PID configuration storage
 * - RCInput: Reads 10-channel RC input (FlySky FSi6X)
 * - PIDController: Roll/Pitch/Yaw stabilization
 * - MotorControl: X-configuration motor mixer
 * - FlightController: Main control loop @ 100Hz
 */

#include <Arduino.h>
#include <Wire.h>
#include "modules/Config.h"
#include "modules/SDStorage.h"
#include "modules/AHRS_ICM20948.h"
#include "modules/MS5611.h"
#include "modules/GPS.h"
#include "modules/RCInput.h"
#include "modules/PIDController.h"
#include "modules/MotorControl.h"
#include "modules/FlightController.h"

// Create sensor objects
MS5611 barometer(Wire2, 0x77);

// PID Configuration (needed for SD storage)
PIDConfig currentPIDConfig;

// ============================================================================
// TIMING VARIABLES
// ============================================================================
uint32_t lastControlLoop = 0;
uint32_t lastPrint = 0;
const uint32_t controlLoopInterval = 10000; // 100Hz = 10ms = 10000μs

// ============================================================================
// SETUP
// ============================================================================

void setup() {
    // Initialize USB Serial for debugging
    DEBUG_SERIAL.begin(DEBUG_BAUD);
    delay(2000); // Wait for USB to stabilize
    
    DEBUG_SERIAL.println("\n╔════════════════════════════════════════════════════════════════╗");
    DEBUG_SERIAL.println("║         Teensy 4.1 - Flight Controller (Fusion V2)           ║");
    DEBUG_SERIAL.println("║    9DOF AHRS + Baro + GPS + RC + PID @ 100Hz                 ║");
    DEBUG_SERIAL.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize I2C buses FIRST (before any sensors)
    Wire.begin();        // Wire for ICM-20948 (SDA=18, SCL=19)
    Wire.setClock(400000);  // 400kHz - MAX speed for DMP @ 200Hz (CRITICAL!)
    Wire2.begin();       // Wire2 for MS5611 (SDA=25, SCL=24)
    Wire2.setClock(100000); // 100kHz - barometer not critical, saves CPU
    delay(100);  // Allow I2C buses to stabilize
    DEBUG_SERIAL.println("✓ I2C buses initialized (Wire @ 400kHz, Wire2 @ 100kHz)");
    
    // Initialize SD card and load PID config
    if (setupSDCard()) {
        loadPIDConfig(currentPIDConfig);
    } else {
        // Use default values from Config.h
        currentPIDConfig.pitch_roll_kp = ROLL_KP;
        currentPIDConfig.pitch_roll_ki = ROLL_KI;
        currentPIDConfig.pitch_roll_kd = ROLL_KD;
        currentPIDConfig.yaw_kp = YAW_KP;
        currentPIDConfig.yaw_ki = YAW_KI;
        currentPIDConfig.yaw_kd = YAW_KD;
        currentPIDConfig.dt = CONTROL_LOOP_DT;
    }
    
    // Initialize all modules
    setupRC();
    setupPID();
    setupGPS();     // GPS on Serial5 @ 38400 baud
    setupFlightController();  // This will initialize AHRS and barometer
    
    // Apply loaded PID config to controllers
    pid_roll.kp = currentPIDConfig.pitch_roll_kp;
    pid_roll.ki = currentPIDConfig.pitch_roll_ki;
    pid_roll.kd = currentPIDConfig.pitch_roll_kd;
    pid_pitch.kp = currentPIDConfig.pitch_roll_kp;
    pid_pitch.ki = currentPIDConfig.pitch_roll_ki;
    pid_pitch.kd = currentPIDConfig.pitch_roll_kd;
    pid_yaw.kp = currentPIDConfig.yaw_kp;
    pid_yaw.ki = currentPIDConfig.yaw_ki;
    pid_yaw.kd = currentPIDConfig.yaw_kd;
    
    setupMotors();
    
    DEBUG_SERIAL.println("\n✓ All systems initialized");
    DEBUG_SERIAL.println("\n🚁 READY FOR FLIGHT! 🚁");
    DEBUG_SERIAL.println("\nStatus Format:");
    DEBUG_SERIAL.println("ARM/DIS | MODE | RC | IMU | MAG | BARO | GPS | R/P/Y | Alt | Temp | Mag");
    DEBUG_SERIAL.println("========================================================================\n");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    uint32_t now_us = micros();
    uint32_t now_ms = millis();
    
    // Check for RC signal timeouts
    checkRCTimeouts();
    
    // Update GPS data (non-blocking)
    updateGPS();
    
    // Run control loop at 100Hz (every 10ms = 10000μs)
    if (now_us - lastControlLoop >= controlLoopInterval) {
        lastControlLoop = now_us;
        controlLoop();
    }
    
    // Print debug status at 10Hz
    if (now_ms - lastPrint >= DEBUG_INTERVAL) {
        lastPrint = now_ms;
        printStatus();
    }
}

