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
#include "modules/Config.h"
#include "modules/SDStorage.h"
#include "modules/I2CComm.h"
#include "modules/I2C2Slave.h"
#include "modules/RCInput.h"
#include "modules/PIDController.h"
#include "modules/MotorControl.h"
#include "modules/FlightController.h"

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
    DEBUG_SERIAL.println("║         Teensy 4.1 - Flight Controller (Modular)              ║");
    DEBUG_SERIAL.println("║    AHRS + RC + PID + Motors + Web Tuning @ 100Hz             ║");
    DEBUG_SERIAL.println("╚════════════════════════════════════════════════════════════════╝\n");
    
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
    setupI2C();     // AHRS from Nano
    setupI2C2Slave(); // PID tuning from ESP32
    setupRC();
    setupPID();
    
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
    setupFlightController();
    
    DEBUG_SERIAL.println("\n✓ All systems initialized");
    DEBUG_SERIAL.println("Ready for flight!");
    DEBUG_SERIAL.println("Web tuning: Connect to FlightController WiFi, open http://192.168.4.1\n");
    DEBUG_SERIAL.println("Status: ARM | MODE | RC | AHRS | THR/YAW | R/P/Y | RAW_RC | MOTORS");
    DEBUG_SERIAL.println("----------------------------------------------------------------");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    uint32_t now_us = micros();
    uint32_t now_ms = millis();
    
    // Check for RC signal timeouts
    checkRCTimeouts();
    
    // Apply any PID updates from ESP32
    applyPIDConfig();
    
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

