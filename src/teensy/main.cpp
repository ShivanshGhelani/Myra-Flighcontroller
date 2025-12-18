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

// I2C1 command buffer
volatile uint8_t i2cCommand = 0;
volatile bool i2cCommandReady = false;
volatile uint8_t lastI2CCommand = 0;  // Track last command for ACK response

// CRITICAL FIX #1: Race condition protection for PID updates
// Interrupt writes to pendingPIDConfig, main loop safely applies it
volatile bool pidUpdatePending = false;
PIDConfig pendingPIDConfig;

// ============================================================================
// I2C1 SLAVE HANDLERS (ESP32-S3 Communication)
// ============================================================================

void onI2C1Request() {
    // ESP32 requests data
    if (i2cCommand == CMD_GET_PID) {
        // Send current PID values
        Wire1.write((uint8_t*)&currentPIDConfig, sizeof(currentPIDConfig));
    } else if (i2cCommand == CMD_GET_HEALTH) {
        // Send system health status
        SystemHealth health;
        health.ahrs_ok = ahrs_updated;     // AHRS updating (from AHRS module)
        health.rc_ok = isRCValid();        // RC signal valid
        health.armed = isArmed();          // Armed state
        health.reserved = 0;
        Wire1.write((uint8_t*)&health, sizeof(health));
    } else if (i2cCommand == CMD_GET_TELEMETRY) {
        // Send atomic telemetry status (SINGLE SOURCE OF TRUTH)
        TelemetryStatus telemetry;
        telemetry.armed = isArmed();       // Armed state
        telemetry.ahrs_ok = ahrs_updated;  // AHRS updating (from AHRS module)
        telemetry.rc_ok = isRCValid();     // RC signal valid
        
        // Get GPS valid status
        GPSData gps = getGPSData();
        telemetry.gps_valid = gps.valid;
        
        Wire1.write((uint8_t*)&telemetry, sizeof(telemetry));
        
        // Debug log disabled
    } else if (i2cCommand == CMD_GET_SENSORS) {
        // Send sensor data (GPS + Barometer)
        SensorData sensors;
        
        // Get GPS data
        GPSData gps = getGPSData();
        sensors.gps_valid = gps.valid;
        sensors.latitude = gps.latitude;
        sensors.longitude = gps.longitude;
        sensors.gps_altitude = gps.altitude;
        sensors.satellites = gps.satellites;
        
        // Get barometer data
        sensors.baro_altitude = barometer.getAltitude();
        sensors.altitude_agl = getFusedAltitude();  // Height above ground (AGL)
        sensors.temperature = barometer.getTemperature();
        sensors.pressure = barometer.getPressure();
        
        Wire1.write((uint8_t*)&sensors, sizeof(sensors));
        
        // Debug log disabled
    } else if (i2cCommand == CMD_SET_PID || lastI2CCommand == CMD_SET_PID) {
        // Acknowledge PID update
        Wire1.write(CMD_ACK);
    } else if (i2cCommand == CMD_SAVE_PID || lastI2CCommand == CMD_SAVE_PID) {
        // Acknowledge save command (use lastI2CCommand to handle timing issues)
        // Refuse SD writes while armed to avoid control-loop stalls.
        Wire1.write(isArmed() ? CMD_NACK : CMD_ACK);
    }
}

void onI2C1Receive(int numBytes) {
    if (numBytes == 0) return;
    
    // First byte is always command
    i2cCommand = Wire1.read();
    lastI2CCommand = i2cCommand;  // Save for ACK response
    
    if (i2cCommand == CMD_SET_PID && numBytes == sizeof(PIDConfig) + 1) {
        // CRITICAL FIX #1: Store in pending buffer, apply in main loop (race-safe)
        // Interrupt context should NEVER modify PID values directly
        uint8_t* ptr = (uint8_t*)&pendingPIDConfig;
        for (size_t i = 0; i < sizeof(PIDConfig); i++) {
            if (Wire1.available()) {
                ptr[i] = Wire1.read();
            }
        }
        
        // Signal main loop to apply changes safely
        pidUpdatePending = true;
        i2cCommandReady = true;
    } else if (i2cCommand == CMD_SAVE_PID) {
        // Save PID to SD card
        i2cCommandReady = true;
    }
    
    // Clear any remaining bytes
    while (Wire1.available()) {
        Wire1.read();
    }
}

// ============================================================================
// LED STATUS INDICATOR
// ============================================================================
enum LEDState {
    LED_FAST_BLINK,    // Fast blink on boot until data received
    LED_SOLID,         // Solid ON when all OK (IMU, baro, RC)
    LED_SLOW_BLINK     // Slow blink when RC not OK
};

LEDState ledState = LED_FAST_BLINK;
unsigned long ledLastToggle = 0;
bool ledOn = false;
bool systemDataReceived = false;  // Track if we've received initial sensor data

void updateLED() {
    unsigned long now = millis();
    
    // Determine LED state based on system health
    // After boot (systemDataReceived=true), check RC status only
    if (!systemDataReceived) {
        ledState = LED_FAST_BLINK;  // Boot/initialization
    } else if (!isRCValid()) {
        ledState = LED_SLOW_BLINK;  // RC not connected
    } else {
        ledState = LED_SOLID;  // All systems OK
    }
    
    // Update LED based on state
    switch (ledState) {
        case LED_FAST_BLINK:
            if (now - ledLastToggle >= 100) {  // 100ms = fast blink
                ledLastToggle = now;
                ledOn = !ledOn;
                digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
            }
            break;
        case LED_SLOW_BLINK:
            if (now - ledLastToggle >= 500) {  // 500ms = slow blink
                ledLastToggle = now;
                ledOn = !ledOn;
                digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
            }
            break;
        case LED_SOLID:
            digitalWrite(LED_BUILTIN, HIGH);
            ledOn = true;
            break;
    }
}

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
    // Initialize builtin LED for status indication
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
    
    // Initialize USB Serial for debugging
    DEBUG_SERIAL.begin(DEBUG_BAUD);
    delay(2000); // Wait for USB to stabilize
    
    // DEBUG_SERIAL.println("\n╔════════════════════════════════════════════════════════════════╗");
    // DEBUG_SERIAL.println("║         Teensy 4.1 - Flight Controller (Fusion V2)           ║");
    // DEBUG_SERIAL.println("║    9DOF AHRS + Baro + GPS + RC + PID @ 100Hz                 ║");
    // DEBUG_SERIAL.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize I2C buses FIRST (before any sensors)
    Wire.begin();        // Wire for ICM-20948 (SDA=18, SCL=19)
    Wire.setClock(400000);  // 400kHz - MAX speed for DMP @ 200Hz (CRITICAL!)
    Wire1.begin(I2C1_ESP32_ADDRESS);  // Wire1 as SLAVE for ESP32 (SDA=17, SCL=16)
    Wire1.onRequest(onI2C1Request);
    Wire1.onReceive(onI2C1Receive);
    Wire2.begin();       // Wire2 for MS5611 (SDA=25, SCL=24)
    Wire2.setClock(100000); // 100kHz - barometer not critical, saves CPU
    delay(100);  // Allow I2C buses to stabilize
    // DEBUG_SERIAL.println("✓ I2C buses initialized (Wire @ 400kHz, Wire1 @ slave 0x50, Wire2 @ 100kHz)");
    
    // Initialize SD card and load PID config
    if (setupSDCard()) {
        loadPIDConfig(currentPIDConfig);
    } else {
        // Use default values from Config.h
        currentPIDConfig.angle_kp = ANGLE_KP;
        currentPIDConfig.angle_ki = ANGLE_KI;
        currentPIDConfig.rate_kp_roll_pitch = RATE_KP_ROLL_PITCH;
        currentPIDConfig.rate_ki_roll_pitch = RATE_KI_ROLL_PITCH;
        currentPIDConfig.rate_kd_roll_pitch = RATE_KD_ROLL_PITCH;
        currentPIDConfig.yaw_rate_kp = YAW_RATE_KP;
        currentPIDConfig.yaw_rate_ki = YAW_RATE_KI;
        currentPIDConfig.yaw_rate_kd = YAW_RATE_KD;
        currentPIDConfig.dt = CONTROL_LOOP_DT;
    }
    
    // Initialize all modules
    setupRC();
    setupGPS();     // GPS on Serial5 @ 38400 baud
    setupFlightController();  // This will initialize AHRS and barometer
    
    // Apply loaded PID config to controllers with SAFETY CONSTRAINTS
    extern float angle_loop_kp;
    extern float angle_loop_ki;
    angle_loop_kp = constrain(currentPIDConfig.angle_kp, 0.0f, 10.0f);
    angle_loop_ki = constrain(currentPIDConfig.angle_ki, 0.0f, 1.0f);
    
    pid_roll_rate.kp = constrain(currentPIDConfig.rate_kp_roll_pitch, 0.0f, 2.0f);
    pid_roll_rate.ki = constrain(currentPIDConfig.rate_ki_roll_pitch, 0.0f, 0.5f);
    pid_roll_rate.kd = constrain(currentPIDConfig.rate_kd_roll_pitch, 0.0f, 0.1f);
    pid_pitch_rate.kp = constrain(currentPIDConfig.rate_kp_roll_pitch, 0.0f, 2.0f);
    pid_pitch_rate.ki = constrain(currentPIDConfig.rate_ki_roll_pitch, 0.0f, 0.5f);
    pid_pitch_rate.kd = constrain(currentPIDConfig.rate_kd_roll_pitch, 0.0f, 0.1f);
    pid_yaw_rate.kp = constrain(currentPIDConfig.yaw_rate_kp, 0.0f, 2.0f);
    pid_yaw_rate.ki = constrain(currentPIDConfig.yaw_rate_ki, 0.0f, 0.5f);
    pid_yaw_rate.kd = constrain(currentPIDConfig.yaw_rate_kd, 0.0f, 0.1f);
    
    // Note: PID values already printed by loadPIDConfig() in SDStorage.cpp
    
    setupMotors();
    
    // Mark that system has received initial data
    systemDataReceived = true;
    
    // DEBUG_SERIAL.println("\n✓ All systems initialized");
    // DEBUG_SERIAL.println("\n🚁 READY FOR FLIGHT! 🚁");
    // DEBUG_SERIAL.println("\nStatus Format:");
    // DEBUG_SERIAL.println("ARM/DIS | MODE | RC | IMU | MAG | BARO | GPS | R/P/Y | Alt | Temp | Mag");
    // DEBUG_SERIAL.println("========================================================================\n");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
    uint32_t now_us = micros();
    uint32_t now_ms = millis();
    
    // Handle I2C commands (non-blocking)
    if (i2cCommandReady) {
        i2cCommandReady = false;
        
        if (i2cCommand == CMD_SET_PID) {
            // PID update already logged in onI2C1Receive handler
        } else if (i2cCommand == CMD_SAVE_PID) {
            if (isArmed()) {
                DEBUG_SERIAL.println("\n[SAVE] ✗ REFUSED: Disarm before saving PID to SD");
            } else {
                if (savePIDConfig(currentPIDConfig)) {
                    DEBUG_SERIAL.println("\n[SAVE] ✓ PID config saved to SD card");
                } else {
                    DEBUG_SERIAL.println("\n[SAVE] ✗ ERROR: Failed to save PID config");
                }
            }
        }
    }
    
    // Update LED status indicator
    updateLED();
    
    // Check for RC signal timeouts
    checkRCTimeouts();
    
    // Update GPS data (non-blocking)
    updateGPS();

    // Advance barometer conversion pipeline (non-blocking)
    // Keeps barometer.getAltitude()/getPressure()/getTemperature() fresh without stalling controlLoop.
    barometer.update();
    
    // CRITICAL FIX #1: Apply pending PID updates BEFORE control loop (race-safe)
    if (pidUpdatePending) {
        noInterrupts();  // Atomic copy from pending buffer
        
        // Apply cascaded PID gains with SAFETY CONSTRAINTS
        extern float angle_loop_kp;
        extern float angle_loop_ki;
        angle_loop_kp = constrain(pendingPIDConfig.angle_kp, 0.0f, 10.0f);
        angle_loop_ki = constrain(pendingPIDConfig.angle_ki, 0.0f, 1.0f);
        
        // Rate loop parameters
        pid_roll_rate.kp = constrain(pendingPIDConfig.rate_kp_roll_pitch, 0.0f, 2.0f);
        pid_roll_rate.ki = constrain(pendingPIDConfig.rate_ki_roll_pitch, 0.0f, 0.5f);
        pid_roll_rate.kd = constrain(pendingPIDConfig.rate_kd_roll_pitch, 0.0f, 0.1f);
        pid_pitch_rate.kp = constrain(pendingPIDConfig.rate_kp_roll_pitch, 0.0f, 2.0f);
        pid_pitch_rate.ki = constrain(pendingPIDConfig.rate_ki_roll_pitch, 0.0f, 0.5f);
        pid_pitch_rate.kd = constrain(pendingPIDConfig.rate_kd_roll_pitch, 0.0f, 0.1f);
        pid_yaw_rate.kp = constrain(pendingPIDConfig.yaw_rate_kp, 0.0f, 2.0f);
        pid_yaw_rate.ki = constrain(pendingPIDConfig.yaw_rate_ki, 0.0f, 0.5f);
        pid_yaw_rate.kd = constrain(pendingPIDConfig.yaw_rate_kd, 0.0f, 0.1f);
        
        // Write constrained values to currentPIDConfig for SD save
        currentPIDConfig.angle_kp = angle_loop_kp;
        currentPIDConfig.angle_ki = angle_loop_ki;
        currentPIDConfig.rate_kp_roll_pitch = pid_roll_rate.kp;
        currentPIDConfig.rate_ki_roll_pitch = pid_roll_rate.ki;
        currentPIDConfig.rate_kd_roll_pitch = pid_roll_rate.kd;
        currentPIDConfig.yaw_rate_kp = pid_yaw_rate.kp;
        currentPIDConfig.yaw_rate_ki = pid_yaw_rate.ki;
        currentPIDConfig.yaw_rate_kd = pid_yaw_rate.kd;
        
        pidUpdatePending = false;
        interrupts();
        
        // Print confirmation
        DEBUG_SERIAL.println("\\n[PID UPDATE] New values from ESP32:");
        DEBUG_SERIAL.printf("  Angle: Kp=%.2f Ki=%.3f\\n", angle_loop_kp, angle_loop_ki);
        DEBUG_SERIAL.printf("  Rate R/P: Kp=%.3f Ki=%.3f Kd=%.4f\\n", 
                           pid_roll_rate.kp, pid_roll_rate.ki, pid_roll_rate.kd);
        DEBUG_SERIAL.printf("  Rate Yaw: Kp=%.3f Ki=%.3f Kd=%.4f\\n", 
                           pid_yaw_rate.kp, pid_yaw_rate.ki, pid_yaw_rate.kd);
    }
    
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
    
    // TEMP: Motor debug at 10Hz (tilt test)
    // This replaces the PID heartbeat so the console is readable while diagnosing flips.
    static unsigned long lastMotorPrint = 0;
    if (now_ms - lastMotorPrint >= 100) {
        lastMotorPrint = now_ms;
        if (isArmed() && isRCValid()) {
            extern uint16_t motor_fl, motor_fr, motor_rr, motor_rl;
            DEBUG_SERIAL.printf("[MOT] FL:%u FR:%u RR:%u RL:%u | thr:%.2f\n",
                               motor_fl, motor_fr, motor_rr, motor_rl, rc_throttle_input);
        }
    }
}

