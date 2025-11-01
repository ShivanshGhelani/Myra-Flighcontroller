/**
 * ESP32-S3 - PID Tuning Web Server
 * Communicates with Teensy 4.1 via I2C
 * Provides web interface for PID parameter tuning
 */

#include <Arduino.h>
#include "modules/Config.h"
#include "modules/I2CComm.h"
#include "modules/WebServer.h"

void setup() {
    // Initialize Serial
    DEBUG_SERIAL.begin(115200);
    delay(2000);
    
    DEBUG_SERIAL.println("\n╔════════════════════════════════════════════════════════════════╗");
    DEBUG_SERIAL.println("║         ESP32-S3 - PID Tuning Web Server                      ║");
    DEBUG_SERIAL.println("║    I2C Master <-> Teensy 4.1 Slave                            ║");
    DEBUG_SERIAL.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize I2C
    setupI2CMaster();
    
    // Initialize Web Server
    setupWebServer();
    
    // Request initial PID values from Teensy
    delay(3000); // Wait for Teensy to boot and load from SD
    DEBUG_SERIAL.println("\n[Startup] Requesting PID values from Teensy...");
    if (requestPIDValues(currentPID)) {
        DEBUG_SERIAL.println("  Pitch/Roll Kp: " + String(currentPID.pitch_roll_kp, 2));
        DEBUG_SERIAL.println("  Pitch/Roll Ki: " + String(currentPID.pitch_roll_ki, 2));
        DEBUG_SERIAL.println("  Pitch/Roll Kd: " + String(currentPID.pitch_roll_kd, 2));
        DEBUG_SERIAL.println("  Yaw Kp: " + String(currentPID.yaw_kp, 2));
        DEBUG_SERIAL.println("  Yaw Ki: " + String(currentPID.yaw_ki, 2));
        DEBUG_SERIAL.println("  Yaw Kd: " + String(currentPID.yaw_kd, 2));
        DEBUG_SERIAL.println("  dt: " + String(currentPID.dt, 3));
    } else {
        DEBUG_SERIAL.println("  Using default values");
    }
    
    DEBUG_SERIAL.println("\n✓ System Ready!");
    DEBUG_SERIAL.println("Connect to WiFi and open: http://192.168.4.1\n");
}

void loop() {
    // Nothing to do - AsyncWebServer handles everything
    delay(1000);
}
