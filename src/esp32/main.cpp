/**
 * ESP32-S3 - PID Tuning Web Server
 * Communicates with Teensy 4.1 via I2C
 * Provides web interface for PID parameter tuning
 */

#include <Arduino.h>
#include "modules/Config.h"
#include "modules/I2CComm.h"
#include "modules/WebServer.h"
#include "modules/LoRa_E32.h"

// LED timing
unsigned long lastLedToggle = 0;
bool ledState = false;
#define LED_ON_TIME  1000   // 1 second ON
#define LED_OFF_TIME 2000   // 2 seconds OFF

// Telemetry timing
unsigned long lastTelemetry = 0;
#define TELEMETRY_INTERVAL 100 // 10Hz telemetry rate

void setup() {
    // Initialize Serial
    DEBUG_SERIAL.begin(115200);
    delay(2000);
    
    DEBUG_SERIAL.println("\n╔════════════════════════════════════════════════════════════════╗");
    DEBUG_SERIAL.println("║    XIAO ESP32-S3 - Telemetry & PID Tuning Server             ║");
    DEBUG_SERIAL.println("║    I2C Master <-> Teensy 4.1 Slave                            ║");
    DEBUG_SERIAL.println("║    LoRa Telemetry: E32 433MHz                                 ║");
    DEBUG_SERIAL.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize LED
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
    DEBUG_SERIAL.println("[LED] Built-in RGB LED initialized (GPIO 48)");
    
    // Initialize LoRa module
    setupLoRa();
    
    // Initialize I2C
    setupI2CMaster();
    
    // Wait for Teensy to initialize as slave
    delay(1000);
    
    // Scan I2C bus for devices
    DEBUG_SERIAL.println("\n[I2C] Scanning bus...");
    int devicesFound = 0;
    for (uint8_t address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        uint8_t error = Wire.endTransmission();
        
        if (error == 0) {
            DEBUG_SERIAL.print("  Device found at 0x");
            if (address < 16) DEBUG_SERIAL.print("0");
            DEBUG_SERIAL.print(address, HEX);
            
            // Identify known devices
            if (address == TEENSY_I2C_ADDR) {
                DEBUG_SERIAL.print(" (Teensy 4.1 Flight Controller)");
            }
            DEBUG_SERIAL.println();
            devicesFound++;
        } else if (error == 4) {
            DEBUG_SERIAL.print("  Unknown error at 0x");
            if (address < 16) DEBUG_SERIAL.print("0");
            DEBUG_SERIAL.println(address, HEX);
        }
    }
    
    if (devicesFound == 0) {
        DEBUG_SERIAL.println("  WARNING: No I2C devices found!");
        DEBUG_SERIAL.println("  Check wiring: SDA=GPIO5, SCL=GPIO6");
    } else {
        DEBUG_SERIAL.print("  Total devices: ");
        DEBUG_SERIAL.println(devicesFound);
    }
    DEBUG_SERIAL.println();
    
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
    unsigned long now = millis();
    
    // LED Blinking: 1 sec ON, 2 sec OFF (3 sec total period)
    if (ledState) {
        // LED is ON
        if (now - lastLedToggle >= LED_ON_TIME) {
            digitalWrite(LED_BUILTIN, LOW);
            ledState = false;
            lastLedToggle = now;
        }
    } else {
        // LED is OFF
        if (now - lastLedToggle >= LED_OFF_TIME) {
            digitalWrite(LED_BUILTIN, HIGH);
            ledState = true;
            lastLedToggle = now;
        }
    }
    
    // Send telemetry via LoRa at 10Hz (first 10 seconds: text mode for testing)
    if (now - lastTelemetry >= TELEMETRY_INTERVAL) {
        lastTelemetry = now;
        
        // First 10 seconds: send simple text for debugging
        if (millis() < 10000) {
            static uint32_t testCount = 0;
            testCount++;
            String testMsg = "TEST " + String(testCount) + " - Uptime: " + String(millis()/1000) + "s";
            sendLoRaText(testMsg);
            DEBUG_SERIAL.println("[LoRa] Sent: " + testMsg);
            return;
        }
        
        // Build telemetry packet with SENSOR DATA (not PID)
        TelemetryPacket packet;
        packet.timestamp = millis();
        
        // Get sensor data (GPS + Altimeter) from Teensy
        SensorData sensors;
        TelemetryStatus telemetry;
        I2CResult sensorResult = requestSensorData(sensors);
        I2CResult telemetryResult = requestTelemetryStatus(telemetry);
        
        // Only use real data (I2C_OK), not cached
        if (sensorResult == I2C_OK) {
            // Pack GPS altitude into telemetry
            packet.altitude = sensors.baro_altitude;
            packet.roll_angle = sensors.latitude;   // Repurpose for lat
            packet.pitch_angle = sensors.longitude; // Repurpose for lon
            packet.yaw_angle = sensors.gps_altitude;
            
            // Use PID fields to send temp/pressure/sats (repurpose)
            packet.roll_kp = sensors.temperature;
            packet.roll_ki = sensors.pressure;
            packet.roll_kd = (float)sensors.satellites;
        } else {
            // I2C failed or cached - send zeros
            packet.altitude = 0.0f;
            packet.roll_angle = 0.0f;
            packet.pitch_angle = 0.0f;
            packet.yaw_angle = 0.0f;
            packet.roll_kp = 0.0f;
            packet.roll_ki = 0.0f;
            packet.roll_kd = 0.0f;
        }
        
        packet.pitch_kp = 0.0f; // Unused
        packet.pitch_ki = 0.0f; // Unused
        packet.pitch_kd = 0.0f; // Unused
        packet.yaw_kp = 0.0f;   // Unused
        packet.yaw_ki = 0.0f;   // Unused
        packet.yaw_kd = 0.0f;   // Unused
        
        packet.rssi = getLoRaRSSI();
        // FAIL-SAFE: Only report armed if telemetry is OK (real data)
        packet.armed = (telemetryResult == I2C_OK) ? telemetry.armed : 0;
        
        // Calculate checksum
        packet.checksum = calculateChecksum(packet);
        
        // Send binary packet via LoRa
        if (sendTelemetry(packet)) {
            static unsigned long lastPrint = 0;
            if (now - lastPrint >= 2000) {
                lastPrint = now;
                DEBUG_SERIAL.printf("[LoRa] Telemetry: Alt=%.1fm, Temp=%.1fC, Sats=%d\n", 
                                   packet.altitude, packet.roll_kp, (int)packet.roll_kd);
            }
        }
    }
    
    // Process DNS requests for captive portal
    handleWebServer();
    
    // Monitor WiFi AP status
    static unsigned long lastAPCheck = 0;
    if (now - lastAPCheck >= 5000) {
        lastAPCheck = now;
        uint8_t clients = WiFi.softAPgetStationNum();
        if (clients > 0) {
            DEBUG_SERIAL.print("[WiFi] Clients connected: ");
            DEBUG_SERIAL.println(clients);
        }
    }
    
    delay(1); // Small delay to prevent tight loop
}
