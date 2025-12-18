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

// External LoRa serial (defined in LoRa_E32.cpp)
extern HardwareSerial LoRaSerial;

// RGB LED status indicator (for ESP32-S3 addressable LED)
#define RGB_LED_PIN 38  // Addressable RGB LED on ESP32-S3
#define RGB_LED_COUNT 1

// RGB LED states
enum RGBState {
    RGB_GREEN,        // IMU OK
    RGB_RED,          // IMU not OK
    RGB_BLUE,         // RC not OK (IMU OK)
    RGB_RED_BLUE_ALT  // Both IMU and RC not OK
};

RGBState currentRGBState = RGB_RED;  // Start with RED until we know status
unsigned long lastRGBToggle = 0;
bool rgbAlternateState = false;

// DISABLED: WS2812B bit-banging with noInterrupts() KILLS WiFi
// Use FastLED or Adafruit_NeoPixel (RMT-based) instead
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
    // TODO: Implement with RMT peripheral instead of bit-banging
    // For now, disabled to allow stable WiFi
    (void)r; (void)g; (void)b; // Suppress warnings
}

// DISABLED: Doing I2C inside loop + noInterrupts() LED updates kills WiFi
void updateRGBLED() {
    // TODO: Move to FreeRTOS task with cached telemetry and RMT-based LED
    // For now, disabled completely to allow stable WiFi
}

// Telemetry timing
unsigned long lastTelemetry = 0;
#define TELEMETRY_INTERVAL 100 // 10Hz telemetry rate

void setup() {
    // Initialize Serial
    DEBUG_SERIAL.begin(115200);
    delay(2000);
    
    DEBUG_SERIAL.println("\n╔════════════════════════════════════════════════════════════════ ╗");
    DEBUG_SERIAL.println("  ║    ESP32-S3 - Telemetry & PID Tuning Server                      ║");
    DEBUG_SERIAL.println("  ║    I2C Master <-> Teensy 4.1 Slave                               ║");
    DEBUG_SERIAL.println("  ║    LoRa Telemetry: E32 433MHz                                    ║");
    DEBUG_SERIAL.println("  ╚══════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize RGB LED (start with RED until status known)
    pinMode(RGB_LED_PIN, OUTPUT);
    setRGB(20, 0, 0);  // Red on boot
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
        DEBUG_SERIAL.println("  Angle Kp: " + String(currentPID.angle_kp, 2));
        DEBUG_SERIAL.println("  Angle Ki: " + String(currentPID.angle_ki, 3));
        DEBUG_SERIAL.println("  Rate R/P Kp: " + String(currentPID.rate_kp_roll_pitch, 3));
        DEBUG_SERIAL.println("  Rate R/P Ki: " + String(currentPID.rate_ki_roll_pitch, 3));
        DEBUG_SERIAL.println("  Rate R/P Kd: " + String(currentPID.rate_kd_roll_pitch, 4));
        DEBUG_SERIAL.println("  Yaw Rate Kp: " + String(currentPID.yaw_rate_kp, 3));
        DEBUG_SERIAL.println("  Yaw Rate Ki: " + String(currentPID.yaw_rate_ki, 3));
        DEBUG_SERIAL.println("  Yaw Rate Kd: " + String(currentPID.yaw_rate_kd, 4));
        DEBUG_SERIAL.println("  dt: " + String(currentPID.dt, 3));
    } else {
        DEBUG_SERIAL.println("  Using default values");
    }
    
    DEBUG_SERIAL.println("\n✓ System Ready!");
    DEBUG_SERIAL.println("Connect to WiFi and open: http://192.168.4.1\n");
}

void loop() {
    unsigned long now = millis();

    // RGB LED DISABLED - noInterrupts() was killing WiFi
    // TODO: Re-implement with FastLED/RMT in separate task
    
    // Send telemetry via LoRa at 10Hz (first 10 seconds: text mode for testing at 1Hz)
    if (now - lastTelemetry >= TELEMETRY_INTERVAL) {
        lastTelemetry = now;
        
        // First 10 seconds: send simple text for debugging (1 per second only)
        if (millis() < 10000) {
            static uint32_t testCount = 0;
            static unsigned long lastTest = 0;
            if (now - lastTest >= 1000) { // Only once per second
                lastTest = now;
                testCount++;
                char testMsg[64];
                snprintf(testMsg, sizeof(testMsg), "TEST %u - Uptime: %lus", testCount, millis()/1000);
                // LoRa uses HardwareSerial.println internally, avoid String wrapper
                LoRaSerial.println(testMsg);
                DEBUG_SERIAL.printf("[LoRa] Sent: %s\n", testMsg);
            }
            // DO NOT RETURN - must call handleWebServer() below!
        } else {
            // Build telemetry packet with SENSOR DATA (not PID)
            // CRITICAL: Zero-initialize ALL structs to prevent garbage reads
            TelemetryPacket packet = {};
            SensorData sensors = {};
            TelemetryStatus telemetry = {};
            
            packet.timestamp = millis();
            
            // Get sensor data (GPS + Altimeter) from Teensy
            I2CResult sensorResult = requestSensorData(sensors);
            I2CResult telemetryResult = requestTelemetryStatus(telemetry);
            
            // CRITICAL: Only use data if I2C_OK - never trust partial/cached data for LoRa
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
            }
            // else: already zeroed, send zeros
            
            // CRITICAL: Only trust armed status if telemetry is OK
            if (telemetryResult == I2C_OK) {
                packet.armed = telemetry.armed ? 1 : 0;
            }
            // else: already zeroed (disarmed)
            
            packet.rssi = getLoRaRSSI();
            
            // Calculate checksum
            packet.checksum = calculateChecksum(packet);
            
            // Send binary packet via LoRa (packet is copied by value, safe for async)
            if (sendTelemetry(packet)) {
                static unsigned long lastPrint = 0;
                if (now - lastPrint >= 2000) {
                    lastPrint = now;
                    DEBUG_SERIAL.printf("[LoRa] Telemetry: Alt=%.1fm, Temp=%.1fC, Sats=%d\n", 
                                       packet.altitude, packet.roll_kp, (int)packet.roll_kd);
                }
            }
        } // End of else (after 10 seconds)
    }
    
    // Process DNS requests for captive portal
    handleWebServer();
    
    // Monitor WiFi AP status and memory health
    static unsigned long lastAPCheck = 0;
    if (now - lastAPCheck >= 5000) {
        lastAPCheck = now;
        uint8_t clients = WiFi.softAPgetStationNum();
        DEBUG_SERIAL.printf("[Health] Free heap: %d | Min heap: %d | Clients: %d\n",
            ESP.getFreeHeap(), ESP.getMinFreeHeap(), clients);
    }
    
    yield(); // Let WiFi task run
}
