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

// WS2812B RGB control - conservative timing that should work
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
    pinMode(RGB_LED_PIN, OUTPUT);
    digitalWrite(RGB_LED_PIN, LOW);
    delayMicroseconds(500);  // Long reset to be sure
    
    // Send 24 bits: G, R, B (WS2812B order)
    uint32_t color = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
    
    // Use slower but reliable timing
    noInterrupts();
    for (int i = 23; i >= 0; i--) {
        if (color & (1 << i)) {
            // '1' bit
            digitalWrite(RGB_LED_PIN, HIGH);
            delayMicroseconds(1);  // T1H
            digitalWrite(RGB_LED_PIN, LOW);
            delayMicroseconds(1);  // T1L
        } else {
            // '0' bit
            digitalWrite(RGB_LED_PIN, HIGH);
            delayMicroseconds(0);  // T0H (shorter)
            digitalWrite(RGB_LED_PIN, LOW);
            delayMicroseconds(1);  // T0L (longer)
        }
    }
    interrupts();
    
    // Keep LOW after transmission
    digitalWrite(RGB_LED_PIN, LOW);
    delayMicroseconds(500);  // Final reset
}

void updateRGBLED() {
    unsigned long now = millis();
    
    // Query telemetry to get status
    TelemetryStatus telemetry;
    I2CResult result = requestTelemetryStatus(telemetry);
    
    // Determine RGB state (don't consider GPS)
    bool imu_ok = (result == I2C_OK) && telemetry.ahrs_ok;
    bool rc_ok = (result == I2C_OK) && telemetry.rc_ok;
    
    // Debug output occasionally
    static unsigned long lastDebug = 0;
    if (now - lastDebug >= 5000) {
        lastDebug = now;
        DEBUG_SERIAL.printf("[RGB] I2C=%d IMU=%d RC=%d State=", result, imu_ok, rc_ok);
        if (!imu_ok && !rc_ok) DEBUG_SERIAL.println("RED-BLUE-ALT");
        else if (!imu_ok) DEBUG_SERIAL.println("RED");
        else if (!rc_ok) DEBUG_SERIAL.println("BLUE");
        else DEBUG_SERIAL.println("GREEN");
    }
    
    if (!imu_ok && !rc_ok) {
        currentRGBState = RGB_RED_BLUE_ALT;
    } else if (!imu_ok) {
        currentRGBState = RGB_RED;
    } else if (!rc_ok) {
        currentRGBState = RGB_BLUE;
    } else {
        currentRGBState = RGB_GREEN;
    }
    
    // Update LED based on state
    switch (currentRGBState) {
        case RGB_GREEN:
            setRGB(0, 20, 0);  // Green (low brightness)
            break;
        case RGB_RED:
            setRGB(20, 0, 0);  // Red
            break;
        case RGB_BLUE:
            setRGB(0, 0, 20);  // Blue
            break;
        case RGB_RED_BLUE_ALT:
            // Fast alternating red-blue (200ms each)
            if (now - lastRGBToggle >= 200) {
                lastRGBToggle = now;
                rgbAlternateState = !rgbAlternateState;
                if (rgbAlternateState) {
                    setRGB(20, 0, 0);  // Red
                } else {
                    setRGB(0, 0, 20);  // Blue
                }
            }
            break;
    }
}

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
    
    // Update RGB LED status indicator (every 200ms for alternating check)
    static unsigned long lastRGBUpdate = 0;
    if (now - lastRGBUpdate >= 200) {
        lastRGBUpdate = now;
        updateRGBLED();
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
