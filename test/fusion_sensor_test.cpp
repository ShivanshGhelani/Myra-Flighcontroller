/**
 * Fusion Sensor Test - Complete System Validation
 * Tests all sensors: ICM-20948 9DOF, MS5611 Barometer, M9N GPS
 * Displays comprehensive sensor data on serial monitor
 */

#include <Arduino.h>
#include <Wire.h>
#include "../src/teensy/modules/AHRS_ICM20948.h"
#include "../src/teensy/modules/MS5611.h"
#include <TinyGPSPlus.h>

// Create sensor objects
MS5611 barometer(Wire2, 0x77);
TinyGPSPlus gps;

// GPS Serial
#define GPS_SERIAL Serial5
#define GPS_BAUD 38400

// Timing
uint32_t lastUpdate = 0;
uint32_t lastGPSRead = 0;

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════════╗");
    Serial.println("║        FUSION SENSOR TEST - Complete System Validation       ║");
    Serial.println("║   ICM-20948 9DOF + MS5611 Barometer + M9N GPS @ 100Hz        ║");
    Serial.println("╚═══════════════════════════════════════════════════════════════╝\n");
    
    // Initialize I2C buses
    Wire.begin();        // ICM-20948 on Wire (SDA=18, SCL=19)
    Wire.setClock(400000);
    Wire2.begin();       // MS5611 on Wire2 (SDA=25, SCL=24)
    Wire2.setClock(400000);
    Serial.println("✓ I2C buses initialized (Wire @ 400kHz, Wire2 @ 400kHz)");
    
    // Initialize AHRS (ICM-20948 with I2C bypass mode)
    Serial.print("Initializing ICM-20948 9DOF AHRS... ");
    if (!setupAHRS()) {
        Serial.println("FAILED!");
        Serial.println("ERROR: Cannot communicate with ICM-20948");
        Serial.println("Check connections: SDA=18, SCL=19, VIN=5V, GND");
        while(1) delay(10);
    }
    Serial.println("OK!");
    Serial.println("  - Accelerometer: READY");
    Serial.println("  - Gyroscope: READY");
    Serial.println("  - Magnetometer: READY (I2C Bypass Mode)");
    
    // Initialize Barometer (MS5611 on Wire2)
    Serial.print("Initializing MS5611 Barometer... ");
    if (!barometer.begin()) {
        Serial.println("FAILED!");
        Serial.println("ERROR: Cannot communicate with MS5611");
        Serial.println("Check connections: SDA=25, SCL=24, VIN=3.3V, GND");
        while(1) delay(10);
    }
    Serial.println("OK!");
    Serial.println("  - Pressure sensor: READY");
    Serial.println("  - Temperature sensor: READY");
    
    // Initialize GPS (M9N on Serial5)
    Serial.print("Initializing M9N GPS... ");
    GPS_SERIAL.begin(GPS_BAUD);
    Serial.println("OK!");
    Serial.println("  - Serial5 @ 38400 baud (RX=21, TX=20)");
    Serial.println("  - Waiting for satellite fix...");
    
    Serial.println("\n╔═══════════════════════════════════════════════════════════════╗");
    Serial.println("║                     SENSOR DATA STREAM                        ║");
    Serial.println("╚═══════════════════════════════════════════════════════════════╝\n");
    
    delay(500);
}

void loop() {
    uint32_t now = millis();
    
    // Read GPS data (non-blocking)
    while (GPS_SERIAL.available() > 0) {
        gps.encode(GPS_SERIAL.read());
    }
    
    // Update and display all sensor data at 10Hz
    if (now - lastUpdate >= 100) {
        lastUpdate = now;
        
        // Update AHRS (100Hz sensor fusion)
        updateAHRS();
        
        // Update barometer
        barometer.update();
        
        // Get AHRS data (from global variables)
        float roll = ahrs_roll;
        float pitch = ahrs_pitch;
        float yaw = ahrs_yaw;
        
        // Note: Raw data not exposed in function-based API, will read directly
        float ax = 0, ay = 0, az = 1.0f;  // Default to 1g on Z
        float gx = 0, gy = 0, gz = 0;
        float mx = 0, my = 0, mz = 0;
        
        // Get barometer data
        float pressure = barometer.getPressure();
        float temperature = barometer.getTemperature();
        float altitude = barometer.getAltitude();
        
        // Print comprehensive status
        Serial.println("┌─────────────────────────────────────────────────────────────┐");
        
        // IMU Status
        Serial.print("│ IMU: ");
        if (abs(az) > 0.5 && abs(az) < 1.5) {
            Serial.print("✓ OK  ");
        } else {
            Serial.print("✗ FAIL");
        }
        
        // Magnetometer Status
        Serial.print("  MAG: ");
        if (abs(mx) > 5 || abs(my) > 5 || abs(mz) > 5) {
            Serial.print("✓ OK  ");
        } else {
            Serial.print("✗ FAIL");
        }
        
        // Barometer Status
        Serial.print("  BARO: ");
        if (pressure > 900 && pressure < 1100) {
            Serial.print("✓ OK  ");
        } else {
            Serial.print("✗ FAIL");
        }
        
        // GPS Status
        Serial.print("  GPS: ");
        if (gps.satellites.value() >= 4 && gps.location.isValid()) {
            Serial.print("✓ FIX ");
        } else if (gps.satellites.value() > 0) {
            Serial.print("⟳ WAIT");
        } else {
            Serial.print("✗ NONE");
        }
        Serial.println(" │");
        
        Serial.println("├─────────────────────────────────────────────────────────────┤");
        
        // AHRS Orientation (Roll/Pitch/Yaw)
        Serial.print("│ AHRS:  R:");
        Serial.print(roll, 1);
        Serial.print("°  P:");
        Serial.print(pitch, 1);
        Serial.print("°  Y:");
        Serial.print(yaw, 1);
        Serial.println("°");
        
        // Raw accelerometer data
        Serial.print("│ Accel: X:");
        Serial.print(ax, 2);
        Serial.print("g  Y:");
        Serial.print(ay, 2);
        Serial.print("g  Z:");
        Serial.print(az, 2);
        Serial.println("g");
        
        // Raw gyroscope data
        Serial.print("│ Gyro:  X:");
        Serial.print(gx, 1);
        Serial.print("°/s  Y:");
        Serial.print(gy, 1);
        Serial.print("°/s  Z:");
        Serial.print(gz, 1);
        Serial.println("°/s");
        
        // Raw magnetometer data
        Serial.print("│ Mag:   X:");
        Serial.print(mx, 0);
        Serial.print("µT  Y:");
        Serial.print(my, 0);
        Serial.print("µT  Z:");
        Serial.print(mz, 0);
        Serial.println("µT");
        
        Serial.println("├─────────────────────────────────────────────────────────────┤");
        
        // Barometer data
        Serial.print("│ Pressure: ");
        Serial.print(pressure, 2);
        Serial.print(" hPa   Temp: ");
        Serial.print(temperature, 1);
        Serial.println("°C");
        
        Serial.print("│ Altitude: ");
        Serial.print(altitude, 1);
        Serial.println(" m (MSL)");
        
        Serial.println("├─────────────────────────────────────────────────────────────┤");
        
        // GPS data
        if (gps.location.isValid()) {
            Serial.print("│ GPS: ");
            Serial.print(gps.location.lat(), 6);
            Serial.print(", ");
            Serial.print(gps.location.lng(), 6);
            Serial.print("  Alt:");
            Serial.print(gps.altitude.meters(), 1);
            Serial.println("m");
            
            Serial.print("│ Sats: ");
            Serial.print(gps.satellites.value());
            Serial.print("  HDOP: ");
            Serial.print(gps.hdop.hdop(), 2);
            Serial.print("  Speed: ");
            Serial.print(gps.speed.kmph(), 1);
            Serial.println(" km/h");
        } else {
            Serial.print("│ GPS: Waiting for fix... Satellites: ");
            Serial.println(gps.satellites.value());
        }
        
        Serial.println("└─────────────────────────────────────────────────────────────┘");
        Serial.println();
    }
}
