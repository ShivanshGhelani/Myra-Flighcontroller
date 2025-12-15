/**
 * Teensy 4.1 - I2C1 Scanner Test (Master Mode)
 * Scans I2C1 bus (SDA=17, SCL=16) to find ESP32-S3
 * Use this to verify wiring BEFORE running slave mode
 */

#include <Arduino.h>
#include <Wire.h>

#define I2C1_SDA_PIN    17
#define I2C1_SCL_PIN    16

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
    Serial.println("║         Teensy 4.1 - I2C1 Bus Scanner                        ║");
    Serial.println("║    Wire1: SDA=GPIO17, SCL=GPIO16                              ║");
    Serial.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize Wire1 as master (for scanning)
    Wire1.begin();
    Wire1.setClock(100000); // 100kHz
    
    Serial.println("✓ I2C1 Master initialized (100kHz)");
    Serial.println("\nScanning I2C1 bus...\n");
    
    int devicesFound = 0;
    for (uint8_t address = 1; address < 127; address++) {
        Wire1.beginTransmission(address);
        uint8_t error = Wire1.endTransmission();
        
        if (error == 0) {
            Serial.print("  Device found at 0x");
            if (address < 16) Serial.print("0");
            Serial.print(address, HEX);
            Serial.println();
            devicesFound++;
        } else if (error == 4) {
            Serial.print("  Unknown error at 0x");
            if (address < 16) Serial.print("0");
            Serial.println(address, HEX);
        }
        
        delay(5); // Small delay between probes
    }
    
    Serial.println("\n" + String(devicesFound) + " device(s) found.");
    
    if (devicesFound == 0) {
        Serial.println("\nWARNING: No devices found!");
        Serial.println("Check wiring:");
        Serial.println("  Teensy SDA1 (pin 17) <-> ESP32 GPIO5");
        Serial.println("  Teensy SCL1 (pin 16) <-> ESP32 GPIO6");
        Serial.println("  Common GND between boards");
    }
    
    Serial.println("\nScan complete. Resetting in 5 seconds...");
    delay(5000);
    
    // Reset to run again
    Serial.println("Restarting scan...\n");
}

void loop() {
    // Continuous scanning
    static unsigned long lastScan = 0;
    
    if (millis() - lastScan >= 3000) {
        lastScan = millis();
        
        Serial.println("\n--- Scanning I2C1 bus ---");
        int count = 0;
        
        for (uint8_t address = 1; address < 127; address++) {
            Wire1.beginTransmission(address);
            if (Wire1.endTransmission() == 0) {
                Serial.print("0x");
                if (address < 16) Serial.print("0");
                Serial.print(address, HEX);
                Serial.print(" ");
                count++;
            }
        }
        
        if (count == 0) {
            Serial.print("No devices");
        }
        Serial.println();
    }
    
    delay(100);
}
