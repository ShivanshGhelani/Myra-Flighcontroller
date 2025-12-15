/**
 * Teensy 4.1 - I2C1 Slave Test
 * Acts as I2C slave on Wire1 (SDA=17, SCL=16) for ESP32-S3 master
 * This tests if the Teensy can respond to the ESP32's requests
 */

#include <Arduino.h>
#include <Wire.h>

#define I2C1_SDA_PIN    17
#define I2C1_SCL_PIN    16
#define TEENSY_ADDRESS  0x50  // Teensy acts as slave at this address

// Test data to send
struct TestData {
    float value1 = 123.45f;
    float value2 = 678.90f;
    uint32_t counter = 0;
} testData;

// Request handler - ESP32 requests data
void onRequest() {
    testData.counter++;
    Wire1.write((uint8_t*)&testData, sizeof(testData));
    
    Serial.print("[I2C Slave] Sent data - Counter: ");
    Serial.println(testData.counter);
}

// Receive handler - ESP32 sends data
void onReceive(int numBytes) {
    Serial.print("[I2C Slave] Received ");
    Serial.print(numBytes);
    Serial.print(" bytes: ");
    
    while (Wire1.available()) {
        uint8_t b = Wire1.read();
        Serial.print("0x");
        if (b < 16) Serial.print("0");
        Serial.print(b, HEX);
        Serial.print(" ");
    }
    Serial.println();
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
    Serial.println("║         Teensy 4.1 - I2C1 Slave Test                         ║");
    Serial.println("║    Wire1: SDA=GPIO17, SCL=GPIO16                              ║");
    Serial.println("║    Slave Address: 0x50                                        ║");
    Serial.println("╚════════════════════════════════════════════════════════════════╝\n");
    
    // Initialize Wire1 as slave
    Wire1.begin(TEENSY_ADDRESS);
    Wire1.onRequest(onRequest);
    Wire1.onReceive(onReceive);
    
    Serial.println("✓ I2C1 Slave initialized");
    Serial.print("  Address: 0x");
    Serial.println(TEENSY_ADDRESS, HEX);
    Serial.println("\nWaiting for ESP32 master...\n");
}

void loop() {
    // LED heartbeat
    static unsigned long lastBlink = 0;
    static bool ledState = false;
    
    if (millis() - lastBlink >= 500) {
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(LED_BUILTIN, ledState);
    }
    
    delay(10);
}
