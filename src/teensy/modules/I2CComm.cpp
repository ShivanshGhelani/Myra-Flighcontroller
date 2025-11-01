/**
 * I2C Communication Module - Implementation
 */

#include "I2CComm.h"

// AHRS Data from Nano
volatile float ahrs_roll = 0.0f;
volatile float ahrs_pitch = 0.0f;
volatile float ahrs_yaw = 0.0f;
volatile bool ahrs_updated = false;
volatile uint32_t ahrs_count = 0;

void setupI2C() {
    DEBUG_SERIAL.println("[I2C] Initializing...");
    DEBUG_SERIAL.print("  Address: 0x");
    DEBUG_SERIAL.println(I2C_TEENSY_ADDRESS, HEX);
    
    // Initialize I2C as slave
    Wire.begin(I2C_TEENSY_ADDRESS);
    Wire.onReceive(onI2CReceive);
    
    DEBUG_SERIAL.println("  Status: OK");
}

void onI2CReceive(int numBytes) {
    if (numBytes == 12) {
        // Read 12 bytes: roll (4), pitch (4), yaw (4)
        uint8_t buffer[12];
        for (int i = 0; i < 12; i++) {
            if (Wire.available()) {
                buffer[i] = Wire.read();
            }
        }
        
        // Copy to volatile variables (interrupt-safe)
        memcpy((void*)&ahrs_roll, buffer, 4);
        memcpy((void*)&ahrs_pitch, buffer + 4, 4);
        memcpy((void*)&ahrs_yaw, buffer + 8, 4);
        
        ahrs_updated = true;
        ahrs_count++;
    } else {
        // Flush invalid data
        while (Wire.available()) {
            Wire.read();
        }
    }
}
