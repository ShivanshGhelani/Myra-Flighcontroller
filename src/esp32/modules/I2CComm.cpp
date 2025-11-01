/**
 * I2C Communication Module - Implementation
 * ESP32-S3 Master <-> Teensy 4.1 Slave
 */

#include "I2CComm.h"

void setupI2CMaster() {
    DEBUG_SERIAL.println("[I2C] Initializing as Master...");
    
    // Initialize I2C on specified pins
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ);
    
    DEBUG_SERIAL.print("  SDA: GPIO ");
    DEBUG_SERIAL.println(I2C_SDA_PIN);
    DEBUG_SERIAL.print("  SCL: GPIO ");
    DEBUG_SERIAL.println(I2C_SCL_PIN);
    DEBUG_SERIAL.print("  Teensy Address: 0x");
    DEBUG_SERIAL.println(TEENSY_I2C_ADDR, HEX);
    DEBUG_SERIAL.println("  Status: OK");
}

bool requestPIDValues(PIDParams& params) {
    // Send GET_PID command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_PID);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error requesting PID: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(10); // Give Teensy time to prepare response
    
    // Request 7 floats = 28 bytes
    uint8_t bytesReceived = Wire.requestFrom(TEENSY_I2C_ADDR, (uint8_t)28);
    
    if (bytesReceived != 28) {
        DEBUG_SERIAL.print("[I2C] Incomplete data received: ");
        DEBUG_SERIAL.print(bytesReceived);
        DEBUG_SERIAL.println(" bytes");
        return false;
    }
    
    // Read PID values (7 floats)
    uint8_t* ptr = (uint8_t*)&params;
    for (int i = 0; i < 28; i++) {
        ptr[i] = Wire.read();
    }
    
    DEBUG_SERIAL.println("[I2C] PID values received from Teensy");
    return true;
}

bool sendPIDValues(const PIDParams& params) {
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_SET_PID);
    
    // Send 7 floats (28 bytes)
    const uint8_t* ptr = (const uint8_t*)&params;
    for (int i = 0; i < 28; i++) {
        Wire.write(ptr[i]);
    }
    
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error sending PID: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(10); // Give Teensy time to process
    
    // Wait for ACK
    uint8_t bytesReceived = Wire.requestFrom(TEENSY_I2C_ADDR, (uint8_t)1);
    if (bytesReceived == 1) {
        uint8_t ack = Wire.read();
        if (ack == CMD_ACK) {
            DEBUG_SERIAL.println("[I2C] PID values sent and acknowledged");
            return true;
        }
    }
    
    DEBUG_SERIAL.println("[I2C] No ACK received");
    return false;
}

bool savePIDToTeensy() {
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_SAVE_PID);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error sending SAVE command: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(50); // Give Teensy time to write to SD card
    
    // Wait for ACK
    uint8_t bytesReceived = Wire.requestFrom(TEENSY_I2C_ADDR, (uint8_t)1);
    if (bytesReceived == 1) {
        uint8_t ack = Wire.read();
        if (ack == CMD_ACK) {
            DEBUG_SERIAL.println("[I2C] PID saved to SD card");
            return true;
        }
    }
    
    DEBUG_SERIAL.println("[I2C] Save failed - no ACK");
    return false;
}

bool requestArmedStatus(bool& isArmed) {
    // Send GET_STATUS command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_STATUS);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error requesting status: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(5); // Give Teensy time to prepare response
    
    // Request 1 byte (armed status: 0=disarmed, 1=armed)
    uint8_t bytesReceived = Wire.requestFrom(TEENSY_I2C_ADDR, (uint8_t)1);
    
    if (bytesReceived != 1) {
        DEBUG_SERIAL.println("[I2C] No status data received");
        return false;
    }
    
    isArmed = (Wire.read() == 1);
    return true;
}

bool requestSystemHealth(SystemHealth& health) {
    // Send GET_HEALTH command
    Wire.beginTransmission(TEENSY_I2C_ADDR);
    Wire.write(CMD_GET_HEALTH);
    uint8_t error = Wire.endTransmission();
    
    if (error != 0) {
        DEBUG_SERIAL.print("[I2C] Error requesting health: ");
        DEBUG_SERIAL.println(error);
        return false;
    }
    
    delay(5); // Give Teensy time to prepare response
    
    // Request 4 bytes (SystemHealth structure)
    uint8_t bytesReceived = Wire.requestFrom(TEENSY_I2C_ADDR, (uint8_t)4);
    
    if (bytesReceived != 4) {
        DEBUG_SERIAL.println("[I2C] No health data received");
        return false;
    }
    
    health.ahrs_ok = Wire.read();
    health.rc_ok = Wire.read();
    health.armed = Wire.read();
    health.reserved = Wire.read();
    
    return true;
}
