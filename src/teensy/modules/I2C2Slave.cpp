/**
 * I2C2 Slave Communication Module - Implementation
 * Teensy 4.1 as I2C2 Slave for ESP32-S3 Master
 */

#include "I2C2Slave.h"
#include "RCInput.h"  // For isArmed() and isRCValid()
#include "I2CComm.h"  // For ahrs_updated

PIDConfig currentPIDConfig;
volatile uint8_t i2c2_command = 0;
volatile bool i2c2_data_ready = false;
PIDConfig tempPIDConfig;

void setupI2C2Slave() {
    DEBUG_SERIAL.println("[I2C2] Initializing as Slave for ESP32...");
    
    // Initialize Wire1 (I2C2) on specified pins
    Wire1.begin(I2C2_TEENSY_ADDRESS);
    Wire1.setSDA(I2C2_SDA_PIN);
    Wire1.setSCL(I2C2_SCL_PIN);
    
    // Set callbacks
    Wire1.onRequest(onI2C2Request);
    Wire1.onReceive(onI2C2Receive);
    
    DEBUG_SERIAL.print("  SDA: GPIO ");
    DEBUG_SERIAL.println(I2C2_SDA_PIN);
    DEBUG_SERIAL.print("  SCL: GPIO ");
    DEBUG_SERIAL.println(I2C2_SCL_PIN);
    DEBUG_SERIAL.print("  Address: 0x");
    DEBUG_SERIAL.println(I2C2_TEENSY_ADDRESS, HEX);
    DEBUG_SERIAL.println("  Status: OK");
}

void onI2C2Request() {
    // ESP32 is requesting data
    if (i2c2_command == CMD_GET_PID) {
        // Send current PID configuration (7 floats = 28 bytes)
        Wire1.write((uint8_t*)&currentPIDConfig, sizeof(PIDConfig));
    } else if (i2c2_command == CMD_GET_STATUS) {
        // Send armed status (1 byte: 0=disarmed, 1=armed)
        uint8_t armed = isArmed() ? 1 : 0;
        Wire1.write(armed);
    } else if (i2c2_command == CMD_GET_HEALTH) {
        // Send system health (4 bytes: ahrs_ok, rc_ok, armed, reserved)
        SystemHealth health;
        health.ahrs_ok = ahrs_updated;  // Check if AHRS data is being received
        health.rc_ok = isRCValid();     // Check if RC signal is valid
        health.armed = isArmed();       // Check armed status
        health.reserved = 0;
        Wire1.write((uint8_t*)&health, sizeof(SystemHealth));
    } else {
        // Send ACK for other commands
        Wire1.write(CMD_ACK);
    }
}

void onI2C2Receive(int numBytes) {
    if (numBytes == 0) return;
    
    // First byte is the command
    i2c2_command = Wire1.read();
    numBytes--;
    
    switch (i2c2_command) {
        case CMD_GET_PID:
            // ESP32 wants current PID values
            // Response will be sent in onI2C2Request()
            break;
            
        case CMD_GET_STATUS:
            // ESP32 wants armed/disarmed status
            // Response will be sent in onI2C2Request()
            break;
            
        case CMD_GET_HEALTH:
            // ESP32 wants system health (AHRS, RC, Armed)
            // Response will be sent in onI2C2Request()
            break;
            
        case CMD_SET_PID:
            // ESP32 is sending new PID values (28 bytes)
            // Safety: Only allow PID changes when DISARMED
            if (!isArmed() && numBytes == 28) {
                uint8_t* ptr = (uint8_t*)&tempPIDConfig;
                for (int i = 0; i < 28; i++) {
                    if (Wire1.available()) {
                        ptr[i] = Wire1.read();
                    }
                }
                i2c2_data_ready = true;
                DEBUG_SERIAL.println("[I2C2] PID update accepted (DISARMED)");
            } else if (isArmed()) {
                // Drain buffer but don't apply changes
                while (Wire1.available()) {
                    Wire1.read();
                }
                DEBUG_SERIAL.println("[I2C2] PID update REJECTED (ARMED)");
            }
            break;
            
        case CMD_SAVE_PID:
            // ESP32 wants to save current PID to SD card
            // Safety: Only allow save when DISARMED
            if (!isArmed()) {
                if (savePIDConfig(currentPIDConfig)) {
                    DEBUG_SERIAL.println("[I2C2] PID saved to SD card by ESP32 command");
                }
            } else {
                DEBUG_SERIAL.println("[I2C2] Save REJECTED (ARMED)");
            }
            break;
            
        default:
            // Unknown command, drain buffer
            while (Wire1.available()) {
                Wire1.read();
            }
            break;
    }
}

void applyPIDConfig() {
    // Check if new data is available from ESP32
    if (i2c2_data_ready) {
        // Copy temp config to current config
        currentPIDConfig = tempPIDConfig;
        i2c2_data_ready = false;
        
        // Update PID controller gains
        pid_roll.kp = currentPIDConfig.pitch_roll_kp;
        pid_roll.ki = currentPIDConfig.pitch_roll_ki;
        pid_roll.kd = currentPIDConfig.pitch_roll_kd;
        
        pid_pitch.kp = currentPIDConfig.pitch_roll_kp;
        pid_pitch.ki = currentPIDConfig.pitch_roll_ki;
        pid_pitch.kd = currentPIDConfig.pitch_roll_kd;
        
        pid_yaw.kp = currentPIDConfig.yaw_kp;
        pid_yaw.ki = currentPIDConfig.yaw_ki;
        pid_yaw.kd = currentPIDConfig.yaw_kd;
        
        DEBUG_SERIAL.println("[I2C2] PID configuration updated from ESP32:");
        DEBUG_SERIAL.print("  Pitch/Roll Kp: "); DEBUG_SERIAL.println(currentPIDConfig.pitch_roll_kp, 2);
        DEBUG_SERIAL.print("  Pitch/Roll Ki: "); DEBUG_SERIAL.println(currentPIDConfig.pitch_roll_ki, 2);
        DEBUG_SERIAL.print("  Pitch/Roll Kd: "); DEBUG_SERIAL.println(currentPIDConfig.pitch_roll_kd, 2);
        DEBUG_SERIAL.print("  Yaw Kp: "); DEBUG_SERIAL.println(currentPIDConfig.yaw_kp, 2);
        DEBUG_SERIAL.print("  Yaw Ki: "); DEBUG_SERIAL.println(currentPIDConfig.yaw_ki, 2);
        DEBUG_SERIAL.print("  Yaw Kd: "); DEBUG_SERIAL.println(currentPIDConfig.yaw_kd, 2);
        DEBUG_SERIAL.print("  dt: "); DEBUG_SERIAL.println(currentPIDConfig.dt, 3);
    }
}
