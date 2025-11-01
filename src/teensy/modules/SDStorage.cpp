/**
 * SD Card Storage Module - Implementation
 * Stores and retrieves PID configuration
 */

#include "SDStorage.h"

bool setupSDCard() {
    DEBUG_SERIAL.println("[SD] Initializing SD card...");
    
    if (!SD.begin(SD_CS_PIN)) {
        DEBUG_SERIAL.println("  ERROR: SD card initialization failed!");
        return false;
    }
    
    DEBUG_SERIAL.println("  Status: OK");
    
    return true;
}

bool loadPIDConfig(PIDConfig& config) {
    File file = SD.open(PID_CONFIG_FILE, FILE_READ);
    
    if (!file) {
        DEBUG_SERIAL.println("[SD] No PID config file found, using defaults");
        // Set default values
        config.pitch_roll_kp = ROLL_KP;
        config.pitch_roll_ki = ROLL_KI;
        config.pitch_roll_kd = ROLL_KD;
        config.yaw_kp = YAW_KP;
        config.yaw_ki = YAW_KI;
        config.yaw_kd = YAW_KD;
        config.dt = CONTROL_LOOP_DT;
        return false;
    }
    
    // Read binary data
    size_t bytesRead = file.read((uint8_t*)&config, sizeof(PIDConfig));
    file.close();
    
    if (bytesRead != sizeof(PIDConfig)) {
        DEBUG_SERIAL.println("[SD] Error reading PID config, using defaults");
        config.pitch_roll_kp = ROLL_KP;
        config.pitch_roll_ki = ROLL_KI;
        config.pitch_roll_kd = ROLL_KD;
        config.yaw_kp = YAW_KP;
        config.yaw_ki = YAW_KI;
        config.yaw_kd = YAW_KD;
        config.dt = CONTROL_LOOP_DT;
        return false;
    }
    
    DEBUG_SERIAL.println("[SD] PID config loaded from SD card:");
    DEBUG_SERIAL.print("  Pitch/Roll Kp: "); DEBUG_SERIAL.println(config.pitch_roll_kp, 2);
    DEBUG_SERIAL.print("  Pitch/Roll Ki: "); DEBUG_SERIAL.println(config.pitch_roll_ki, 2);
    DEBUG_SERIAL.print("  Pitch/Roll Kd: "); DEBUG_SERIAL.println(config.pitch_roll_kd, 2);
    DEBUG_SERIAL.print("  Yaw Kp: "); DEBUG_SERIAL.println(config.yaw_kp, 2);
    DEBUG_SERIAL.print("  Yaw Ki: "); DEBUG_SERIAL.println(config.yaw_ki, 2);
    DEBUG_SERIAL.print("  Yaw Kd: "); DEBUG_SERIAL.println(config.yaw_kd, 2);
    DEBUG_SERIAL.print("  dt: "); DEBUG_SERIAL.println(config.dt, 3);
    
    return true;
}

bool savePIDConfig(const PIDConfig& config) {
    // Remove old file
    if (SD.exists(PID_CONFIG_FILE)) {
        SD.remove(PID_CONFIG_FILE);
    }
    
    File file = SD.open(PID_CONFIG_FILE, FILE_WRITE);
    
    if (!file) {
        DEBUG_SERIAL.println("[SD] Error creating PID config file");
        return false;
    }
    
    // Write binary data
    size_t bytesWritten = file.write((uint8_t*)&config, sizeof(PIDConfig));
    file.close();
    
    if (bytesWritten != sizeof(PIDConfig)) {
        DEBUG_SERIAL.println("[SD] Error writing PID config");
        return false;
    }
    
    DEBUG_SERIAL.println("[SD] PID config saved to SD card");
    return true;
}
