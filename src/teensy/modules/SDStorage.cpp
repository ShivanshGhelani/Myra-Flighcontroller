/**
 * SD Card Storage Module - Implementation
 * Stores and retrieves PID configuration
 */

#include "SDStorage.h"

bool setupSDCard() {
    // DEBUG_SERIAL.println("[SD] Initializing SD card...");
    
    if (!SD.begin(SD_CS_PIN)) {
        // DEBUG_SERIAL.println("  ERROR: SD card initialization failed!");
        return false;
    }
    
    // DEBUG_SERIAL.println("  Status: OK");
    
    return true;
}

bool loadPIDConfig(PIDConfig& config) {
    File file = SD.open(PID_CONFIG_FILE, FILE_READ);
    
    if (!file) {
        // DEBUG_SERIAL.println("[SD] No PID config file found, using defaults");
        // Set default cascaded control values
        config.angle_kp = ANGLE_KP;
        config.angle_ki = ANGLE_KI;
        config.rate_kp_roll_pitch = RATE_KP_ROLL_PITCH;
        config.rate_ki_roll_pitch = RATE_KI_ROLL_PITCH;
        config.rate_kd_roll_pitch = RATE_KD_ROLL_PITCH;
        config.yaw_rate_kp = YAW_RATE_KP;
        config.yaw_rate_ki = YAW_RATE_KI;
        config.yaw_rate_kd = YAW_RATE_KD;
        config.dt = CONTROL_LOOP_DT;
        return false;
    }
    
    // Read binary data
    size_t bytesRead = file.read((uint8_t*)&config, sizeof(PIDConfig));
    file.close();
    
    if (bytesRead != sizeof(PIDConfig)) {
        // DEBUG_SERIAL.println("[SD] Error reading PID config, using defaults");
        config.angle_kp = ANGLE_KP;
        config.angle_ki = ANGLE_KI;
        config.rate_kp_roll_pitch = RATE_KP_ROLL_PITCH;
        config.rate_ki_roll_pitch = RATE_KI_ROLL_PITCH;
        config.rate_kd_roll_pitch = RATE_KD_ROLL_PITCH;
        config.yaw_rate_kp = YAW_RATE_KP;
        config.yaw_rate_ki = YAW_RATE_KI;
        config.yaw_rate_kd = YAW_RATE_KD;
        config.dt = CONTROL_LOOP_DT;
        return false;
    }
    
    DEBUG_SERIAL.println("[SD] PID config loaded (cascaded control):");
    DEBUG_SERIAL.print("  Angle Kp: "); DEBUG_SERIAL.println(config.angle_kp, 2);
    DEBUG_SERIAL.print("  Angle Ki: "); DEBUG_SERIAL.println(config.angle_ki, 2);
    DEBUG_SERIAL.print("  Rate R/P Kp: "); DEBUG_SERIAL.println(config.rate_kp_roll_pitch, 3);
    DEBUG_SERIAL.print("  Rate R/P Ki: "); DEBUG_SERIAL.println(config.rate_ki_roll_pitch, 3);
    DEBUG_SERIAL.print("  Rate R/P Kd: "); DEBUG_SERIAL.println(config.rate_kd_roll_pitch, 4);
    DEBUG_SERIAL.print("  Yaw Rate Kp: "); DEBUG_SERIAL.println(config.yaw_rate_kp, 3);
    DEBUG_SERIAL.print("  Yaw Rate Ki: "); DEBUG_SERIAL.println(config.yaw_rate_ki, 3);
    DEBUG_SERIAL.print("  Yaw Rate Kd: "); DEBUG_SERIAL.println(config.yaw_rate_kd, 4);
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
