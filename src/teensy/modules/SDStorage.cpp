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
    DEBUG_SERIAL.println("\n[SD SAVE] Starting save operation...");
    DEBUG_SERIAL.printf("  File: %s\n", PID_CONFIG_FILE);
    DEBUG_SERIAL.printf("  Size: %d bytes\n", sizeof(PIDConfig));
    
    // Remove old file
    if (SD.exists(PID_CONFIG_FILE)) {
        DEBUG_SERIAL.println("  Old file exists, removing...");
        if (!SD.remove(PID_CONFIG_FILE)) {
            DEBUG_SERIAL.println("  ERROR: Failed to remove old file!");
            return false;
        }
    }
    
    File file = SD.open(PID_CONFIG_FILE, FILE_WRITE);
    
    if (!file) {
        DEBUG_SERIAL.println("  ERROR: Failed to create file!");
        return false;
    }
    
    DEBUG_SERIAL.println("  File opened successfully");
    DEBUG_SERIAL.println("  Writing values:");
    DEBUG_SERIAL.printf("    Angle Kp=%.2f Ki=%.3f\n", config.angle_kp, config.angle_ki);
    DEBUG_SERIAL.printf("    Rate R/P Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       config.rate_kp_roll_pitch, config.rate_ki_roll_pitch, config.rate_kd_roll_pitch);
    DEBUG_SERIAL.printf("    Yaw Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       config.yaw_rate_kp, config.yaw_rate_ki, config.yaw_rate_kd);
    
    // Write binary data
    size_t bytesWritten = file.write((uint8_t*)&config, sizeof(PIDConfig));
    file.flush();  // Force write to SD card
    file.close();
    
    DEBUG_SERIAL.printf("  Bytes written: %d (expected %d)\n", bytesWritten, sizeof(PIDConfig));
    
    if (bytesWritten != sizeof(PIDConfig)) {
        DEBUG_SERIAL.println("  ERROR: Incomplete write!");
        return false;
    }
    
    // Verify the file exists and has correct size
    if (!SD.exists(PID_CONFIG_FILE)) {
        DEBUG_SERIAL.println("  ERROR: File does not exist after write!");
        return false;
    }
    
    File verifyFile = SD.open(PID_CONFIG_FILE, FILE_READ);
    if (verifyFile) {
        size_t fileSize = verifyFile.size();
        verifyFile.close();
        DEBUG_SERIAL.printf("  File size on SD: %d bytes\n", fileSize);
        if (fileSize != sizeof(PIDConfig)) {
            DEBUG_SERIAL.println("  ERROR: File size mismatch!");
            return false;
        }
    }
    
    DEBUG_SERIAL.println("[SD] ✓ PID config saved successfully");
    DEBUG_SERIAL.println("  Now reading back to verify...");
    
    // Read back and verify
    readAndDisplaySDCard();
    
    return true;
}

void readAndDisplaySDCard() {
    DEBUG_SERIAL.println("\n[SD READ TEST] Reading from SD card...");
    DEBUG_SERIAL.printf("  File: %s\n", PID_CONFIG_FILE);
    
    if (!SD.exists(PID_CONFIG_FILE)) {
        DEBUG_SERIAL.println("  ERROR: File does not exist!");
        return;
    }
    
    File file = SD.open(PID_CONFIG_FILE, FILE_READ);
    if (!file) {
        DEBUG_SERIAL.println("  ERROR: Cannot open file!");
        return;
    }
    
    size_t fileSize = file.size();
    DEBUG_SERIAL.printf("  File size: %d bytes (expected %d)\n", fileSize, sizeof(PIDConfig));
    
    if (fileSize != sizeof(PIDConfig)) {
        DEBUG_SERIAL.println("  ERROR: File size mismatch!");
        file.close();
        return;
    }
    
    PIDConfig readConfig;
    size_t bytesRead = file.read((uint8_t*)&readConfig, sizeof(PIDConfig));
    file.close();
    
    DEBUG_SERIAL.printf("  Bytes read: %d\n", bytesRead);
    
    if (bytesRead != sizeof(PIDConfig)) {
        DEBUG_SERIAL.println("  ERROR: Incomplete read!");
        return;
    }
    
    DEBUG_SERIAL.println("  VALUES STORED ON SD CARD:");
    DEBUG_SERIAL.println("  ========================");
    DEBUG_SERIAL.printf("  Angle Kp: %.2f\n", readConfig.angle_kp);
    DEBUG_SERIAL.printf("  Angle Ki: %.3f\n", readConfig.angle_ki);
    DEBUG_SERIAL.printf("  Rate R/P Kp: %.3f\n", readConfig.rate_kp_roll_pitch);
    DEBUG_SERIAL.printf("  Rate R/P Ki: %.3f\n", readConfig.rate_ki_roll_pitch);
    DEBUG_SERIAL.printf("  Rate R/P Kd: %.4f\n", readConfig.rate_kd_roll_pitch);
    DEBUG_SERIAL.printf("  Yaw Rate Kp: %.3f\n", readConfig.yaw_rate_kp);
    DEBUG_SERIAL.printf("  Yaw Rate Ki: %.3f\n", readConfig.yaw_rate_ki);
    DEBUG_SERIAL.printf("  Yaw Rate Kd: %.4f\n", readConfig.yaw_rate_kd);
    DEBUG_SERIAL.printf("  dt: %.3f\n", readConfig.dt);
    DEBUG_SERIAL.println("  ========================\n");
}
