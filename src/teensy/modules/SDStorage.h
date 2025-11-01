/**
 * SD Card Storage Module - Header
 * Stores and retrieves PID configuration
 */

#ifndef SD_STORAGE_H
#define SD_STORAGE_H

#include <Arduino.h>
#include <SD.h>
#include "Config.h"

// PID Parameters structure
struct PIDConfig {
    float pitch_roll_kp;
    float pitch_roll_ki;
    float pitch_roll_kd;
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
    float dt;
};

// Initialize SD card
bool setupSDCard();

// Load PID configuration from SD card
bool loadPIDConfig(PIDConfig& config);

// Save PID configuration to SD card
bool savePIDConfig(const PIDConfig& config);

#endif // SD_STORAGE_H
